"""Shareable link: upload an object STL, get back a zipped PLY, a replay viewer and a run report.

Runs as a Hugging Face Gradio Space (PalmCoastAI/GrayMatter) or locally:
    python app.py        then open http://localhost:7860

The hangar STL is bundled in data/. The uploaded STL goes ONLY to the
simulator (sim/) and to scoring; the planner never receives its path.
Everything runs on CPU in a background thread; the page polls for progress.
The Space has ZeroGPU hardware: we never need the GPU, but ZeroGPU wants at
least one @spaces.GPU function to exist at start-up, so there is a tiny one
that the app never calls.
"""
import json
import os
import threading
import time
import uuid

import gradio as gr

import run_pipeline
from common.config import load_config
from viewer.make_viewer import build as build_viewer

try:                                    # only present on Hugging Face Spaces
    import spaces

    @spaces.GPU(duration=10)
    def _gpu_not_used():                # never called: the whole pipeline is CPU-only
        return "cpu only"
except Exception:                       # local runs: no 'spaces' package needed
    spaces = None

ROOT = os.path.dirname(os.path.abspath(__file__))
JOBS_DIR = os.path.join(ROOT, "out", "jobs")
LOCK = threading.Lock()                 # one run at a time: a big run uses all the CPU
JOBS = {}
CFG = load_config()
MODES = list(CFG["modes"])      # "test" is a 1-minute smoke test
DEFAULT_MODE = CFG.get("default_mode", "density")
LAYOUTS = list(CFG["layouts"])


def _worker(job_id, stl_path, mode, layout, score):
    job = JOBS[job_id]
    out = os.path.join(JOBS_DIR, job_id)
    lines = job["log"]
    with LOCK:
        job["state"] = "running"
        job["t0"] = time.time()
        try:
            args = ["--object", stl_path, "--mode", mode, "--layout", layout, "--out", out]
            if not score:
                args.append("--no-score")
            doc = run_pipeline.main(args, log=lambda *a: lines.append(" ".join(str(x) for x in a)))
            job["zip"] = os.path.join(out, "scan.zip")      # zipped PLY: the download
            job["report"] = os.path.join(out, "run_log.json")
            job["viewer"] = build_viewer(out)
            os.remove(os.path.join(out, "scan.ply"))         # keep disk use down; the zip holds it
            job["summary"] = doc["summary"]
            job["state"] = "done"
        except Exception as e:          # show the error instead of failing silently
            import traceback
            lines.append("ERROR: %r" % (e,))
            lines.extend(traceback.format_exc().splitlines()[-12:])
            job["state"] = "failed"


def start(stl_file, mode, layout, score):
    if stl_file is None:
        yield "Please upload an object STL first.", None, None, None
        return
    job_id = time.strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6]
    os.makedirs(os.path.join(JOBS_DIR, job_id), exist_ok=True)
    JOBS[job_id] = dict(state="queued", log=[])
    stl_path = stl_file if isinstance(stl_file, str) else stl_file.name
    threading.Thread(target=_worker, args=(job_id, stl_path, mode, layout, score), daemon=True).start()
    t_start = time.time()
    while JOBS[job_id]["state"] in ("queued", "running"):
        j = JOBS[job_id]
        yield ("Job %s: %s, %.0f s so far\n\n%s" % (job_id, j["state"], time.time() - t_start,
                                                   "\n".join(j["log"][-25:]))), None, None, None
        time.sleep(3)
    j = JOBS[job_id]
    text = "Job %s: %s after %.0f s\n\n%s" % (job_id, j["state"], time.time() - t_start, "\n".join(j["log"][-40:]))
    if j["state"] == "done":
        text += "\n\nSummary:\n" + json.dumps(j["summary"], indent=2, default=str)
    yield text, j.get("zip"), j.get("viewer"), j.get("report")


with gr.Blocks(title="Hangar Scan - autonomous scanning simulation") as demo:
    gr.Markdown("## Hangar Scan simulation\nUpload an object STL. The system finds it in the hangar, scans it with "
                "simulated Leica RTC360 scanners (catwalk units, a scanner on the overhead crane, and two MiR250 "
                "robots), registers every scan to surveyed reference spheres, and returns one stitched point cloud "
                "in the hangar frame (zipped binary PLY, float32 x y z), a 3D replay viewer and a run report. "
                "A 1 m part takes a few minutes; a 787-size object takes much longer on this shared CPU.")
    with gr.Row():
        stl = gr.File(label="Object STL", file_types=[".stl"])
        with gr.Column():
            mode = gr.Dropdown(MODES, value=DEFAULT_MODE, label="Mode (see docs/decision_log.md)")
            layout = gr.Dropdown(LAYOUTS, value=CFG.get("active_layout", LAYOUTS[0]), label="Scanner layout")
            score = gr.Checkbox(value=True, label="Also score against the uploaded STL (judging only; the planner never sees it)")
            go = gr.Button("Run", variant="primary")
    status = gr.Textbox(label="Progress", lines=24)
    with gr.Row():
        zipped = gr.File(label="Stitched point cloud (scan.zip -> scan.ply)")
        viewer = gr.File(label="Replay viewer (viewer.html - open in a browser)")
        report = gr.File(label="Run report (run_log.json)")
    go.click(start, [stl, mode, layout, score], [status, zipped, viewer, report])

if __name__ == "__main__":
    demo.queue(default_concurrency_limit=2).launch(server_name="0.0.0.0", server_port=int(os.environ.get("PORT", 7860)))
