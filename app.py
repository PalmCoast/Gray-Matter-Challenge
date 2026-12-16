"""Shareable link (background mode): upload an object STL, get back a PLY + run report.

The hangar STL is bundled in data/. The judges' uploaded STL goes ONLY to the
simulator (sim/) and to scoring; the planner never receives its path.

Run locally:   python app.py        then open http://localhost:7860
On a Hugging Face Space (Docker) the same file runs inside the container.
"""
import json
import os
import threading
import time
import uuid

import gradio as gr

import run_pipeline

ROOT = os.path.dirname(os.path.abspath(__file__))
JOBS_DIR = os.path.join(ROOT, "out", "jobs")
LOCK = threading.Lock()          # one run at a time: a 787 run uses most of the CPU
JOBS = {}


def _worker(job_id, stl_path, mode, score):
    job = JOBS[job_id]
    out = os.path.join(JOBS_DIR, job_id)
    lines = job["log"]
    with LOCK:
        job["state"] = "running"
        try:
            args = ["--object", stl_path, "--mode", mode, "--out", out]
            if not score:
                args.append("--no-score")
            doc = run_pipeline.main(args, log=lambda *a: lines.append(" ".join(str(x) for x in a)))
            job["ply"] = os.path.join(out, "scan.ply")
            job["report"] = os.path.join(out, "run_log.json")
            job["summary"] = doc["summary"]
            job["state"] = "done"
        except Exception as e:     # show the error instead of failing silently
            lines.append("ERROR: %r" % (e,))
            job["state"] = "failed"


def start(stl_file, mode, score):
    if stl_file is None:
        yield "Please upload an object STL first.", None, None
        return
    job_id = time.strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6]
    os.makedirs(os.path.join(JOBS_DIR, job_id), exist_ok=True)
    JOBS[job_id] = dict(state="queued", log=[])
    stl_path = stl_file if isinstance(stl_file, str) else stl_file.name
    threading.Thread(target=_worker, args=(job_id, stl_path, mode, score), daemon=True).start()
    while JOBS[job_id]["state"] in ("queued", "running"):
        yield "Job %s: %s\n\n%s" % (job_id, JOBS[job_id]["state"], "\n".join(JOBS[job_id]["log"][-25:])), None, None
        time.sleep(3)
    j = JOBS[job_id]
    text = "Job %s: %s\n\n%s" % (job_id, j["state"], "\n".join(j["log"][-40:]))
    if j["state"] == "done":
        text += "\n\nSummary:\n" + json.dumps(j["summary"], indent=2, default=str)
    yield text, j.get("ply"), j.get("report")


with gr.Blocks(title="Hangar Scan - autonomous scanning simulation") as demo:
    gr.Markdown("## Hangar Scan simulation\nUpload an object STL. The system searches the hangar, "
                "scans the object with simulated Leica RTC360 scanners (fixed catwalk and crane-hook units "
                "plus two MiR250 robots), registers every scan to surveyed reference spheres, and returns one "
                "stitched PLY in the hangar frame plus a run report (collisions, poses, timing).")
    with gr.Row():
        stl = gr.File(label="Object STL", file_types=[".stl"])
        with gr.Column():
            mode = gr.Radio(["practice", "full"], value="practice", label="Mode (practice is about 10 min for a 787 on 8 CPU cores)")
            score = gr.Checkbox(value=True, label="Also score against the uploaded STL (judging only; the planner never sees it)")
            go = gr.Button("Run", variant="primary")
    status = gr.Textbox(label="Progress", lines=24)
    ply = gr.File(label="Stitched point cloud (PLY)")
    report = gr.File(label="Run report (JSON)")
    go.click(start, [stl, mode, score], [status, ply, report])

if __name__ == "__main__":
    demo.queue(default_concurrency_limit=2).launch(server_name="0.0.0.0", server_port=int(os.environ.get("PORT", 7860)))
