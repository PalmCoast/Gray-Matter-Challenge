"""Wall-clock time per pipeline step, for the runtime breakdown in run_log.json."""
import time
import threading
from contextlib import contextmanager

TOTALS = {}
_lock = threading.Lock()


@contextmanager
def timed(name):
    t = time.perf_counter()
    try:
        yield
    finally:
        dt = time.perf_counter() - t
        with _lock:
            TOTALS[name] = TOTALS.get(name, 0.0) + dt


def report():
    return {k: round(v, 1) for k, v in sorted(TOTALS.items(), key=lambda kv: -kv[1])}
