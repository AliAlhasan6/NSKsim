"""One disposable synthetic worker per tier. Trace the accepted startup path only."""
import os
from pathlib import Path
import signal
import sys
import tempfile

from . import comparison_workers as workers
from .test_comparison import NS, SECOND, Source, TimedRoot


def observe(frame, event, arg):
    """Report control stage and exceptions locally, never payloads or alternate replies."""
    code = frame.f_code
    if code not in (workers.Worker.__init__.__code__, workers.serve.__code__,
                    workers.send.__code__, workers.prctl.__code__):
        return None
    stage = code.co_name
    if code is workers.send.__code__:
        stage += "." + frame.f_locals["message"].get("event", "parent")
    if code is workers.prctl.__code__:
        stage += "." + str(frame.f_locals["option"])
    if event == "exception":
        exc = arg[1]
        print(stage, frame.f_lineno, type(exc).__name__, getattr(exc, "errno", None), str(exc), flush=True)
    elif event == "call":
        print(stage, flush=True)
    return observe


def probe(root, tier, subreaper):
    if subreaper:
        workers.prctl(workers.PR_SET_CHILD_SUBREAPER, 1)
    pool = workers.Pool(root, TimedRoot(root, workers.now), NS,
                        lambda directory, outputs: Source(workers.now, outputs))
    try:
        pool.open([tier])
        pool.dispatch(tier, ["w", tier, 0], tier == "full")
        for expected in ("start", "done"):
            event, = pool.poll(SECOND)
            if event["event"] != expected:
                raise ValueError("unexpected worker response")
        if event["record"]["source"] != "synthetic":
            raise ValueError("unexpected provider")
    finally:
        closed = pool.close()
        print("close", closed, flush=True)
    status = closed[tier]
    if (not status["reaped"] or status["forced"] or status["stopped_cpu"] is None
            or [w["exit"] for w in status["waits"]] != [0]):
        raise ValueError("unclean shutdown")


def main():
    failed = False
    for tier, subreaper in (("frequent", False), ("expensive", False),
                            ("full", False), ("frequent", True)):
        print(tier, "subreaper", subreaper, flush=True)
        with tempfile.TemporaryDirectory() as tmp:
            pid = os.fork()
            if pid == 0:
                try:
                    signal.alarm(6)
                    sys.settrace(observe)
                    probe(Path(tmp), tier, subreaper)
                except BaseException as exc:
                    print("fixture", type(exc).__name__, str(exc), flush=True)
                    os._exit(1)
                os._exit(0)
            _, status = os.waitpid(pid, 0)
            print("fixture exit", os.waitstatus_to_exitcode(status), flush=True)
            failed |= status != 0
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
