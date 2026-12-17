"""Linux process fixtures. Only the outer test harness adopts orphaned helpers."""
import ctypes
import json
import os
from pathlib import Path
import subprocess
import sys
import time

sys.path.insert(0, "experiments/corpus")
from run_runtime import Runtime

ABORT = Path("experiments/logs/b3test/b3test_room74_k4_timing_04_evidence/record.log").read_bytes()
assert b"ABORT: 2 of 25" in ABORT and b"recording" not in ABORT
# Test stand-ins have a last-resort lifetime limit independent of the supervisor.
PEER = """
import os, signal, sys, time
signal.alarm(12)
role, case = sys.argv[1:3]
log, bag, metadata = map(int, sys.argv[3:])

def stop(sig, frame):
    if role == 'record':
        time.sleep(0.15)
        if case != 'no-text':
            os.write(log, b'Recording stopped')
        time.sleep(0.15)
        if case != 'no-metadata':
            os.write(metadata, b'metadata.yaml')
    sys.exit(0)

signal.signal(signal.SIGINT, stop)
if role == 'record' and case == 'abort':
    if os.fork():
        os.write(log, sys.stdin.buffer.read())
        os._exit(1)
    os.setsid()
    signal.alarm(12)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(17))
elif role == 'record':
    os.write(bag, b'open MCAP stand-in')
    os.write(log, b'Starting recording')
    if case == 'exit-open':
        sys.exit(1)
print(os.getpid(), flush=True)
signal.pause()
"""


def teardown(rt, log, bag, metadata):
    """Only exempt a proven pre-bag abort. Unknown state keeps the flush gate."""
    def read(fd):
        return os.pread(fd, os.fstat(fd).st_size, 0)

    def aborted():
        # A nonempty bag marker means opened, even if no messages were recorded.
        return (rt.children["record"].poll() == 1 and read(log) == ABORT
                and not read(bag) and not read(metadata))

    def flushed():
        return b"Recording stopped" in read(log) and bool(read(metadata))

    rc = rt.children["record"].poll()
    primary = None if rc is None else f"record exited before teardown ({rc})"
    errors = []
    exempt = aborted()

    def ready():
        # Runtime.stop uses its callback to decide when to signal survivors.
        # Don't signal an exiting writer just because both markers appeared.
        return exempt or (flushed() and rt.children["record"].poll() is not None)

    for role in ("record", "explore", "sim"):
        if role not in rt.children:
            continue
        try:
            rt.stop(role, flush=ready if role == "record" else None)
        except Exception as exc:
            errors.append(str(exc))
        if role == "record" and not flushed() and not (exempt and aborted()):
            errors.append("missing flush")
    return dict(primary=primary, errors=errors,
                flush="not applicable" if exempt and aborted() else flushed(),
                leaders={k: p.poll() for k, p in rt.children.items()},
                signals=rt.signals,
                remaining=[p.pid for role in rt.children for p in rt.members(role)])


def supervise(case):
    rt = Runtime()
    files = [os.memfd_create(name) for name in ("log", "bag", "metadata")]

    def start(role):
        child = subprocess.Popen(
            [sys.executable, "-B", "-c", PEER, role, case, *map(str, files)],
            start_new_session=True, pass_fds=files, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            env={"NSK_RUN_OWNER": rt.token, "NSK_RUN_ROLE": role})
        rt.children[role] = child
        if role == "record" and case == "abort":
            child.stdin.write(ABORT)
        child.stdin.close()
        if role == "record" and case in ("abort", "exit-open"):
            assert child.wait(timeout=5) == 1
        if role == "record" and case == "exit-open":
            child.stdout.close()
            return
        pid = int(child.stdout.readline())
        child.stdout.close()
        return pid

    sim = start("sim")
    record = start("record")
    helper = None
    if case == "abort":
        helper = record
        assert [p.pid for p in rt.members("record")] == [helper]
        try:
            os.waitpid(helper, os.WNOHANG)
        except ChildProcessError:
            pass
        else:
            raise AssertionError("supervisor could wait on orphan")
    elif case != "exit-open":
        explore = start("explore")

    begin = time.monotonic()
    report = teardown(rt, *files)
    elapsed = time.monotonic() - begin
    for fd in files:
        os.close(fd)
    assert not report["remaining"] and elapsed < 5, report
    signals = [["sim", sim, "SIGINT"]]
    leaders = {"record": 1, "sim": 0}
    if case == "abort":
        signals.insert(0, ["record", helper, "SIGTERM"])
        assert report["flush"] == "not applicable"
    elif case == "exit-open":
        assert report["flush"] is False
    else:
        signals[:0] = [["record", record, "SIGINT"], ["explore", explore, "SIGINT"]]
        leaders.update(record=0, explore=0)
        assert elapsed >= 0.3 and report["flush"] == (case == "flush")
    assert report["signals"] == signals and report["leaders"] == leaders, report
    assert report["primary"] == ("record exited before teardown (1)" if leaders["record"] else None)
    assert report["errors"] == ([] if case in ("abort", "flush") else ["missing flush"])
    print(json.dumps(dict(case=case, seconds=round(elapsed, 3), helper=helper, **report)))


def suite():
    # PR_SET_CHILD_SUBREAPER belongs only to this separate fixture parent.
    if ctypes.CDLL(None).prctl(36, 1, 0, 0, 0) != 0:
        raise RuntimeError("fixture cannot adopt orphan")
    for case in ("abort", "flush", "no-text", "no-metadata", "exit-open"):
        output = subprocess.check_output([sys.executable, "-B", __file__, case],
                                         text=True, timeout=20)
        print(output.strip())
        if case == "abort":
            helper = json.loads(output)["helper"]
            pid, status = os.waitpid(helper, 0)
            assert pid == helper and os.waitstatus_to_exitcode(status) == 17
            print("helper status unknown to supervisor; fixture reaper alone collected 17")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("assertions required")
    if len(sys.argv) == 1:
        suite()
    else:
        supervise(sys.argv[1])
