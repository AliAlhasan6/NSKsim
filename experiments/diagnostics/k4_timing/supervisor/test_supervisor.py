"""Entry-point checks with real Linux process ownership and injected SSD samples."""
from contextlib import nullcontext
import ctypes
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from unittest.mock import patch

from fixture import Standins, E, REQUIRED
from storage import decision, LAUNCH, STOP, FLOOR


def read_rows(path):
    rows = [json.loads(s) for s in (path / "space.jsonl").read_text().splitlines()]
    assert all(r["start_ns"] <= r["end_ns"] and r["epoch_ns"] > 0 for r in rows)
    assert all(a["end_ns"] <= b["start_ns"] for a, b in zip(rows, rows[1:]))
    base = rows[0]
    for r in rows:
        assert set(r["allocated"]) == {"evidence", "trace", "bag", "scratch", "report"}
        assert r["unattributed"] == (base["free"] - r["free"]
            - sum(r["allocated"].values()) + sum(base["allocated"].values()))
    return rows


def exercise(path, case):
    rt = Standins(path, case)
    history = [int(n) for n in re.findall(r"^\| .*? \| (\d+) \|$", (E/"monitor.md").read_text(), re.M)]
    standalone, locked, before, entry, low, trough, rebound, end = history
    aborted = case in ("abort", "ambiguous", "abort-directory")
    values = {
        "standalone": [standalone], "locked": [locked], "prelaunch": [LAUNCH, before],
        "lock-minus": [LAUNCH - 1], "pre-minus": [LAUNCH, LAUNCH - 1],
        "active": [LAUNCH, LAUNCH, STOP + 1, STOP],
        "history": [before, entry, low, trough, rebound, end],
    }
    injected = iter(values.get(case, []))

    def free(_):
        if case == "history" and "explore" not in rt.children:
            return LAUNCH
        if case == "reserve" and not rt.stopping and "explore" in rt.children:
            return STOP
        return next(injected, end if case == "history" else LAUNCH)

    with patch("publishers.observer", return_value=nullcontext()), \
            patch("publishers.snapshot", return_value=dict.fromkeys(REQUIRED, 1)):
        begin = time.monotonic()
        result = rt.run(free)
        elapsed = round(time.monotonic() - begin, 3)
    rows = read_rows(path/"evidence")
    stages = result["stages"]
    primary = result.get("acquisition_error")
    signals = [(name, sig) for name, _, sig in rt.signals]
    flush = result.get("recorder_flush")
    errors = result["teardown_errors"]
    assert result["exit_code"] == int(case != "flush")
    if "record" in rt.children:
        opened = not aborted and case != "exit-open"
        assert result["flush_evidence"] == dict(log=opened and case != "no-text",
                                               metadata=opened and case != "no-metadata")
        if opened or case == "exit-open":
            assert rows[-1]["allocated"]["bag"] > 0
    if case == "history":
        assert rt.dispatched == ["sim", "record", "explore"]
        assert primary == result["error"] and primary.startswith("SSD active stop")
        assert result["minimum_free"] == trough and errors == ["SSD floor breached"]
        assert flush and signals == [(role, "SIGINT") for role in ("record", "explore", "sim")]
        index = next(i for i, row in enumerate(rows) if row["action"] == "stop")
        assert [r["free"] for r in rows[index:index+6]] == values[case]
        assert all(r["phase"] == "teardown" for r in rows[index+1:])
        assert [r["action"] for r in rows[index+1:index+6]] == ["monitor"] + ["breach"]*3 + ["monitor"]
    elif case in values:
        assert [r["free"] for r in rows[:len(values[case])]] == values[case]
        if case == "active":
            assert rt.dispatched == ["sim"] and signals == [("sim", "SIGINT")]
            assert primary.startswith("SSD active stop")
            assert rows[-1]["phase"] == "teardown"
            assert [r["action"] for r in rows[:4]] == ["launch", "launch", "continue", "stop"]
        else:
            assert not rt.dispatched and not signals and not errors
            assert primary.startswith(f"SSD {rows[-1]['phase']} refuse")
    elif aborted or case == "exit-open":
        assert primary == result["error"] == "record exited before teardown"
        assert result["failed_stage"] == "recorder" and rt.dispatched == ["sim", "record"]
        assert result["leader_exit"] == {"sim": 0, "record": 1}
        assert errors == ([] if case == "abort" else ["missing flush"])
        assert flush == ("not applicable" if case == "abort" else False)
        if aborted:
            assert result["observed_nonleaders"]["record"] == [rt.helper]
            assert rt.signals[0] == ["record", rt.helper, "SIGTERM"]
            assert (rt.offset == 120 if case != "abort" else rt.offset == 0)
        assert signals == ([("record", "SIGTERM")] if aborted else []) + [("sim", "SIGINT")]
    else:
        assert result["leader_exit"] == dict.fromkeys(rt.dispatched, 0)
        assert signals == [(n, "SIGINT") for n in ("record", "explore", "sim") if n in rt.children]
        assert stages["teardown"]["wall_s"] >= .3
        assert flush == (case not in ("no-text", "no-metadata"))
        assert errors == ([] if flush else ["missing flush"])
        if case == "substitute":
            assert primary == "recorder subscriptions or start evidence" and "explore" not in rt.children
        elif case == "reserve":
            assert primary.startswith("SSD active stop") and result["failed_stage"] == "explorer"
        else:
            assert primary is None and rt.dispatched == ["sim", "record", "explore"]
            assert result["subscriptions_before_explore"] == 26 and result["open_mcap"]
            goal = result["goal1_epoch"]
            assert 0 <= goal - result["explorer_start_epoch"] <= 300
            assert result["stop_epoch"] == goal + 1230/.90
    print(json.dumps(dict(case=case, seconds=elapsed, dispatch=rt.dispatched, primary=primary,
                          errors=errors, flush=flush, waited=result["leader_exit"],
                          signals=rt.signals, remaining=result["remaining"], helper=rt.helper,
                          simulated_grace_s=rt.offset if aborted else None,
                          minimum=result["minimum_free"], samples=len(rows), injected=values.get(case))))


def suite(root):
    assert LAUNCH == 13_683_266_304 and STOP == 11_931_423_488 and FLOOR == 10_000_000_000
    assert decision(FLOOR, "active") == "stop" and decision(FLOOR - 1, "active") == "breach"
    assert ctypes.CDLL(None).prctl(36, 1, 0, 0, 0) == 0
    for case in ("abort", "ambiguous", "abort-directory", "exit-open", "flush", "no-text",
                 "no-metadata", "substitute", "lock-minus", "pre-minus", "active", "reserve",
                 "standalone", "locked", "prelaunch", "history"):
        line = subprocess.check_output([sys.executable, "-B", __file__, root/case, case],
                                       text=True, timeout=30)
        print(line.strip())
        helper = json.loads(line)["helper"]
        if helper:
            pid, status = os.waitpid(helper, 0)
            assert pid == helper and os.waitstatus_to_exitcode(status) == 17
            print("helper", helper, "ECHILD in supervisor, observed absent, fixture reaper waited 17")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("assertions required")
    if len(sys.argv) == 2:
        suite(Path(sys.argv[1]))
    else:
        exercise(Path(sys.argv[1]), sys.argv[2])
