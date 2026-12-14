"""Audit saved K4 launch child statuses independently of acquisition success."""
import argparse
import json
from pathlib import Path
import re
import signal

WRITERS = {"sim": ("pose-E", "clock-E"), "pose_bridge": ("pose-B", "pose-P"),
           "clock_bridge": ("clock-B", "clock-P")}


def audit(folder):
    run = json.loads((folder/"acquisition.json").read_text())
    snapshot = json.loads((folder/"processes.json").read_text())
    launch = (folder/"native/launch.log").read_text(errors="replace")
    leader = run["leaders"]["sim"]
    parents = {p["pid"]: p["ppid"] for p in snapshot["processes"]}
    issues, children = [], {}
    expected = set()
    for role, writers in WRITERS.items():
        candidates = snapshot["roles"][role]
        if len(candidates) != 1:
            issues.append(f"{role}: expected one PID, found {candidates}")
            continue
        pid, = candidates
        expected.update(f"{w}-{pid}.csv" for w in writers)
        child = dict(pid=pid, ppid=parents.get(pid), returncode=None)
        children[role] = child
        if child["ppid"] != leader:
            issues.append(f"{role}: PID {pid} not supervised directly by launch, exit unknown")
            continue
        # Match launch's own records. A wrapper exit or a vanished PID gives no child status.
        names = re.findall(rf"^\S+ \[INFO\] \[([^\]]+)\]: process started with pid \[{pid}\]$",
                           launch, re.M)
        if len(names) != 1:
            issues.append(f"{role}: missing or ambiguous start for PID {pid}")
            continue
        tag = re.escape(names[0])
        events = re.findall(rf"^\S+ \[(?:INFO|ERROR)\] \[{tag}\]: (.*)$", launch, re.M)
        codes = [0 for e in events if e == f"process has finished cleanly [pid {pid}]"]
        codes.extend(int(m[1]) for e in events if
                     (m := re.match(rf"process has died \[pid {pid}, exit code (-?\d+),", e)))
        code = codes[0] if len(codes) == 1 else None
        child.update(action=names[0], returncode=code,
                     signal=signal.Signals(-code).name if code and code < 0 else None,
                     signals=[e for e in events if e.startswith("sending signal")])
        if code != 0:
            issues.append(f"{role}: PID {pid} exit {code if code is not None else 'unknown'}")
    if len({c["pid"] for c in children.values()}) != len(WRITERS):
        issues.append("expected three distinct child PIDs")
    trace = Path(run["trace"])
    files = sorted(p.name for p in trace.iterdir()) if trace.is_dir() else []
    if set(files) != expected or len(files) != 6:
        issues.append("incomplete or unexpected trace files")
    leader_exit = run["leader_exit"].get("sim")
    if leader_exit != 0:
        issues.append(f"launch exit {leader_exit}")
    return dict(leader=leader, leader_exit=leader_exit, runner_signals=run["signals"],
                children=children, files=files, issues=issues)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    report = audit(parser.parse_args().evidence)
    print(json.dumps(report, indent=2))
    raise SystemExit(bool(report["issues"]))
