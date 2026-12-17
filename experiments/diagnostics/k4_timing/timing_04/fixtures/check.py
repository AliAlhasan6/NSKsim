"""Offline K4 gate fixtures. Only the recorder's shell preflight runs, with fake discovery."""
import json
from pathlib import Path
import re
import subprocess
import sys
from unittest.mock import Mock

LOGS = Path("experiments/logs/b3test")
E = LOGS / "b3test_room74_k4_timing_04_evidence"
P = LOGS / "room74_k4_preflight_2f6b908"
sys.path[:0] = ["experiments/corpus", str(P)]
from run_one import Attempt, Runtime
from check_run_bag import sim_window
import live_gate

PLAN = live_gate.plan
BEFORE = set(PLAN["topics_before_explore"])
COMMAND = "/robot_4/cmd_vel"
REQUIRED = BEFORE - {COMMAND}
LATE = set(PLAN["later"])
MISSING = {"/kg_share", "/nsk/convergence"}


def wait_for_publishers(attempt, snapshot):
    """Poll cached publisher counts. A subscriber alone can make a name visible."""
    def ready():
        counts = snapshot()
        return all(counts.get(topic, 0) > 0 for topic in REQUIRED)
    return attempt.wait(ready, 60, "publisher timeout")


def shell_check(snapshots):
    # No ROS executable on PATH. Remove the terminal exec and inspect its arguments.
    source = Path("experiments/slam/record_run.sh").read_text()
    prefix, last = source.rstrip().rsplit("\n", 1)
    assert last == 'exec ros2 bag record -o "$OUT" "${T[@]}"'
    stubs = r'''
grep() { /usr/bin/grep "$@"; }
sleep() { [[ "$*" == 3 ]] && echo "wait $*" >&2; }
ros2() {
    [[ "$*" == 'topic list' ]] || return 2
    read -r -a items || return 2
    printf '%s\n' "${items[@]}"
}
'''
    script = stubs + prefix + '\nprintf "REQUEST %s\\n" "${T[@]}"'
    return subprocess.run(
        ["/bin/bash", "--noprofile", "--norc", "-c", script],
        env={"PATH": "/nonexistent", "EXPLORER": "4", "RUN": "offline_fixture"},
        input="".join(" ".join(sorted(s)) + "\n" for s in snapshots),
        capture_output=True, text=True, timeout=10)


def timeline():
    live = (E / "live.log").read_text()
    sim = (E / "sim.log").read_text()

    def epoch(text, marker):
        line, = [line for line in text.splitlines() if marker in line]
        return float(re.search(r"1797539\d{3}\.\d+", line)[0])

    start = epoch(live, " start record ")
    end = epoch(live, " teardown [")
    engine = epoch(sim, "[nsk_engine]: Ready.")
    robots = [epoch(sim, f"[Robot {k}] Started.") for k in range(5)]
    monitor = epoch(sim, "[NSK Monitor] Node started.")
    assert start < end < engine < min(robots) <= max(robots) < monitor
    for service in ("compress", "similarity_query"):
        warnings = re.findall(r"\[(\d+\.\d+)\].*Waiting for /nsk/" + service, sim)
        assert end < float(warnings[-1]) < engine
    # Four intervening sleeps bound each check. Snapshot execution time is unknown.
    for i in range(5):
        print(f"check {i+1} epoch bounds {start + 3*i:.3f} .. {end - 3*(4-i):.3f}")
    print("seconds from recorder dispatch", {key: round(t-start, 3) for key, t in
          [("teardown", end), ("engine", engine), ("K4", robots[4]), ("monitor", monitor)]})
    return robots[4] - start, monitor - start


def readiness():
    assert len(BEFORE) == 26 and len(REQUIRED) == 25
    assert LATE == {"/robot_4/map", "/robot_4/map_metadata"}
    kg, convergence = timeline()
    base = REQUIRED - MISSING
    rt = Runtime()
    attempt = Attempt(Path("fixture.sdf"), 4, 1, Path.cwd(), rt)
    clock = 0
    rt.monotonic = lambda: clock

    def advance(seconds):
        nonlocal clock
        clock += seconds

    rt.sleep = advance
    # Marker offsets supply synthetic availability times only. Separate polls
    # exercise one publisher arriving after the other.
    def delayed():
        return {**dict.fromkeys(base, 1), "/kg_share": int(clock >= kg),
                "/nsk/convergence": int(clock >= convergence + 2)}

    wait_for_publishers(attempt, delayed)
    assert clock == 36
    ok = shell_check([{topic for topic, count in delayed().items() if count}])
    assert ok.returncode == 0 and "on attempt 1 of 5" in ok.stdout
    requested = re.findall(r"^REQUEST (.*)$", ok.stdout, re.M)
    assert len(requested) == 28 and set(requested) == BEFORE | LATE
    print("delayed: released at +36 s, independent 25/25, requested 28")
    for topic in sorted(MISSING):
        clock = 0
        counts = dict.fromkeys(REQUIRED, 1)
        counts[topic] = 0
        try:
            wait_for_publishers(attempt, lambda: counts)
        except ValueError as exc:
            assert str(exc) == "publisher timeout" and clock == 60
        else:
            raise AssertionError(topic)
        print("absent", topic, "timeout at +60 s before recorder")

    # Discovery can still fail after readiness. Unchanged cumulative retry logic.
    retry = shell_check([base, MISSING])
    assert retry.returncode == 0 and "on attempt 2 of 5" in retry.stdout
    failed = shell_check([base] * 5)
    assert failed.returncode == 1 and not failed.stdout
    assert failed.stderr.count("wait 3\n") == 4
    assert failed.stderr.replace("wait 3\n", "") == (E / "record.log").read_text()
    print("independent retries: partial snapshots pass on 2, five misses match 04 byte-for-byte")
    explorer_gate(ok.stdout)


def explorer_gate(preflight):
    bag = Path(PLAN["bag"])
    header = preflight + f"Starting recording to '{bag.relative_to(Path.cwd())}'\n"
    for topics in (BEFORE, REQUIRED, REQUIRED | {min(LATE)}):
        log = Mock()
        log.read_text.return_value = header + "".join(f"Subscribed to topic '{t}'\n" for t in topics)
        try:
            count = live_gate.recorder(log, bag, BEFORE)
        except AssertionError:
            assert topics != BEFORE
        else:
            assert topics == BEFORE and count == 26
    window = PLAN["registered_window_sim_s"]
    assert window == 1200 and PLAN["grace_s"] == 5
    clocks = [(1, 15), (2, 16), (3, 17), (1300, 1215.99), (1301, 1216)]
    assert sim_window(clocks, 2.5, window) == (16, 1301, 1216)
    print("sealed log gate: exact 26 pass, missing/substituted cmd_vel rejected; sim window pass")


def decide(free, *, launching, floor, budget, reserve):
    if free < floor:
        return "breach"
    if launching:
        return "launch" if free >= floor + budget else "refuse"
    return "stop" if free <= floor + reserve else "continue"


def storage():
    monitor = (E / "monitor.md").read_text()
    rows = re.findall(r"^\| (.*?) \| (\d+) \|$", monitor, re.M)
    standalone, locked, before, entry, low, trough, rebound, end = [int(n) for _, n in rows]
    acquisition = json.loads((E / "acquisition.json").read_text())
    assert [before, trough, end] == [acquisition[k] for k in ("free_before", "minimum_free", "free_after")]
    live = (E / "live.log").read_text()
    disk = json.JSONDecoder().raw_decode(live[live.index('{\n  "allocated03"'):])[0]
    assert locked == disk["available"] and f"teardown ['sim', 'record'] {entry}" in live
    assert min(before, entry, low, trough, rebound, end) == trough
    audit = (E / "check.log").read_text()
    allocations = [int(n) for n in re.findall(r"^(\d+)\texperiments/", audit, re.M)]
    audit_free = int(re.search(r"^/dev/nvme0n1p2\s+\d+\s+\d+\s+(\d+)", audit, re.M)[1])
    assert len(allocations) == 2
    print("standalone to lock", standalone-locked, "lock to entry", locked-entry,
          "entry to trough", entry-trough, "recovery", end-trough)
    print("audit du", sum(allocations), "unmatched at trough/end vs lock (proxy)",
          locked-trough-sum(allocations), locked-end-sum(allocations))
    print("audit free", audit_free, "unmatched at audit vs lock", locked-audit_free-sum(allocations))

    # Fixed calibration from the historical run. Don't let test inputs
    # change the policy thresholds during a decision.
    bag = disk["allocated03"]["b3test_room74_k4_timing_03"]
    full = json.loads((LOGS / "room74_k4_export_d92645b/full.json").read_text())
    assert full["complete"] and disk["full_export"] == sum(full["files"].values())
    estimate = sum(disk["allocated03"].values()) + disk["full_export"] + sum(disk["temporary"].values())
    outputs = estimate + disk["additional_growth"]
    assert estimate == disk["estimate"] and outputs == disk["budget"] == 1_500_000_000
    floor = disk["floor"]
    budget = outputs + (locked - trough)
    reserve = (outputs - bag) + (entry - trough)
    assert floor == 10_000_000_000 and budget == 3_683_266_304 and reserve == 1_931_423_488

    def inject(free, launching=False):
        return decide(free, launching=launching, floor=floor, budget=budget, reserve=reserve)

    assert inject(floor + budget, True) == "launch"
    assert inject(floor + budget - 1, True) == "refuse"
    assert inject(floor + reserve + 1) == "continue"
    assert inject(floor + reserve) == "stop"
    assert inject(floor) == "stop" and inject(floor - 1) == "breach"
    assert locked >= floor + outputs and entry > floor + 300_000_000
    host = int(re.search(r"^free bytes (\d+)$", live, re.M)[1])
    assert inject(host, True) == "refuse"
    expected = ["refuse", "refuse", "refuse", "stop", "breach", "breach", "breach", "stop"]
    for i, (label, n) in enumerate(rows):
        decision = inject(int(n), launching=i < 3)
        assert decision == expected[i]
        print(label, n, decision, "(independent reading)")
    assert inject(before) == "stop" and entry - floor < entry - trough
    print("active guard at pre-sim reading", inject(before), "entry shortfall", floor - trough)
    print("launch minimum", floor + budget, "active stop at or below", floor + reserve)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("assertions required")
    readiness()
    storage()
