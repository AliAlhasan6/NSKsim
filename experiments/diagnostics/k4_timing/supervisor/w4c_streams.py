"""Offline K4 trace and passive export checks. No discovery or historical case imports."""
from bisect import bisect_left
import csv
from itertools import pairwise
from statistics import median
import struct

from .. import verify
from .reservation_fs import RUN, require
from .w4c_fixture import OFFSET, SAMPLES, SPEC
from .w4c_window import coverage, grid

CAP = SPEC["capacities"]
# Field 3 of Linux task stat for the represented kernel (task_state_to_char).
TASK_STATES = frozenset(b"RSDTtXZPI")


def writer(path, stream, stage, pid):
    require(path.name == f"{stream}-{stage}-{pid}.csv", "writer identity")
    w = verify.read_writer(path, RUN)
    pairs = w.cal.pairs
    require(0 < w.attempted <= CAP[stream] and not w.dropped and not w.cal_dropped, "trace loss or capacity")
    require(2 <= len(pairs) <= CAP["calibrations"] and not w.cal.steps, "calibration loss or step")
    require(all(0 < a <= r-OFFSET <= b for a, r, b in pairs), "fixture wall domain")
    require(all(a[1] < b[1] for a, b in pairwise(w.events)), "duplicate stamp or reset")
    require(all(s >= 0 and w.cal.wall(t) for _, s, t in w.events), "unbounded trace event")
    return w


def publication(key, timestamps, writers):
    """Prove synthetic publication order in epoch ns, independently per topic."""
    rows = timestamps[key]
    for recv, stamp, pub in rows:
        require(0 < pub <= recv, f"invalid publication or after receive at {stamp}")
    if key == "cmd":
        return
    if key == "tf4":
        # The TF broadcaster consumes pose, independently of recorder receipt.
        for (_, stamp, pub), (_, source, prior) in zip(rows, timestamps["pose"], strict=True):
            require(stamp == source and prior < pub, f"TF not after matching pose at {stamp}")
    stream, stages = ("pose", "P") if key == "tf4" else (key, verify.STAGES)
    for stage in stages:
        tap = writers[stream+"-"+stage]
        for (_, stamp, pub), (_, source, t) in zip(rows, tap.events, strict=True):
            require(stamp == source, f"publication key mismatch at {stamp}")
            wall = tap.cal.wall(t)
            require(wall and wall[1] < pub, f"publication not proven after {stream}-{stage} at {stamp}")


def joined(writers, rows, bounds, report):
    """Equivalent to the single-epoch, unambiguous subset of verify.join, also at clock-only keys."""
    for stream in verify.STREAMS:
        taps = [writers[stream+"-"+stage] for stage in verify.STAGES]
        for tap in taps:
            stamps = [s for _, s, _ in tap.events]
            stats = coverage(stamps, bounds, stream)
            report[stream+"-"+tap.stage].update(stats)
            require(stamps == [s for _, s in rows[stream]], "decoded/trace disagreement " + stream)
        for e, b, p, (recv, _) in zip(*(tap.events for tap in taps), rows[stream], strict=True):
            require(e[2] <= b[2] <= p[2], "trace causal order " + stream)
            require(taps[-1].cal.wall(p[2])[1] < recv, "receive before proven publish " + stream)
    pose = writers["pose-P"]
    require(len(rows["tf4"]) == len(pose.events) and
            all(stamp == key and pose.cal.wall(t)[1] < recv
                for (recv, stamp), (_, key, t) in zip(rows["tf4"], pose.events)),
            "TF missing or earlier than pose publish")
    return len(grid(bounds, "pose"))


def attach(writers, result):
    """Retain the six calibrated taps for crossings and the peak, without a second full join."""
    events = result["observed_crossings"]
    if result["maximum"] and not result["maximum"]["over"]:
        events = [*events, result["maximum"]]
    for event in events:
        taps = event["taps"] = {}
        for name, w in writers.items():
            pos = bisect_left(w.events, event["stamp_ns"], key=lambda row: row[1])
            seq, _, t = w.events[pos]
            taps[name] = dict(seq=seq, mono_ns=t, wall_bounds_ns=w.cal.wall(t))


def boundary(path, pid):
    fields = [r.split() for r in path.read_text().splitlines()]
    require([r[0] for r in fields] == ["pid", "cutoff", "pending", "drained", "joined",
                                       *SPEC["boundary_counts"]]
            and fields[0] == ["pid", str(pid)], "boundary identity")
    cut, pending, drained, joined = [int(x) for _, x in fields[1:5]]
    require(0 < cut <= drained <= joined and 0 <= pending <= 3, "cutoff, pending, drain or join")
    counts = {k: int(n) for k, n, m in fields[5:] if n == m}
    require(len(counts) == 5 and min(counts.values()) >= 0, "unfinished work")
    require(0 < counts["C"] <= CAP["callbacks"] and 3 <= counts["S"] <= CAP["samples"]
            and counts["R"] + counts["D"] <= CAP["receiver"], "boundary capacity")
    return dict(cutoff=cut, pending=pending, drained=drained, joined=joined, counts=counts)


def receiver(path, pid, threads, limits):
    counts = limits["counts"]
    data = {"R": [], "D": []}
    tids = {}
    seq = size = peak = 0
    with path.open() as f:
        rows = csv.reader(f)
        require(next(rows) == "stage stamp_ns lo_ns hi_ns tid batch".split(), "receiver header")
        n = counts["R"] + counts["D"]
        for _ in range(n):
            kind, *fields = next(rows)
            key, x, y, tid, batch = map(int, fields)
            require(kind in data and tid > 0 and tids.setdefault(kind, tid) == tid and
                    (threads[str(tid)] == "ZMQbg/IO/0") == (kind == "R"), "receiver thread")
            prev = data[kind][-1] if data[kind] else None
            require(0 < x <= y <= limits["drained"] and
                    (not prev or prev[0] < key and prev[1] <= x), "receiver order")
            if kind == "D":
                require(x == y <= limits["cutoff"] and not batch, "read completion")
            elif batch == seq+1:
                require(not prev or prev[2] <= x, "overlapping flush")
                seq, size = batch, 1
            else:
                require(seq and batch == seq and prev[1:] == (x, y), "flush bracket or sequence")
                size += 1
                require(size <= CAP["batch"], "flush capacity")
            peak = max(peak, size)
            data[kind].append((key, x, y))
        require(next(rows, None) == ["F", str(n), "0", str(counts["O"]), str(pid), "0"]
                and next(rows, None) is None, "receiver footer or loss")
    require(all(len(data[k]) == counts[k] > 0 for k in data), "receiver counts")
    return data, dict(io=tids["R"], reader=tids["D"], batches=seq, largest_batch=peak)


def records(path, count):
    require(path.stat().st_size == count*48, "length " + path.name)
    with path.open("rb") as f:
        while chunk := f.read(48*4096):
            yield from struct.iter_unpack("<5qii", chunk)


def footer(path, pid, threads, limits, ids):
    lines = path.read_text().splitlines()
    c, s = (limits["counts"][key] for key in "CS")
    require(lines[:3] == [f"pid {pid}", f"callbacks {c} {c} 0", f"samples {s} 0"]
            and lines[4:] == ["topic "+t for t in SPEC["service_topics"]], "service footer")
    title, worker, cpu = lines[3].split()
    require(title == "sampler" and threads[worker] == "sampler" and int(cpu) > 0 and
            len({ids["reader"], ids["io"], int(worker)}) == 3, "sampler identity")
    return int(worker)


def callbacks(path, reader, limits):
    result = []
    end = cpu = 0
    target = SPEC["service_topics"].index(SPEC["mcap"]["pose"])
    for stamp, x, y, c, d, tid, topic in records(path, limits["counts"]["C"]):
        require(tid == reader and topic == target, "callback reader or topic")
        require(0 < x <= y <= limits["drained"] and end <= x and cpu <= c <= d
                and (not result or result[-1][0] < stamp), "callback order")
        result.append((stamp, x, y))
        end, cpu = y, d
    return result


def samples(path, reader, limits):
    starts = []
    end, counters = 0, (0, 0, 0)
    for x, y, cpu, wait, slices, tid, state in records(path, limits["counts"]["S"]):
        require(tid == reader and 0 < x <= y <= limits["drained"] and end <= x
                and all(a <= b for a, b in zip(counters, (cpu, wait, slices))),
                "sampler target, counters or order")
        require(state in TASK_STATES, f"invalid sampler state {state} at {x}")
        starts.append(x)
        counters, end = (cpu, wait, slices), y
    gaps = [b-a for a, b in pairwise(starts)]
    require(min(gaps) >= 10000000 and median(gaps) < 15000000, "sampler cadence")
    # This producer has a known schedule. A missing interior row can leave
    # both endpoints and the median intact even after updating both counts.
    require(len(starts) == len(SAMPLES) and all(t == u for t, u in zip(starts, SAMPLES)),
            "incomplete synthetic sampler grid")
    return dict(first=starts[0], last=end, median_gap_ns=median(gaps), max_gap_ns=max(gaps))


def sequence(rx, calls, sample, writers, limits, bounds):
    keys = [k for k, _, _ in calls]
    coverage(keys, bounds, "pose")
    for stage in "RD":
        require([k for k, _, _ in rx[stage]] == keys, "receiver/callback mismatch " + stage)
    taps = [writers["pose-"+stage].events for stage in "EBP"]
    require(all([k for _, k, _ in tap] == keys for tap in taps), "pose/callback mismatch")
    # Passive files lack admission timestamps. This fixture closes between writes.
    require(limits["pending"] == limits["counts"]["O"] == 0 and
            max(sample["last"], rx["R"][-1][2], calls[-1][2]) <= limits["cutoff"],
            "unexplained pending or post-cutoff work")
    end = 0
    for (_, low, _), (_, d, _), (_, a, z), e, b, p in zip(rx["R"], rx["D"], calls, *taps, strict=True):
        require(e[2] <= low <= d <= a <= b[2] <= p[2] <= z and end <= d,
                "E/R/D/callback/B/P order")
        end = z
    poses = grid(bounds, "pose")
    require(sample["first"] <= calls[keys.index(poses[0])][1]
            and sample["last"] >= calls[keys.index(poses[-1])][2], "sampler coverage")
    return coverage(keys, bounds, "pose")


def cutoff(writers, limits, bounds):
    cut = limits["cutoff"]
    e, = [t for _, k, t in writers["clock-E"].events if k == bounds["sim_hi_ns"]]
    require(e < cut, "cutoff before ending emission")
    p, b = [writers["pose-"+stage].cal for stage in "PB"]
    p_start, _, p_end = p.pairs[-1]
    b_start, _, b_end = b.pairs[-1]
    require(limits["joined"] <= p_start, "premature shared calibration")
    require(p_end <= b_start, "shared P calibration must finish before or at B start")
    proof = [cal.wall(cut) for cal in (p, b)]
    require(all(pair and bounds["end_receive_ns"] < pair[0] for pair in proof),
            "cutoff not proven beyond window")
    return dict(ending_emission_ns=e, cutoff_wall_bounds_ns=proof,
                shared_final_ns=[p_start, b_start], shared_brackets_ns=[[p_start, p_end], [b_start, b_end]])
