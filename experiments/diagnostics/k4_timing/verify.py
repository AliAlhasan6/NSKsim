"""Align probe records and, optionally, R10 arrivals from a retained diagnostic bag."""
import argparse
from bisect import bisect_left
from collections import defaultdict
import csv
from dataclasses import dataclass
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/"experiments/analysis"))
import run_health as health

NS = 10**9
STAGES = "EBP"
STREAMS = ("pose", "clock")
# Alignment model: allow up to 1000 ppm relative slew between adjacent pairs.
# A discontinuity exceeding their admissible intervals is a realtime step.
SLEW_DENOMINATOR = 1000


class Calibration:
    def __init__(self, pairs):
        self.pairs = sorted(pairs)
        if any(before > after for before, _, after in pairs):
            raise ValueError("invalid calibration bracket")
        self.starts = [a for a, _, _ in self.pairs]
        self.steps = []
        self.segments = []
        for i, (left, right) in enumerate(zip(self.pairs, self.pairs[1:])):
            a, r, b = left
            c, s, d = right
            if c <= b:
                raise ValueError("overlapping or repeated calibration")
            drift = (d-a + SLEW_DENOMINATOR-1)//SLEW_DENOMINATOR
            step = s-d > r-a+drift or r-b > s-c+drift
            if step:
                self.steps.append((b, c))
            self.segments.append(step)

    def wall(self, mono):
        """Conservative epoch-ns envelope, or None outside a usable segment."""
        i = bisect_left(self.starts, mono)
        if i < len(self.pairs) and self.starts[i] == mono:
            a, r, b = self.pairs[i]
            return mono+r-b, mono+r-a
        if not 0 < i < len(self.pairs) or self.segments[i-1]:
            return None
        bounds = []
        for a, r, b in self.pairs[i-1:i+1]:
            drift = (max(abs(mono-a), abs(mono-b))+SLEW_DENOMINATOR-1)//SLEW_DENOMINATOR
            bounds.append((mono+r-b-drift, mono+r-a+drift))
        lo, hi = max(x for x, _ in bounds), min(y for _, y in bounds)
        return (lo, hi) if lo <= hi else None


@dataclass
class Writer:
    stream: str
    stage: str
    events: list
    cal: Calibration
    attempted: int
    dropped: int
    cal_dropped: int


def read_writer(path, run):
    name = re.fullmatch(r"(pose|clock)-([EBP])-(\d+)\.csv", path.name)
    if not name:
        raise ValueError(f"unrecognized trace file {path}")
    with path.open(newline="") as f:
        rows = csv.reader(f)
        if next(rows, []) != ["H", run, *name.groups()]:
            raise ValueError(f"{path}: run or writer identity mismatch")
        pairs, events, footer = [], [], None
        for kind, a, b, c in rows:
            values = tuple(map(int, (a, b, c)))
            if footer is not None:
                raise ValueError(f"{path}: data after footer")
            if kind == "C":
                pairs.append(values)
            elif kind == "E":
                events.append(values)
            elif kind == "F":
                footer = values
            else:
                raise ValueError(f"{path}: unknown record {kind}")
    if not footer or min(footer) < 0 or footer[0] != len(events)+footer[1]:
        raise ValueError(f"{path}: incomplete or inconsistent footer")
    events.sort()  # writer sequence, independent of file or reader traversal order
    if any(n != i for i, (n, _, _) in enumerate(events)):
        raise ValueError(f"{path}: missing or duplicate writer sequence")
    if any(a[2] > b[2] for a, b in zip(events, events[1:])):
        raise ValueError(f"{path}: monotonic time reversed in writer sequence")
    return Writer(name[1], name[2], events, Calibration(pairs), *footer)


def epochs(writer):
    epoch = 0
    prev = None
    for seq, stamp, mono in writer.events:
        if prev is not None and stamp < prev:
            epoch += 1
        yield epoch, stamp, mono, seq
        prev = stamp


def join(folder):
    run = folder.name
    issues = [f"incomplete writer {p.name}" for p in sorted(folder.glob("*.partial"))]
    sources = defaultdict(list)
    for p in sorted(folder.glob("*.csv")):
        w = read_writer(p, run)
        sources[w.stream, w.stage].append(w)
    writers, diagnostics = {}, {}
    for stream in STREAMS:
        for stage in STAGES:
            matches = sources[stream, stage]
            if len(matches) != 1:
                issues.append(f"{stream}-{stage}: expected one writer, found {len(matches)}")
                continue
            w = writers[stream, stage] = matches[0]
            diagnostics[f"{stream}-{stage}"] = dict(attempted=w.attempted, dropped=w.dropped,
                calibration_dropped=w.cal_dropped, calibration_pairs=len(w.cal.pairs),
                max_bracket_ns=max((b-a for a, _, b in w.cal.pairs), default=None),
                realtime_step_intervals=w.cal.steps)
            if w.dropped or w.cal_dropped or len(w.cal.pairs) < 2:
                issues.append(f"{stream}-{stage}: incomplete samples or calibration")
    origin = writers.get(("clock", "E"))
    reference = list(epochs(origin)) if origin else []
    reset_count = reference[-1][0] if reference else None
    index = defaultdict(lambda: defaultdict(list))
    for (stream, stage), w in writers.items():
        events = list(epochs(w))
        if not events or reset_count is None or events[-1][0] != reset_count:
            issues.append(f"{stream}-{stage}: missing or inconsistent simulation epoch transitions")
            continue
        for epoch, stamp, mono, seq in events:
            index[epoch, stamp][stream+stage].append((mono, seq, w.cal.wall(mono)))
    rows = []
    for (epoch, stamp), observations in sorted(index.items()):
        if not any(k.startswith("pose") for k in observations):
            continue  # clocks normally outnumber pose stamps five to one
        missing, ambiguous, values = [], [], {}
        for stream in STREAMS:
            for stage in STAGES:
                key = stream+stage
                obs = observations[key]
                if not obs:
                    missing.append(key)
                elif len(obs) > 1:
                    ambiguous.append(key)
                else:
                    mono, seq, wall = obs[0]
                    values[key] = dict(mono_ns=mono, seq=seq, wall_bounds_ns=wall)
        durations = {}
        for stream in STREAMS:
            for a, b in ("EB","BP"):
                first, last = values.get(stream+a), values.get(stream+b)
                if first and last:
                    durations[stream+a+b] = last["mono_ns"]-first["mono_ns"]
        separation = {s: values["pose"+s]["mono_ns"]-values["clock"+s]["mono_ns"]
                      for s in STAGES if "pose"+s in values and "clock"+s in values}
        rows.append(dict(epoch=epoch, stamp_ns=stamp, missing=missing, ambiguous=ambiguous,
                         causal_order_ok=all(v >= 0 for v in durations.values()),
                         observations=values, separation_ns=separation, elapsed_ns=durations))
    return dict(run=run, simulation_resets=reset_count, writers=diagnostics, issues=issues,
                exact_pose_keys=len(rows), clock_only_keys=sum(not any(k.startswith("pose") for k in obs)
                    for obs in index.values()), rows=rows)


def r10(tf, clocks, lo, hi, gate):
    """Native float arithmetic and registered gate. Retain the original ns join keys."""
    if any(b[0] < a[0] or b[1] < a[1] for a, b in zip(clocks, clocks[1:])):
        raise ValueError("registered R10 requires ordered /clock receive and sim times")
    if any(b[1] < a[1] for a, b in zip(tf, tf[1:])):
        raise ValueError("unordered TF receive times")
    def sim(stamp):
        sec, nsec = divmod(stamp, NS)
        return sec+nsec/1e9
    wire = [(sim(s), r/1e9) for s, r in tf]
    clock = [(r/1e9, sim(s)) for r, s in clocks]
    measured = health.rig_timeliness(wire, clock, lo, hi)["stale"]["in"]
    arrivals = []
    newest = None
    for (stamp, recv), (s, r) in zip(tf, wire):
        if newest is not None and lo <= s <= hi and clock and clock[0][0] <= r <= clock[-1][0]:
            now, age, native_recv = measured[len(arrivals)]
            if native_recv != r:
                raise ValueError("native R10 receive order disagrees with bag traversal")
            arrivals.append(dict(stamp_ns=stamp, recv_ns=recv, prev_newest_ns=newest,
                                 now_sim_s=now, age_ms=age*1000, over=age>gate))
        newest = stamp if newest is None else max(newest, stamp)
    if len(arrivals) != len(measured):
        raise ValueError("native R10 sample count mismatch")
    return arrivals


def read_bag(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage
    from attribute_tf_drop import tolerance_facts
    params = ROOT/"experiments/nav/nav2_robot4.yaml"
    gate, _ = health.gate_tolerance(tolerance_facts(params))
    window, why = health.read_analysis_window(bag, 4, 1200)
    if why:
        raise ValueError(why)
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
            rosbag2_py.ConverterOptions("", ""))
    rd.set_filter(rosbag2_py.StorageFilter(topics=["/tf","/clock"]))
    tf, clock = [], []
    while rd.has_next():
        topic, data, recv = rd.read_next()
        if topic == "/clock":
            t = deserialize_message(data, Clock).clock
            clock.append((recv, t.sec*NS+t.nanosec))
        else:
            for tr in deserialize_message(data, TFMessage).transforms:
                if (tr.header.frame_id, tr.child_frame_id) == ("robot_4/odom","robot_4/base_footprint"):
                    t = tr.header.stamp
                    tf.append((t.sec*NS+t.nanosec, recv))
    return r10(tf, clock, window["sim_lo"], window["sim_hi"], gate), clock


def windows(arrivals, clock, report):
    recvs = [r for r, _ in clock]
    keyed = {(r["epoch"], r["stamp_ns"]): r for r in report["rows"]}
    def attach(sample):
        row = keyed.get((0, sample["stamp_ns"]))
        if report["simulation_resets"] != 0:
            row = None  # registered single-window bag has no certified reset mapping
        return dict(**sample, trace=row)
    crossings = [a for a in arrivals if a["over"]]
    result = []
    ages = sorted(v["age_ms"] for v in arrivals)
    normal_limit = ages[int(.9*(len(ages)-1))] if ages else None
    for a in crossings:
        center = a["recv_ns"]
        start, end = center-5*NS, center+2*NS
        nearby = [v for v in arrivals if start <= v["recv_ns"] <= end]
        ordinary = [v for v in nearby if not v["over"] and v["age_ms"] <= normal_limit]
        before = [v for v in ordinary if v["recv_ns"] < center]
        after = [v for v in ordinary if v["recv_ns"] > center]
        controls = [attach(v) for v in before[-1:]+after[:1]]
        crossed = attach(a)
        for ctrl in controls:
            ctrl["crossing_minus_ordinary_age_ms"] = a["age_ms"]-ctrl["age_ms"]
            if crossed["trace"] and ctrl["trace"]:
                for metric in ("elapsed_ns", "separation_ns"):
                    x, y = crossed["trace"][metric], ctrl["trace"][metric]
                    ctrl["crossing_minus_ordinary_"+metric] = {k:x[k]-y[k] for k in x.keys() & y.keys()}
        idx = bisect_left(recvs, center)
        bracket = clock[max(0,idx-1):idx+1]
        trace_keys = []
        for row in report["rows"]:
            if any(bounds and bounds[0] <= end and bounds[1] >= start
                   for obs in row["observations"].values() if (bounds := obs["wall_bounds_ns"])):
                trace_keys.append([row["epoch"],row["stamp_ns"]])
        result.append(dict(bounds_wall_ns=[start,end], covered_by_clock=bool(recvs and recvs[0]<=start and end<=recvs[-1]),
                           crossing=crossed, clock_bracket_ns=bracket,
                           arrivals=nearby, ordinary=controls,
                           intersecting_trace_keys=trace_keys))
    return dict(samples=len(arrivals), ordinary_p90_limit_ms=normal_limit, maximum_age_ms=max((s["age_ms"] for s in arrivals),default=None),
                recv_exposure_ns=([arrivals[0]["recv_ns"],arrivals[-1]["recv_ns"]] if arrivals else []),
                crossings=len(crossings), windows=result)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trace", type=Path)
    p.add_argument("--bag", type=Path, help="MCAP directory from the same diagnostic acquisition")
    args = p.parse_args()
    report = join(args.trace.resolve())
    if args.bag:
        if args.bag.resolve().name != report["run"]:
            p.error("MCAP and trace directories must share the same unique run name")
        report["bag"] = str(args.bag.resolve())
        try:
            arrivals, clock = read_bag(args.bag)
            report["r10"] = windows(arrivals, clock, report)
        except ValueError as exc:
            report["r10"] = {"unavailable": str(exc)}
    json.dump(report, sys.stdout, separators=(",",":"))
    print()
    if "unavailable" in report.get("r10", {}):
        sys.exit(2)
