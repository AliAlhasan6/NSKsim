"""Registered calculations on the four relevant synthetic decoded topics only."""
from bisect import bisect_left
import csv
from itertools import pairwise
import math
import struct

from .. import verify
from .reservation_fs import require
from .w4c_fixture import SPEC

health, NS = verify.health, verify.NS
COMMAND = "/robot_4/cmd_vel"
MCAP = SPEC["mcap"]
TOPICS = {MCAP["clock"]: "clock", MCAP["pose"]: "pose", MCAP["transform"]: "tf4", COMMAND: "cmd"}


def seconds(stamp):
    sec, ns = divmod(stamp, NS)
    return sec + ns/1e9


def decode(stream, extracted):
    """Compare every relevant log/header/publish triple in traversal order."""
    rows = {name: [] for name in TOPICS.values()}
    # Keep exact epoch ns alongside the registered health inputs. Chronology
    # is assessed separately so a bad publication cannot hide a measured age.
    rows["timestamps"] = {name: [] for name in TOPICS.values()}
    prev = 0
    triple = struct.Struct("<5sqqq")
    for topic, recv, stamp, pub, a, b in csv.reader(stream):
        key = TOPICS[topic]
        recv, stamp, pub = int(recv), int(stamp), int(pub)
        require(prev < recv, "receive order")
        prev = recv
        require(stamp >= 0, "timestamp")
        rows["timestamps"][key].append((recv, stamp, pub))
        if key == "cmd":
            v, w = float(a), float(b)
            require(stamp == 0 and math.isfinite(v) and math.isfinite(w), "command")
            cmd = (recv/NS, v, w)
            rows[key].append(cmd)
            if health.first_nonzero_cmd([cmd]) is None:
                continue
        else:
            require([a, b] == (MCAP["frames"] if key == "tf4" else ["", ""]), "TF frames")
            rows[key].append((recv, stamp))
        require(extracted.read(triple.size) == triple.pack(key.encode(), recv, stamp, pub),
                "extraction disagreement " + key)
    require(not extracted.read(1), "extra extracted rows")
    return rows


def grid(window, stream):
    lo, hi = window["sim_lo_ns"], window["sim_hi_ns"]
    step = SPEC["clock_step_ns" if stream == "clock" else "pose_step_ns"]
    return range(lo + (-lo % step), hi+1, step)


def coverage(stamps, window, stream):
    lo, hi = window["sim_lo_ns"], window["sim_hi_ns"]
    keys = grid(window, stream)
    require(all(x < y for x, y in pairwise(stamps)), "duplicate or inverted " + stream)
    require([k for k in stamps if lo <= k <= hi] == list(keys), "registered gap " + stream)
    return dict(before=sum(k < lo for k in stamps), registered=len(keys),
                after=sum(k > hi for k in stamps))


def window(rows):
    clocks = rows["clock"]
    cmd = health.first_nonzero_cmd(rows["cmd"])
    require(cmd is not None, "missing nonzero K4 command")
    require(clocks and all(a < b and t-s == SPEC["clock_step_ns"]
                           for (a, s), (b, t) in pairwise(clocks)),
            "missing or unordered clock")
    found = health.sim_window(((r/NS, seconds(s)) for r, s in clocks), cmd, 1200)
    require(found is not None, "clock anchor or endpoint unavailable")
    start, end, sim_end = found
    result = health.window_from(start, 1200, cmd, end, sim_end, COMMAND)
    lo, hi = result["sim_lo_ns"], result["sim_hi_ns"]
    require(lo % SPEC["clock_step_ns"] == 0, "off-grid anchor")
    result["end_receive_ns"], = [r for r, s in clocks if r/NS > cmd and s == hi]
    require(result["end_receive_ns"]/NS == end, "native endpoint disagreement")
    result["counts"] = {key: coverage([s for _, s in rows[key]], result, key)
                        for key in ("clock", "pose", "tf4")}
    return result


def tolerance():
    from experiments.analysis.attribute_tf_drop import tolerance_facts
    params = verify.ROOT / "experiments/nav/nav2_robot4.yaml"
    gate, decl = health.gate_tolerance(tolerance_facts(params))
    require(gate == .2, "registered tolerance unavailable or changed")
    return gate, decl


def measure(rows, bounds):
    gate, decl = tolerance()
    tf = [(s, r) for r, s in rows["tf4"]]
    clocks = rows["clock"]
    arrivals = verify.r10(tf, clocks, bounds["sim_lo"], bounds["sim_hi"], gate)
    expected = grid(bounds, "pose")
    full = (bool(arrivals) and [a["stamp_ns"] for a in arrivals] == list(expected)
            and arrivals[0]["prev_newest_ns"] == expected[0] - SPEC["pose_step_ns"])
    crossed = [a for a in arrivals if a["over"]]
    peak = max(arrivals, key=lambda a: a["age_ms"], default=None)
    recvs = [r for r, _ in clocks]
    for sample in crossed + ([peak] if peak else []):
        i = bisect_left(recvs, sample["recv_ns"])
        sample["clock_bracket_ns"] = clocks[max(0, i-1):i+1]
    return dict(available=full, samples=len(arrivals), expected=len(expected),
                recv_exposure_ns=[arrivals[0]["recv_ns"], arrivals[-1]["recv_ns"]] if arrivals else [],
                gate_s=gate, declaration=decl, crossings=len(crossed) if full else None,
                observed_crossings=crossed, maximum_age_ms=peak["age_ms"] if peak else None,
                maximum=peak, cause="unassigned")
