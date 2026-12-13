"""Offline cross-checks for the benchmark and retained K4 bags; never starts ROS nodes."""
import argparse
import csv
import json
import os
from pathlib import Path
from statistics import median
from verify import ROOT, join, read_bag, windows


def quantiles(values):
    values = sorted(values)
    return dict(n=len(values), median=median(values), p99=values[int(.99*(len(values)-1))], max=values[-1])


def benchmark(folder):
    with (folder/"cost.csv").open(newline="") as f:
        costs = list(csv.DictReader(f))
    measured = join(folder/"bench")
    assert not measured["issues"] and measured["simulation_resets"] == 0
    assert len(measured["rows"]) == 400
    assert all(not row["missing"] and not row["ambiguous"] and row["causal_order_ok"]
               for row in measured["rows"])
    per_tap = {}
    for key, w in measured["writers"].items():
        stream, stage = key.split("-")
        rows = [r for r in costs if (r["stream"],r["stage"]) == (stream,stage)]
        assert len(rows) == w["attempted"] == (2000 if stream=="clock" else 400)
        assert w["dropped"] == w["calibration_dropped"] == 0
        per_tap[key] = timing(rows)
    overflow = join(folder/"overflow")
    w = overflow["writers"]["pose-E"]
    assert (w["attempted"],w["dropped"]) == (65539,3)
    return dict(per_tap=per_tap, aggregate=timing(costs), elapsed_target_s=20,
                memory_bytes=dict(samples=(65536+262144)*3*16,calibration=4096*24*6),
                dropped=sum(w["dropped"] for w in measured["writers"].values()),
                forced_overflow=dict(attempted=w["attempted"],dropped=w["dropped"]))


def timing(rows):
    enabled=[int(r["enabled_ns"]) for r in rows]
    disabled=[int(r["disabled_ns"]) for r in rows]
    return dict(enabled_ns=quantiles(enabled),disabled_ns=quantiles(disabled),
                paired_overhead_ns=quantiles([x-y for x,y in zip(enabled,disabled)]))


def check_objects(folder):
    import ctypes
    from objects import baseline, mapped
    build = folder/"build"
    diagnostic = json.loads((build/"diagnostic.json").read_text())
    assert baseline() == json.loads((build/"baseline.json").read_text())
    assert diagnostic == json.loads((build/"mapped-offline.json").read_text())
    wrong = "/usr/lib/x86_64-linux-gnu/libgz-sim8.so.8.16.0"
    handle = ctypes.CDLL(wrong)
    try:
        mapped(os.getpid(), "sim", diagnostic)
    except ValueError as exc:
        assert wrong in str(exc)
        return dict(baseline_verified=True, diagnostic_maps_verified=True,
                    coinstalled_object=handle._name, rejection=str(exc))
    raise AssertionError("co-installed Gazebo Sim 8.16.0 accepted")


def bags():
    out = {}
    for a, expected in [(1,55),(2,4)]:
        path = ROOT/f"experiments/logs/b3/b3_room_74_a{a}_k4"
        arrivals, clock = read_bag(path)
        # Production bags have no probe events.
        result = windows(arrivals,clock,dict(rows=[], simulation_resets=0))
        assert result["crossings"] == expected
        assert all(w["covered_by_clock"] and w["ordinary"] for w in result["windows"])
        out[path.name] = {k:v for k,v in result.items() if k != "windows"}
        out[path.name]["events"] = [dict(stamp_ns=w["crossing"]["stamp_ns"],bounds=w["bounds_wall_ns"],
             age_ms=w["crossing"]["age_ms"],ordinary_ms=[v["age_ms"] for v in w["ordinary"]])
             for w in result["windows"]]
    return out


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("check",choices=["bags","benchmark","objects"])
    p.add_argument("--evidence",type=Path)
    a=p.parse_args()
    if a.check == "bags":
        result = bags()
    else:
        if not a.evidence:
            p.error("--evidence is required for this check")
        result = {"benchmark": benchmark, "objects": check_objects}[a.check](a.evidence)
    print(json.dumps(result, indent=2))
