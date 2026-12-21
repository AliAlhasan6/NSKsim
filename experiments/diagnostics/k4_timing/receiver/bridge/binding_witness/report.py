"""Recompute the paired summary from sealed parent receipts and raw journals."""
import json
from pathlib import Path
import random
from statistics import median, quantiles
import sys

from inventory import require
from verify import PAIRS, SIZE, review, schedule


def distribution(values):
    q = quantiles(values, n=100, method="inclusive")
    return dict(min=min(values), p25=q[24], median=median(values), p75=q[74],
                p95=q[94], max=max(values))


def difference(values):
    rng = random.Random(5101)
    draws = [median(rng.choices(values, k=len(values))) for _ in range(10000)]
    q = quantiles(draws, n=40, method="inclusive")
    return dict(**distribution(values), median_interval95=[q[0], q[38]], paired=values)


def summarize(results):
    # All failures, including secondary ones, must match the specific injection.
    incomplete = {"lifecycle", "terminal", "conditional", "phase order", "worker order"}
    controls = {
        "wrong": {"provider"},
        "missing": incomplete | {"launch", "activation", "generation", "count", "mandatory"},
        "kill": incomplete | {"native wait", "application output", "count"},
        "overflow": incomplete | {"capacity", "loss or incomplete", "mandatory"},
        "repeat": {"generation", "loss or incomplete", "count", "lifecycle", "terminal",
                   "object identity", "lifecycle source", "caller", "provider", "definition index"},
    }
    for label, mode in schedule():
        failed = set(results[label]["failures"])
        require(failed == controls.get(mode, set()), (label, failed))
    require(results["repeat"]["generations"] == 2 and results["overflow"]["lost"] == 20
            and results["missing"]["generations"] == 0, "negative controls")
    metrics = {}
    enabled = [results[f"{i:02}-on"] for i in range(PAIRS)]
    disabled = [results[f"{i:02}-off"] for i in range(PAIRS)]
    for key in enabled[0]["metrics"]:
        a = [r["metrics"][key] for r in disabled]
        b = [r["metrics"][key] for r in enabled]
        delta = [y-x for x, y in zip(a, b)]
        metrics[key] = dict(off=distribution(a), on=distribution(b), ns=difference(delta),
                            percent=difference([100*d/x for d, x in zip(delta, a)]))
    return dict(pairs=PAIRS, journal_bytes=SIZE, metrics=metrics,
                bindings=sum(len(r["bindings"]) for r in enabled),
                orders=len({tuple(r["bindings"]) for r in enabled}),
                overlaps=sum(r["overlap"] for r in enabled),
                qualification="synthetic only", authorization="BLOCK")


if __name__ == "__main__":
    folder, seal = sys.argv[1:]
    print(json.dumps(summarize(review(Path(folder), seal)), sort_keys=True, indent=2))
