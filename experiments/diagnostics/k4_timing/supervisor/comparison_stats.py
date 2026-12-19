"""Descriptive reductions. Windows are paired within repetitions, never across them."""
from collections import Counter

from .calibration_stats import distribution
from .candidate_space import natural
from .comparison_adapter import EXPENSIVE, FREQUENT, FULL, tiers


def difference(left, right):
    if left is not None and right is not None:
        return left - right


def total(values):
    values = list(values)
    if values and None not in values:
        return sum(values)


def usage(elapsed, main, workers):
    cpu = total([main, *workers.values()])
    if not natural(elapsed) or not natural(main) or not all(map(natural, workers.values())):
        cpu = None
    return dict(elapsed_ns=elapsed, main_ns=main, workers_ns=workers, cpu_ns=cpu,
                one_core_pct=100 * cpu / elapsed if cpu is not None and elapsed > 0 else None)


def worker_costs(workers):
    """wait4 is inclusive. Partition it, never add it to the worker snapshots."""
    costs = {}
    for tier, info in workers.items():
        ready, stopped = info.get("ready_cpu"), info.get("stopped_cpu")
        waited = total(w["cpu_ns"] for w in info.get("waits", []))
        info["waited_inclusive_ns"] = waited
        if not (ready and stopped and len(ready) == len(stopped) == 2
                and all(map(natural, [*ready, *stopped, waited])) and info["reaped"]
                and all(a <= b for a, b in zip(ready, stopped))):
            costs[tier] = None
            continue
        own, children = [b-a for a, b in zip(ready, stopped)]
        info.update(worker_ns=own, queries_ns=children, startup_ns=sum(ready),
                    shutdown_ns=waited-sum(stopped))
        costs[tier] = own + children
    return costs


METRICS = ("jitter_ns", "dispatch_delay_ns", "collection_ns", "end_to_end_ns",
           "ipc_ns", "encode_ns", "decode_ns", "handoff_ns", "interval_ns", "gap_ns", "walk_ns")
SLOT_METRICS = ("serialization_ns", "write_ns", "serialization_cpu_ns", "write_cpu_ns",
                "scheduler_gap_ns", "wake_lag_ns")


def tier_summary(slots, tier):
    jobs = [s["jobs"][tier] for s in slots if tier in s["jobs"]]
    decisions = Counter(s.get("decisions", {}).get(tier, "cancelled") for s in slots)
    ages = [j["receipt_ns"]-j["start_ns"] for j in jobs if "receipt_ns" in j]
    signals, inventory = Counter(), Counter()
    for job in jobs:
        signals.update(job.get("unit_indicators", []))
        if "inventory_counts" in job:
            inventory.update(job["inventory_counts"])
    calls = Counter(name for j in jobs for name in j.get("calls", {}))
    return dict(opportunities=len(slots), dispatched=len(jobs),
                started=sum("start_ns" in j for j in jobs),
                completed=sum("receipt_ns" in j for j in jobs),
                invalidated=sum(j.get("invalidated", False) for j in jobs),
                inventory_invalidated=sum(j.get("inventory_invalidated", False) for j in jobs),
                missed=decisions["missed"], cancelled=decisions["cancelled"],
                unsampled=decisions["unsampled"], calls=calls,
                unit_indicators=signals, inventory_counts=inventory,
                timeouts=sum(j.get("timeout", False) for j in jobs),
                evidence_age_ns=distribution(ages),
                **{k: distribution(j.get(k) for j in jobs) for k in METRICS})


def summarize(windows, condition):
    slots = [s for w in windows for s in w["slots"]]
    groups = {t: tier_summary(slots, t) for t in tiers(condition)}
    costs = [w["usage"] for w in windows if "usage" in w]
    elapsed = sum(c["elapsed_ns"] for c in costs)
    cpu = usage(elapsed, total(c["main_ns"] for c in costs),
                {t: total(c["workers_ns"].get(t) for c in costs) for t in groups})
    for tier, group in groups.items():
        workers = [w.get("workers", {}).get(tier, {}) for w in windows]
        group["cpu"] = {k: total(w.get(k) for w in workers) for k in
                        ("worker_ns", "queries_ns", "startup_ns", "shutdown_ns")}
    primary = FULL if FULL in groups else FREQUENT
    outcomes, signals, gaps, triggers = Counter(), Counter(), Counter(), Counter()
    coverage = Counter()
    ages = {tier: [] for tier in (FREQUENT, EXPENSIVE)}
    for slot in slots:
        triggers.update(slot.get("triggers", []))
        job = slot["jobs"].get(primary, {})
        if "view" not in job or job.get("invalidated"):
            continue
        view = job["view"]
        maintenance = view["maintenance"]
        outcomes[maintenance["state"]] += 1
        signals.update(maintenance["positive"])
        signals.update("change." + name for name in maintenance["changes"])
        gaps.update(maintenance["gaps"])
        scope = view["visibility"]
        gaps.update(f"{k}.{v}" for k, v in scope["gaps"].items())
        coverage["views"] += 1
        coverage["unknown_maintenance"] += int(maintenance["coverage"] == "UNKNOWN")
        if scope["listed"] is not None:
            coverage["inventory_views"] += 1
            for key in ("listed", "identities", "markers", "counters"):
                coverage[key] += scope[key]
        for tier, key in ((FREQUENT, "visibility"), (EXPENSIVE, "units")):
            ages[tier].append(view.get("components", {}).get(key, {}).get("age_ns"))
    pairs = [s["pair"] for s in slots if "residual" in s.get("pair", {})]
    loss = [w["free_start"]-w["free_end"] for w in windows if "free_end" in w]
    return dict(windows=len(windows), finished=sum(w["finished"] for w in windows),
                boundary_loss=total(loss), boundary_pairs=len(loss),
                scheduled=len(slots), tiers=groups, usage=cpu, triggers=triggers,
                startup_ns=distribution(w.get("startup_ns") for w in windows),
                shutdown_ns=distribution(w.get("shutdown_ns") for w in windows),
                bytes=sum(s.get("bytes", 0) for s in slots),
                file_allocated=sum(s.get("allocated", 0) for s in slots),
                pairs=len(pairs), missing_pairs=sum("reason" in s.get("pair", {}) for s in slots),
                unpaired_writes=sum(s.get("unpaired", False) for s in slots),
                **{k: total(p[k] for p in pairs) for k in
                   ("fixture_growth", "observer_growth", "available_loss", "residual")},
                coverage=coverage, maintenance=outcomes, signals=signals, gaps=gaps,
                ages_ns={t: distribution(values) for t, values in ages.items()},
                **{k: distribution(s.get(k) for s in slots) for k in SLOT_METRICS})


def contrast(groups, after, before):
    a, b = groups.get(after), groups.get(before)
    if not (a and b and a["finished"] and b["finished"]):
        return dict(reason="incomplete_pair")
    fast, slow, full = a["tiers"][FREQUENT], a["tiers"][EXPENSIVE], b["tiers"][FULL]
    result = {k: difference(a[k], b[k]) for k in
              ("bytes", "file_allocated", "observer_growth", "fixture_growth",
               "available_loss", "residual", "boundary_loss")}
    result.update(cpu_ns=difference(a["usage"]["cpu_ns"], b["usage"]["cpu_ns"]),
                  one_core_points=difference(a["usage"]["one_core_pct"], b["usage"]["one_core_pct"]))
    for label, tier in (("frequent", fast), ("expensive", slow)):
        result[label] = {k: tier[k]-full[k] for k in
                         ("started", "completed", "missed", "timeouts", "unsampled", "invalidated")}
        for metric in ("collection_ns", "end_to_end_ns"):
            result[label][metric] = {k: difference(tier[metric].get(k), full[metric].get(k))
                                     for k in ("median", "p95", "maximum")}
    for label in ("unit_indicators", "inventory_counts", "maintenance", "coverage", "signals", "gaps"):
        if label in ("unit_indicators", "inventory_counts"):
            left, right = slow[label], full[label]
            observed = slow["completed"] and full["completed"]
        else:
            left, right = a[label], b[label]
            observed = a["coverage"].get("views") and b["coverage"].get("views")
        result[label] = ({k: left.get(k, 0) - right.get(k, 0) for k in left.keys() | right.keys()}
                         if observed else None)
    return result


def analysis(windows):
    repetitions = []
    for rep in range(1, 5):
        groups = {w["condition"]: summarize([w], w["condition"])
                  for w in windows if w["rep"] == rep}
        repetitions.append(dict(rep=rep, conditions=groups,
                                paired={a+"-"+b: contrast(groups, a, b) for a, b in ("BA", "DC")}))
    pooled = {c: summarize([w for w in windows if w["condition"] == c], c) for c in "ABCD"}
    paired = {key: {metric: distribution(r["paired"][key].get(metric) for r in repetitions)
                    for metric in ("cpu_ns", "one_core_points", "bytes")}
              for key in ("B-A", "D-C")}
    return dict(repetitions=repetitions, pooled=pooled, paired_distributions=paired)


def report(summary):
    lines = ["# W3b.4 comparative monitoring", "", summary["source"],
             f"Collection failures {summary['failures']}", "",
             "Check receipt, manifest and exit status. Missing values are unavailable.", "",
             "| Rep | Condition | Tier | Replies / slots | Missed | Omitted | P95 end-to-end ns | Window CPU % |",
             "|---|---|---|---|---|---|---|---|"]
    for row in summary["repetitions"]:
        for condition, data in sorted(row["conditions"].items()):
            for tier, counts in sorted(data["tiers"].items()):
                lines.append(f"| {row['rep']} | {condition} | {tier} | {counts['completed']} / "
                             f"{counts['opportunities']} | {counts['missed']} | {counts['unsampled']} | "
                             f"{counts['end_to_end_ns'].get('p95', '-')} | {data['usage']['one_core_pct']} |")
    lines.extend(["", "## Derived differences in percentage points", ""])
    for row in summary["repetitions"]:
        for name, result in row["paired"].items():
            lines.append(f"* Rep {row['rep']} {name} {result.get('one_core_points', 'unavailable')}")
    lines.extend(["", "Descriptive only. See summary.json for gaps, signals and partial windows.",
                  "Between-poll activity and interference causality remain unknown.", ""])
    return "\n".join(lines).encode()
