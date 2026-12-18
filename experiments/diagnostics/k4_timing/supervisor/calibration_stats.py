"""Bounded reductions of W3a records. No host readers or policy."""
from collections import Counter
from statistics import median

from .host_observer import ACTIVE, UNKNOWN, failed

SECOND = 1_000_000_000
ORDER = ("ABDC", "BCAD", "CDBA", "DACB")
CPU = ("user_ns", "system_ns", "child_user_ns", "child_system_ns")


def usage(elapsed, cpu):
    total = sum(cpu)
    return dict(zip(CPU, cpu), elapsed_ns=elapsed, total_cpu_ns=total,
                one_core_pct=100 * total / elapsed if elapsed > 0 else None)


def distribution(values):
    data = sorted(v for v in values if v is not None)
    n = len(data)
    if not n:
        return dict(n=0, reason="insufficient_observations")
    return dict(n=n, mean=sum(data) / n, median=median(data),
                p95=data[(95*n-1)//100], p99=data[(99*n-1)//100], maximum=data[-1])


def reduce_record(record):
    """Retain counts, never an expanding set of PID keys or poll payloads."""
    raw, findings = record["raw"], record["findings"]
    scope = findings["visibility"]
    counts = Counter({k: scope[k] for k in ("listed", "identities", "counters", "markers")})
    counts["partial_visibility"] = int(not scope["complete"])
    errors = Counter()
    marks = set()
    if not scope["complete"]:
        marks.add("partial_visibility")

    def track(group, item):
        counts[group + "." + item["state"]] += 1
        if "reason" in item:
            errors[group + "." + item["reason"]] += 1
        for gap in item.get("gaps", []):
            errors[group + "." + gap] += 1

    def error(group, value):
        if failed(value):
            errors[group + "." + value["error"]] += 1

    track("visibility", scope)
    filesystem = raw["filesystem"]
    error("available", filesystem.get("available"))
    if filesystem.get("allocated") != {"error": "not_sampled"}:
        error("allocated", filesystem.get("allocated"))
    for group, value in raw.items():
        error(group, value)
        if group in ("visibility", "units", "locks", "database", "devices"):
            for name, child in value.items():
                error(group + "." + name, child)
    if not failed(raw["inventory"]):
        for row in raw["inventory"].values():
            error("identity", row)
            error("marker", row.get("marker"))
            error("write_bytes", row.get("write_bytes"))

    maintenance = findings["maintenance"]
    for name in ("current", "transitions"):
        item = maintenance[name]
        track(name, item)
        for signal in item["signals"]:
            if signal.startswith("marker:"):
                signal = "marker:" + signal.split(":")[-1]
            counts[name + ".signal." + signal] += 1
        if item["state"] == ACTIVE:
            marks.add("maintenance_indicator")
        if set(item["gaps"]) - {"no_baseline"}:
            marks.add("maintenance_coverage_gap")
    for holders in maintenance["owners"].values():
        for holder in holders:
            counts["lock_owner." + holder["correlation"]] += 1
    for name in maintenance["scheduled"]:
        counts["scheduled." + name] += 1

    processes = findings["processes"]
    counts["attribution.UNKNOWN"] += 1
    if "state" in processes:
        track("process_interval", processes)
    for event in processes.get("events", {}).values():
        track("process", event)
        if "delta_bytes" in event:
            owner = event["owner"]
            counts["writes_bytes." + owner] += event["delta_bytes"]
            counts["pairs." + owner] += 1
            if event["delta_bytes"] and owner != "diagnostic":
                marks.add("review_" + owner + "_writes")

    fs = findings["filesystem"]
    track("filesystem", fs)
    for key in ("available_loss", "unattributed"):
        if key in fs:
            counts[key + "_bytes"] += fs[key]
            counts[key + "_pairs"] += 1
    if "allocation_growth" in fs:
        counts["growth_bytes"] += sum(fs["allocation_growth"].values())
    if fs["state"] == ACTIVE:
        marks.add("review_unattributed_loss")
    devices = findings["devices"]
    if "state" in devices:
        track("devices", devices)
    else:
        for name, device in devices.items():
            track(name, device)
            if "write_bytes" in device:
                counts[name + "_bytes"] += device["write_bytes"]
                counts[name + "_pairs"] += 1
    return dict(counts=counts, errors=errors, annotations=sorted(marks))


def summarize(windows):
    slots = [slot for w in windows for slot in w["slots"]]
    done = [s for s in slots if s["status"] == "completed"]
    counts, errors = Counter(), Counter()
    annotations = set()
    for slot in slots:
        if "coverage" in slot:
            coverage = slot["coverage"]
            counts.update(coverage["counts"])
            errors.update(coverage["errors"])
            annotations.update(coverage["annotations"])
    elapsed = sum(w["usage"]["elapsed_ns"] for w in windows)
    cpu = [sum(w["usage"][key] for w in windows) for key in CPU]
    size = sum(s.get("bytes", 0) for s in slots)
    losses = [w["free_start"] - w["free_end"] for w in windows
              if w.get("free_end") is not None]
    status = Counter(s["status"] for s in slots)
    return dict(windows=len(windows), finished=sum(w["finished"] for w in windows),
                scheduled=len(slots), completed=len(done), missing=len(slots)-len(done),
                missed=status["missed"], dropped=status["dropped"], cancelled=status["cancelled"],
                unpersisted=sum(s["status"] == "completed" and "file" not in s
                                for w in windows if w["condition"] in "CD" for s in w["slots"]),
                incomplete_sources=sum(s.get("incomplete", False) for s in slots),
                overrun_ns=sum(w["overrun_ns"] for w in windows),
                usage=usage(elapsed, cpu), bytes=size,
                bytes_per_second=size * SECOND / elapsed if elapsed > 0 else None,
                boundary_loss_bytes=sum(losses) if losses else None, boundary_pairs=len(losses),
                coverage=counts, errors=errors, annotations=sorted(annotations),
                **{key: distribution(s.get(key) for s in slots) for key in (
                    "latency_ns", "collection_ns", "lateness_ns", "interval_ns", "gap_ns",
                    "serialization_ns", "write_ns", "walk_ns", "filesystem_ns")})


def compare(groups):
    result = {}
    for after, before in ("BA", "CB", "DC"):
        left, right = groups.get(after), groups.get(before)
        key = after + "-" + before
        if not (left and right and left["finished"] and right["finished"]):
            result[key] = dict(reason="incomplete_pair")
            continue

        def subtract(a, b):
            return a-b if a is not None and b is not None else None

        result[key] = dict(
            cpu_ns=left["usage"]["total_cpu_ns"] - right["usage"]["total_cpu_ns"],
            one_core_points=subtract(left["usage"]["one_core_pct"], right["usage"]["one_core_pct"]),
            bytes=left["bytes"] - right["bytes"],
            boundary_loss_bytes=subtract(left["boundary_loss_bytes"], right["boundary_loss_bytes"]),
            mean_latency_ns=subtract(left["latency_ns"].get("mean"), right["latency_ns"].get("mean")),
            missing=subtract(left["missing"], right["missing"]) if before != "A" else None)
    return result


def analysis(windows):
    repetitions = []
    for rep in range(1, 5):
        groups = {w["condition"]: summarize([w]) for w in windows if w["rep"] == rep}
        repetitions.append(dict(rep=rep, conditions=groups, paired=compare(groups)))
    pooled = {c: summarize([w for w in windows if w["condition"] == c]) for c in "ABCD"}
    return dict(repetitions=repetitions, pooled=pooled)


def report(summary):
    lines = ["# W3b.1 calibration", "",
             f'{summary["source"]} | {summary["termination"]} | {summary["visibility"]}',
             "", "Times in ns. CPU includes waited children, percent of one core.",
             "Missing values use a dash. See summary.json for coverage gaps and pairs.", "",
             "| Rep | Condition | Done / scheduled | Missed | P95 latency | CPU % | Bytes | Flags |",
             "|---|---|---|---|---|---|---|---|"]
    for group in [*summary["repetitions"], dict(rep="All", conditions=summary["pooled"])]:
        for c, row in group["conditions"].items():
            pct = row["usage"]["one_core_pct"]
            flags = ", ".join(row["annotations"]) or "-"
            if c == "A" or not row["completed"]:
                flags = "unobserved"
            if row["finished"] < row["windows"]:
                flags += " interrupted"
            lines.append(f'| {group["rep"]} | {c} | {row["completed"]} / {row["scheduled"]} '
                         f'| {row["missed"]} | {row["latency_ns"].get("p95", "-")} '
                         f'| {format(pct, ".4g") if pct is not None else "-"} | {row["bytes"]} | {flags} |')
    lines.extend(["", "Descriptive only. Retain all intervals, including flagged ones.", ""])
    return "\n".join(lines).encode()
