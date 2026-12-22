"""Offline pilot measurements. All durations in ns. No registered arrival window."""
from collections import Counter
import csv
from itertools import pairwise
from statistics import median

from .... import verify
from ....supervisor import w4c_streams as streams
from .bridge_contract import NS, ORDER, require, schedule

WIRE = list(schedule())
MARKERS = [(stamp, i) for i, (topic, stamp) in enumerate(WIRE, 1) if topic == 23]
KEYS = [s for s, _ in MARKERS]


def distribution(values):
    rows = sorted(values)

    def percentile(p):
        lo, f = divmod((len(rows)-1)*p, 100)
        return rows[lo] + (rows[lo+1]-rows[lo])*f/100 if f else rows[lo]

    return {f"p{p}": percentile(p) for p in (50, 95, 99)} | {"max": rows[-1]}


def emissions(folder, publisher):
    with (folder/"emissions.csv").open() as f:
        header, *rows = csv.reader(f)
    require(header == ["stamp_ns", "E", "returned", "count"], "emission fields")
    rows = [tuple(map(int, row)) for row in rows]
    require([(s, n) for s, _, _, n in rows] == MARKERS and
            all(publisher["start"]+NS//2+(5*i+4)*10_500_000 <= a <= b
                for i, (_, a, b, _) in enumerate(rows)) and
            all(a[2] <= b[1] for a, b in pairwise(rows)), "emission sequence or counts")
    log = (folder/"publish.log").read_text().split()
    require(log[:-1] == ["120", "blocks", "6450", "messages"] and
            rows[-1][2] <= int(log[-1]) <= publisher["end"]-NS//2, "publisher timing or drain")
    return [a for _, a, _, _ in rows]


def export_order(pid):
    return [("boundary", 128), (f"pose-P-{pid}.csv", 128), (f"pose-B-{pid}.csv", 128),
            ("callbacks.bin", 256), ("callbacks.bin", 8), ("samples.bin", 256),
            ("samples.bin", 8), ("footer", 128), (f"receiver-{pid}.csv", 128)]


def callbacks(folder):
    path = folder/"service"
    calls = list(streams.records(path/"callbacks.bin", 6450))
    require([(topic, stamp) for stamp, *_, topic in calls] == WIRE, "callback sequence or loss")
    return calls


def instrumentation(folder, spec, row):
    pid = row["bridge"]["pid"]
    threads = row["active"]["threads"]
    path = folder/"service"
    trace = folder/spec["trace"]
    limits = streams.boundary(path/"boundary", pid)
    counts = limits["counts"]
    samples = counts["S"]
    require(counts == dict(R=120, D=120, O=6330, C=6450, S=samples), "admission counts")
    cut = limits["cutoff"]
    require(row["sigint"] <= cut <= limits["joined"] <= row["bridge"]["end"]
            and limits["pending"] <= 1, "drain time or unexplained occupancy")
    rx, ids = streams.receiver(trace/f"receiver-{pid}.csv", pid, threads, limits)
    for stage in "RD":
        require([r[0] for r in rx[stage]] == KEYS, "receiver keys")
    lines = (path/"footer").read_text().splitlines()
    names = [arg.split("@")[0] for arg in spec["bridge"]["argv"][1:]]
    require(lines[:3] == [f"pid {pid}", "callbacks 6450 6450 0", f"samples {samples} 0"]
            and lines[4:] == ["topic "+n for n in names], "service footer")
    title, worker, worker_cpu = lines[3].split()
    reader = ids["reader"]
    require(title == "sampler" and worker in threads and int(worker_cpu) > 0 and
            len({int(worker), reader, ids["io"]}) == 3, "sampler identity")
    data = list(streams.records(path/"samples.bin", samples))
    taps = {}
    last = limits["joined"]
    for stage in "PB":
        writer = verify.read_writer(trace/f"pose-{stage}-{pid}.csv", trace.name)
        cal = writer.cal
        require(not (writer.dropped or writer.cal_dropped or cal.steps) and
                2 <= len(cal.pairs) <= 4096 and
                row["bridge"]["start"] <= cal.pairs[0][0] and
                all(real > 0 for _, real, _ in cal.pairs) and
                last <= cal.pairs[-1][0] and cal.wall(cut) and
                [k for _, k, t in writer.events] == KEYS and
                all(cal.wall(t) for _, k, t in writer.events), "B/P keys or calibration")
        last = cal.pairs[-1][2]
        taps[stage] = [t for _, k, t in writer.events]
    events = row["exports"]
    require([(e["name"], e["mask"]) for e in events] == export_order(pid)
            and all(a["seen"] <= b["seen"] for a, b in pairwise(events))
            and limits["joined"] <= events[0]["seen"] and last <= events[2]["seen"]
            and events[-1]["seen"] <= row["bridge"]["end"] and
            int(worker) not in events[3]["tasks"], "export order or sampler still present")
    return limits, ids, int(worker_cpu), rx, taps, data, names


# Model one ns uncertainty per endpoint on each clock and up to 500 ppm
# rate error in either direction. Round 1.0005/0.9995 up to 1000/999.
WALL_SCALE, CPU_SCALE = 1000, 999
CLOCK_MARGIN = 2*(WALL_SCALE+CPU_SCALE)


def timing(row, emitted, calls, instruments):
    limits, ids, worker_cpu, rx, taps, data, names = instruments
    cut = limits["cutoff"]
    reader = ids["reader"]
    start = row["bridge"]["start"]
    prev, cpu = row["publish"]["start"]+NS//2, 0
    reads = iter(rx["D"])
    tightest = 0
    for stamp, a, b, c, d, tid, topic in calls:
        tick = stamp//10_000_000-1
        require(a >= row["publish"]["start"]+NS//2+tick*10_500_000, "callback before tick")
        require(tid == reader and prev <= a <= b <= row["publish"]["end"] and
                cpu <= c <= d <= b-start, "callback time or TID")
        if topic == 23:
            require(prev <= next(reads)[1] <= a, "reader D outside callback gap")
        # Both CPU reads are inside [a,b]. Include every earlier entry,
        # so jumps between spans and accumulated excess also fail. The
        # gap from leave to next enter alone would be too short a bound.
        tightest = max(tightest, WALL_SCALE*a-CPU_SCALE*c)
        require(CPU_SCALE*d+tightest <= WALL_SCALE*b+CLOCK_MARGIN,
                f"callback thread CPU exceeds wall bracket at {stamp} topic {topic}")
        prev, cpu = b, d
    k4 = [r for r in calls if r[-1] == 23]
    end = calls[0][1]
    counters = (0, 0, 0)
    for lo, hi, used, wait, slices, tid, state in data:
        require(tid == reader and end <= lo <= hi <= limits["drained"] and
                state in streams.TASK_STATES and max(used, wait) <= hi-start and
                all(x <= y for x, y in zip(counters, (used, wait, slices))), "sampler data")
        end, counters = hi, (used, wait, slices)
    gaps = [b[0]-a[0] for a, b in pairwise(data)]
    require(min(gaps) >= 10_000_000 and median(gaps) < 15_000_000 and
            data[0][0] <= k4[0][1] and data[-1][0] >= prev and
            (end <= cut or limits["pending"]), "cadence or coverage")
    # Two distinct threads are a lower bound. wait4 truncates user and
    # system separately, so the floor of their sum may be one us larger.
    budget = row["bridge"]["cpu_us"]
    require((max(cpu, counters[0])+worker_cpu)//1000 <= budget + 1 and
            worker_cpu <= limits["joined"]-start, "impossible thread accounting")
    timings = []
    for i, (_, a, z, c, d, _, _) in enumerate(k4):
        _, low, high = rx["R"][i]
        read = rx["D"][i][1]
        b, p = taps["B"][i], taps["P"][i]
        require(emitted[i] <= low <= read <= a <= b <= p <= z and high <= cut,
                "E/R/D/callback/B/P join")
        timings.append(dict(rd_lower=max(0, read-high), rd_upper=read-low, e_to_b=b-emitted[i],
                            d_to_entry=a-read, entry_to_b=b-a, b_to_p=p-b, p_to_exit=z-p,
                            callback=z-a, callback_cpu=d-c))
    metrics = dict(sampler_gap=distribution(gaps), sampler_cpu=int(worker_cpu),
                   runnable_wait=distribution(b[3]-a[3] for a, b in pairwise(data)),
                   scheduled_cpu=distribution(b[2]-a[2] for a, b in pairwise(data)),
                   slices=distribution(b[4]-a[4] for a, b in pairwise(data)),
                   emission_gap=distribution(b-a for a, b in pairwise(emitted)),
                   callback_all=distribution(b-a for _, a, b, *_ in calls),
                   callback_cpu_all=distribution(d-c for _, _, _, c, d, *_ in calls),
                   drain=limits["drained"]-cut, join=limits["joined"]-limits["drained"])
    for key in timings[0]:
        metrics[key] = distribution(r[key] for r in timings)
        metrics["initial_"+key] = timings[0][key]
        metrics["later_"+key] = distribution(r[key] for r in timings[1:])
    return dict(metrics=metrics, admitted=limits["counts"], receiver=ids, joined=len(timings),
                topic_counts=dict(Counter(names[t] for t, _ in WIRE)), missing=0,
                sampler=dict(first=data[0][0], last=end, gaps_over_20ms=sum(g > 20_000_000 for g in gaps),
                             states=dict(Counter(chr(r[-1]) for r in data))))


def paired(arms):
    require(list(arms) == ORDER and all(not r["findings"] for r in arms.values()), "invalid pilot")

    def flat(metrics):
        for key, value in metrics.items():
            if isinstance(value, dict):
                for stat, x in value.items():
                    yield key+"."+stat, x
            else:
                yield key, value

    values = {label: dict(flat(r["metrics"])) for label, r in arms.items()}
    result = {}
    for key in values["1A"]:
        a = [values[f"{i}A"][key] for i in range(1, 7)]
        b = [values[f"{i}B"][key] for i in range(1, 7)]
        delta = [y-x for x, y in zip(a, b)]
        pct = [100*d/x if x else None for d, x in zip(delta, a)]
        result[key] = dict(A=distribution(a), B=distribution(b), differences=delta, percent=pct,
                           delta=distribution(delta), relative=None if None in pct else distribution(pct))
    return result
