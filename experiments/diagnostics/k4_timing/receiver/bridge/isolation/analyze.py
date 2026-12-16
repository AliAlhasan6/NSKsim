"""Audit matched pairs. All durations in ms unless the column says ns."""
from collections import defaultdict
import csv
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from verify import read_writer

assert __debug__
root, out = map(Path, sys.argv[1:3])
out.mkdir()
logs = Path("experiments/logs/b3test")
gate = json.loads((logs / "b3test_room74_k4_timing_03_evidence/receiver-gate.json").read_text())
topics = gate["topics"]
names = [a.split("@")[0] for a in topics]
k = names.index("/model/robot_4/pose")
tf = names.index("/tf")
config = {}
topic_rows, joined, runs, pairs = [], [], [], []


def same(key, value):
    assert config.setdefault(key, value) == value, key


def table(name, rows):
    with (out / (name+".csv")).open("x") as f:
        w = csv.DictWriter(f, fieldnames=dict.fromkeys(k for row in rows for k in row))
        w.writeheader()
        w.writerows(rows)


def numbers(path):
    with path.open() as f:
        return [tuple(map(int, row.values())) for row in csv.DictReader(f)]


def stats(label, values):
    v = np.array(values)
    q = np.percentile(v, [50, 99, 100])
    return {**{label+"_"+s: round(float(x)/1e6, 8)
               for s, x in zip(("median", "p99", "max"), q)},
            label+"_gt100": int(sum(v > 100000000))}


def receiver(path, pid, other, keys, threads):
    with path.open() as f:
        header, *body, footer = csv.reader(f)
    assert header == "stage stamp_ns lo_ns hi_ns tid batch".split()
    assert footer == ["F", str(len(body)), "0", str(other), str(pid), "0"]
    assert len(body) == 2*len(keys)
    events = {}
    for kind in "RD":
        rows = [list(map(int, r[1:])) for r in body if r[0] == kind]
        assert [r[0] for r in rows] == keys
        assert all(a[1] <= b[1] for a, b in zip(rows, rows[1:]))
        if rows:
            tid, = {r[3] for r in rows}
            assert (threads[str(tid)] == "ZMQbg/IO/0") == (kind == "R")
            if kind == "R":
                batches = {}
                for _, lo, hi, _, seq in rows:
                    assert 0 < seq and seq in (len(batches), len(batches)+1)
                    assert batches.setdefault(seq, (lo, hi)) == (lo, hi)
        events[kind] = {s: data for s, *data in rows}
    return events


def audit(label, workload, pair, arm):
    path = root / label

    def load(name):
        return json.loads((path / (name+".json")).read_text())

    spec, status, graph = map(load, ["spec", "exit", "graph"])
    groups = ({"shared": topics} if arm == "A" else
              {"rest": [a for a in topics if a != topics[k]], "solo": [topics[k]]})
    assert spec["topics"] == topics and spec["groups"] == groups
    assert (workload, arm) == (spec["workload"], spec["arm"])
    assert sorted(graph) == sorted(names)
    same("qos", {key: value[:3] for key, value in graph.items()})
    same("loader", spec["extra"]["LD_LIBRARY_PATH"])
    same(workload, (path / "payload.sha256").read_text().strip())
    assert set(spec["extra"]) == {"K4_TRACE_DIR", "LD_LIBRARY_PATH"}
    for tag in [*groups, "publish", "observe"]:
        proc = load(tag)
        assert proc["parent"] == spec["parent"] and status[tag+"_exit"] == 0
        same("scheduler", [proc[x] for x in ["nice", "affinity", "policy"]])
        if tag in groups:
            assert proc["argv"] == [gate["objects"]["parameter_bridge"]["path"], *groups[tag]]
            same("bridge", proc["libs"])
            assert proc["pid"] == status[tag]["pid"] and status[tag]["signal"] == "SIGINT"
            log = (path / (tag+".log")).read_text()
            assert log.count("Creating GZ->ROS Bridge:") == len(groups[tag])
            assert log.count("Creating ROS->GZ Bridge:") == sum(a.count("@")==2 for a in groups[tag])
            for a in groups[tag]:
                assert "Creating GZ->ROS Bridge: ["+a.split("@")[0]+" " in log
        else:
            same(tag, [proc["libs"], proc["executable"]])

    sent = numbers(path / "sent.csv")
    obs = numbers(path / "observed.csv")
    schedule = numbers(root.parent / "load" / (workload+".csv"))
    assert len(sent) == len(schedule) == 8600
    assert [(due-sent[0][2], i, s) for i,s,due,*_ in sent] == [
        (offset, min(j, tf), s+max(0, j-tf)) for offset,j,s in schedule]
    assert all(due <= e <= ret for _,_,due,e,ret,_ in sent)
    assert all(a[4] <= b[3] for a,b in zip(sent,sent[1:]))
    delivered = {(i,s): (cb,src,recv) for i,s,cb,src,recv in obs}
    assert len(delivered) == len(obs) == len(sent)
    assert set(delivered) == {(i,s) for i,s,*_ in sent}
    for i in range(len(names)):
        assert [s for j,s,*_ in sent if j==i] == [s for j,s,*_ in obs if j==i]
    keys = [s for i,s,*_ in sent if i==k]
    assert keys == sorted(set(keys)) and len(keys) == 160
    trace = path / "traces"
    files = set()
    for tag in groups:
        proc = load(tag)
        pid = proc["pid"]
        name = f"receiver-{pid}.csv"
        files.add(name)
        data = receiver(trace/name, pid, 0 if tag=="solo" else len(sent)-len(keys),
                        [] if tag=="rest" else keys, proc["threads"])
        if tag != "rest":
            taps = data
            for stage in "BP":
                name = f"pose-{stage}-{pid}.csv"
                files.add(name)
                writer = read_writer(trace/name, trace.name)
                assert not (writer.dropped or writer.cal_dropped or writer.cal.steps)
                assert [s for _,s,_ in writer.events] == keys
                taps[stage] = {s:t for _,s,t in writer.events}
    assert files == {p.name for p in trace.iterdir()}
    cpu = sum(status[tag]["user"]+status[tag]["system"] for tag in groups)
    active = sum(sum(status["after"][t])-sum(status["before"][t]) for t in groups)
    other_times = np.array([e for i,_,_,e,_,_ in sent if i != k])
    peaks = np.searchsorted(other_times, other_times+50000000)-np.arange(len(other_times))
    result = dict(case=label, workload=workload, pair=pair, arm=arm, start=spec["start"],
                  K4_offered=len(keys), K4_joined=len(keys), K4_delivered=len(keys),
                  other_offered=len(sent)-len(keys), other_delivered=len(obs)-len(keys),
                  overflow=0, overlaps=0, CPU_ms=round(cpu*1000, 3),
                  active_CPU_ms=active*1000/status["ticks"], active_ms=(status["done"]-status["go"])/1e6,
                  peak50=int(max(peaks)), **stats("late", [e-due for _,_,due,e,*_ in sent]))
    values = defaultdict(list)
    by_topic = defaultdict(list)
    prev = 0
    for i,s,due,e,ret,size in sent:
        cb, src, recv = delivered[i,s]
        assert cb >= e
        by_topic[i].append(cb-e)
        if i != k:
            # Source timestamp from the delivered DDS sample. Bound E on the
            # realtime axis via the B/P writer's calibration on the same host.
            earliest, latest = writer.cal.wall(e)
            assert src >= earliest and src <= recv
            values["other_E_to_source_lo"].append(max(0, src-latest))
            values["other_E_to_source_hi"].append(min(src-earliest, cb-e))
            values["other_E_to_observer"].append(cb-e)
            continue
        lo, hi, io, batch = taps["R"][s]
        d, d2, rx, zero = taps["D"][s]
        b, p = taps["B"][s], taps["P"][s]
        assert e <= lo <= hi and lo <= d == d2 <= b <= p <= cb
        assert prev <= d and io != rx and zero == 0
        prev = p
        result["overlaps"] += int(d < hi)
        times = dict(RD_lo=max(0,d-hi), RD_hi=d-lo, ER_lo=lo-e, ER_hi=min(d,hi)-e,
                     DB=b-d, EB=b-e, E_to_observer=cb-e)
        for key, value in times.items():
            values[key].append(value)
        joined.append(dict(case=label, stamp=s, E=e, R_lo=lo, R_hi=hi, D=d, B=b, P=p,
                           observer=cb, batch=batch, **{key+"_ns":v for key,v in times.items()}))
    for key, vals in values.items():
        result.update(stats(key, vals))
    for i, name in enumerate(names):
        v = by_topic[i]
        topic_rows.append(dict(case=label, topic=name, offered=len(v), delivered=len(v),
                               **(stats("E_to_observer", v) if v else {})))
    runs.append(result)
    return result


def compare(workload, pair, prefix, order):
    a, b = [audit(prefix+"-"+arm, workload, pair, arm) for arm in "AB"]
    assert (a["start"] < b["start"]) == (order == "AB")
    row = dict(workload=workload, pair=pair, order=order)
    for key in list(a)[5:]:
        row["A_"+key], row["B_"+key] = a[key], b[key]
        row["delta_"+key] = round(b[key]-a[key], 8)
    for q in ["median", "p99", "max"]:
        row["lower_delta_"+q] = round(b["RD_lo_"+q]-a["RD_hi_"+q], 8)
        row["upper_delta_"+q] = round(b["RD_hi_"+q]-a["RD_lo_"+q], 8)
    pairs.append(row)
    print(prefix, order, "RD upper p99", a["RD_hi_p99"], b["RD_hi_p99"],
          "max", a["RD_hi_max"], b["RD_hi_max"], "CPU delta", row["delta_CPU_ms"])


if "--pilot" in sys.argv:
    compare("burst", 0, "pilot", "AB")
else:
    for pair in range(1, 7):
        for j, workload in enumerate(["ordinary", "burst"]):
            compare(workload, pair, f"{workload}-{pair}", "AB" if (pair+j)%2 else "BA")
table("runs", runs)
table("pairs", pairs)
table("topics", topic_rows)
table("joined_ns", joined)
(out/"common.json").write_text(json.dumps(config, indent=2)+"\n")
print("PASS", len(runs), "arms,", len(joined), "complete K4 joins,",
      sum(r["other_delivered"] for r in runs), "others,", sum(r["overlaps"] for r in runs), "overlaps")
