"""Audit one service evidence directory. Units are ns unless marked ms."""
from collections import Counter
import csv
import json
from pathlib import Path
import struct
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from verify import read_writer

if not __debug__:
    raise RuntimeError("assertions required")
base, out = map(Path, sys.argv[1:3])
out.mkdir()
logs = Path("experiments/logs/b3test")
gate = json.loads((logs/"b3test_room74_k4_timing_03_evidence/receiver-gate.json").read_text())
names = [a.split("@")[0] for a in gate["topics"]]
k4 = names.index("/model/robot_4/pose")
target = 3000000000
keys = sorted([10**9+i*50000000 for i in range(100)]+[4000000000+i for i in range(1,8)])
cases, joined, controls, routes, costs = [], [], [], [], []
settings = {}
partitions = set()


def same(key, value):
    assert settings.setdefault(key, value) == value, key


def table(name, rows):
    with (out/(name+".csv")).open("x") as f:
        writer = csv.DictWriter(f, fieldnames=dict.fromkeys(k for row in rows for k in row))
        writer.writeheader()
        writer.writerows(rows)


def stats(key, values):
    return {key+"_"+q+"_ms": round(float(x)/1e6, 8)
            for q,x in zip(("median","p99","max"), np.percentile(values,[50,99,100]))}


def expected():
    # Publisher.cc statement order including the decoy and seven extra bursts.
    seq = []
    for tick in range(500):
        stamp = 10**9+tick*10000000
        for robot in range(5):
            i = 5*robot
            if tick%5 == 0:
                seq.append((i+3,stamp))
                if tick == 300 and robot == 4:
                    seq.extend((i+3,stamp+j) for j in range(1,8))
                if tick == 50 and robot == 0:
                    seq.append((i+3,stamp+101))
            seq.append((i+4,stamp))
            if tick%2 == 0:
                seq.append((i+1,stamp))
                if robot < 4:
                    seq.append((25,stamp))
            if tick%20 == 0:
                seq.append((i+2,stamp))
    return seq


def reader(folder, pid, threads, outside):
    path = folder/"traces"/f"receiver-{pid}.csv"
    with path.open() as f:
        header, *body, footer = csv.reader(f)
    assert header == "stage stamp_ns lo_ns hi_ns tid batch".split()
    assert footer == ["F", str(214+2*outside), "0", "5276", str(pid), "0"]
    assert len(body) == int(footer[1])
    assert [r[0] for r in body if r[0] not in "RD"] == (["A","S"] if outside else [])
    result = {}
    for kind in "RD":
        rows = [tuple(map(int,r[1:])) for r in body if r[0]==kind]
        assert [x[0] for x in rows] == keys
        assert all(x[1]<=y[1] for x,y in zip(rows,rows[1:]))
        tid, = {x[3] for x in rows}
        assert (threads[str(tid)] == "ZMQbg/IO/0") == (kind=="R")
        if kind == "R":
            batches = {}
            for _,lo,hi,_,batch in rows:
                assert batch>0 and batch in (len(batches),len(batches)+1)
                assert batches.setdefault(batch,(lo,hi)) == (lo,hi)
        result[kind] = {s:data for s,*data in rows}
    return result, {r[0]:list(map(int,r[1:])) for r in body if r[0] in "AS"}


def extra(folder, rec, rx, threads):
    footer = [line.split() for line in (folder/"footer").read_text().splitlines()]
    fields = {k:v for k,*v in footer if k!="topic"}
    assert [v for k,v in (r[:2] for r in footer) if k=="topic"] == names
    assert fields["pid"] == [str(rec["pid"])]
    assert fields["callbacks"] == ["5383","5383","0"]
    spans = list(struct.iter_unpack("<5qii",(folder/"callbacks.bin").read_bytes()))
    samples = list(struct.iter_unpack("<5qii",(folder/"samples.bin").read_bytes()))
    assert fields["samples"] == [str(len(samples)),"0"]
    assert fields["sampler"][0] in threads and int(fields["sampler"][0]) != rx
    assert [(t,s) for s,_,_,_,_,_,t in spans] == expected()
    assert {x[5] for x in spans} == {x[5] for x in samples} == {rx}
    assert all(x[1]<=x[2] and x[3]<=x[4] for x in spans)
    assert all(x[2]<=y[1] and x[4]<=y[3] for x,y in zip(spans,spans[1:]))
    assert all(x[0]<=x[1]<=y[0] and all(x[i]<=y[i] for i in (2,3,4))
               for x,y in zip(samples,samples[1:]))
    assert samples[0][1] < spans[100][1] and samples[-1][0] > spans[-1][2]
    counts = Counter(x[6] for x in spans)
    for i,name in enumerate(names):
        rows = [x for x in spans if x[6]==i]
        routes.append(dict(case=rec["case"], topic=name, callbacks=counts[i], tid=rx if rows else "",
                           wall_ns=sum(x[2]-x[1] for x in rows), cpu_ns=sum(x[4]-x[3] for x in rows)))
    rec.update(callbacks=len(spans), samples=len(samples), callback_loss=0, sample_overflow=0,
               sampler_cpu_ms=int(fields["sampler"][1])/1e6, first_sample_lag_ms=(samples[0][0]-spans[0][1])/1e6,
               bytes_added=sum((folder/f).stat().st_size for f in ("callbacks.bin","samples.bin","footer")),
               max_read_ms=max(x[1]-x[0] for x in samples)/1e6,
               **stats("gap",[b[0]-a[0] for a,b in zip(samples,samples[1:])]))
    return spans, samples, fields.get("control")


def inside(samples, left, right):
    rows = [x for x in samples if left<=x[0]<=x[1]<=right]
    if len(rows)<2:
        return dict(n=len(rows))
    states = Counter(chr(x[-1]) for x in rows)
    return dict(n=len(rows), first=rows[0][0], last=rows[-1][1],
                front_ms=(rows[0][0]-left)/1e6, back_ms=(right-rows[-1][1])/1e6,
                span_ms=(rows[-1][0]-rows[0][0])/1e6, cpu_ms=(rows[-1][2]-rows[0][2])/1e6,
                wait_ms=(rows[-1][3]-rows[0][3])/1e6, slices=rows[-1][4]-rows[0][4],
                states=str(dict(states)), max_gap_ms=max(b[0]-a[0] for a,b in zip(rows,rows[1:]))/1e6)

def audit(folder, mode):
    def load(name):
        return json.loads((folder/(name+".json")).read_text())

    label = folder.parent.name+"/"+folder.name
    spec, bridge, pub, status = map(load, ["spec","bridge","publisher","exit"])
    pid = bridge["pid"]
    assert spec["mode"] == mode and spec["free"]>10500000000
    assert status["code"] == status["publisher"] == 0 and status["signal"]=="SIGINT"
    assert status["pid"] == pid and spec["parent"] == pub["parent"] == bridge["parent"]
    assert bridge["argv"] == [gate["objects"]["parameter_bridge"]["path"],*gate["topics"]]
    assert pub["argv"][1:] == [str((folder/"emissions.csv").resolve())]
    assert spec["settings"]["GZ_PARTITION"] not in partitions
    partitions.add(spec["settings"]["GZ_PARTITION"])
    same("source", pub["libs"])
    same("core", {k:v for k,v in bridge["libs"].items() if k!="bridge"})
    same("process", [[x[k] for k in ("nice","affinity","policy")] for x in (bridge,pub)])
    ctrl = mode in ("work","sleep","runnable")
    outside = mode=="outside"
    assert ("K4_TEST_INJECT" in spec["extra"]) == outside
    assert spec["extra"].get("SERVICE_CONTROL") == (mode if ctrl else None)
    if mode=="off":
        expected_lib = logs/"room74_k4_timing_b2d77ba/build"
    else:
        expected_lib = base/("build" if folder.parent.name=="controls" else "sparse")/("control" if ctrl else "passive")
    assert bridge["libs"]["bridge"] == json.loads((expected_lib/"diagnostic.json").read_text())["bridge"]
    log = (folder/"bridge.log").read_text()
    assert log.count("Creating GZ->ROS Bridge:")==26 and log.count("Creating ROS->GZ Bridge:")==10
    assert not list(folder.rglob("*.partial"))
    trace = folder/"traces"
    assert len(list(trace.iterdir())) == 3
    with (folder/"emissions.csv").open() as f:
        sent = [(int(r["stamp_ns"]),int(r["E"])) for r in csv.DictReader(f)]
    assert [s for s,e in sent]==keys
    times, holds = reader(folder,pid,bridge["threads"],outside)
    for k in "BP":
        w = read_writer(trace/f"pose-{k}-{pid}.csv",trace.name)
        assert not (w.dropped or w.cal_dropped or w.cal.steps)
        assert [s for _,s,_ in w.events]==keys
        times[k] = {s:t for _,s,t in w.events}
    rx = times["D"][target][2]
    io = times["R"][target][2]
    rec = dict(case=label, mode=mode, start=spec["start"], pid=pid, io=io, reader=rx,
               cpu_ms=round((status["user"]+status["system"])*1000,3),
               peak_kib=status["peak_kib"], joined=len(keys), other_reads=5276,
               receiver_overflow=0, bp_losses=0, bytes_added=0)
    if mode!="off":
        spans, samples, injection = extra(folder, rec, rx, bridge["threads"])
        callbacks = {x[0]:x for x in spans if x[6]==k4}
        assert bool(injection)==ctrl
    else:
        assert not any((folder/f).exists() for f in ("footer","samples.bin","callbacks.bin"))
    rows = []
    prev = 0
    for s,e in sent:
        lo,hi,_,batch = times["R"][s]
        d,d2,_,zero = times["D"][s]
        b,p = times["B"][s],times["P"][s]
        assert prev<=d and e<=lo<=hi and lo<=d==d2<=b<=p and zero==0
        prev = p
        r = dict(case=label,stamp=s,E=e,R_lo=lo,R_hi=hi,D=d,B=b,P=p,io=io,reader=rx,batch=batch,
                 RD_lo=max(0,d-hi),RD_hi=d-lo,ER_hi=min(d,hi)-e,DB=b-d,EB=b-e)
        if mode!="off":
            _,enter,leave,c0,c1,tid,_ = callbacks[s]
            assert d<=enter<=b<=p<=leave and tid==rx
            prev = leave
            r.update(enter=enter,leave=leave,callback_cpu=c1-c0)
        rows.append(r)
        joined.append(r)
    for name in ("RD_lo","RD_hi","ER_hi","DB","EB"):
        rec.update(stats(name,[r[name] for r in rows]))
    rec["above100"] = sum(r["RD_hi"]>100000000 for r in rows)
    cases.append(rec)
    if ctrl or outside:
        r, = [r for r in rows if r["stamp"]==target]
        left,right = r["R_hi"],r["D"]
        if outside:
            s,start,end,t,_ = holds["S"]
            assert s==target and t==rx
            a = holds["A"]
            assert a[0]==2000000000 and a[3]==io and a[2]<=times["R"][a[0]][0]
            direct, cpu, rivals = "", "", 0
        else:
            assert injection[0]==mode
            start,end,direct,cpu,rivals = map(int,injection[1:])
            direct /= 1e6
        span, = [x for x in spans if x[0]==target and x[6]==3]
        _,a,z,c0,c1,t,_ = span
        if outside:
            assert end<=a
        else:
            assert a<=start<=end<=z
        assert t==rx and r["E"]<=left<end<=right and right>start
        overlaps = [(x,min(x[2],right)-max(x[1],left)) for x in spans if x[1]<right and x[2]>left]
        assert all(x[5]==rx and x[6]!=k4 for x,_ in overlaps)
        evidence = inside(samples,left,right)
        intervention = inside(samples,start,end)
        overlap = max(0,min(z,right)-max(a,left))
        controls.append(dict(**r,trigger=names[3],trigger_in=a,trigger_out=z,
            trigger_wall_ms=(z-a)/1e6,trigger_cpu_ms=(c1-c0)/1e6,trigger_overlap_ms=overlap/1e6,
            all_prior_overlap_ms=sum(v for _,v in overlaps)/1e6,prior_count=len(overlaps),
            hold_start=start,hold_end=end,hold_ms=(end-start)/1e6,hold_cpu_ms=direct,
            pinned_cpu=cpu,rivals=rivals,**evidence,**{"hold_"+k:v for k,v in intervention.items()
                                                  if k!="cpu_ms"},
            hold_sample_cpu_ms=intervention.get("cpu_ms")))
        table(label.replace("/","-")+"-context", [
            dict(topic=names[i],stamp=s,tid=t,enter=u,leave=v,cpu=c1-c0,
                 overlap=max(0,min(v,right)-max(u,left)))
            for s,u,v,c0,c1,t,i in spans if left-1000000<=v and u<=r["leave"]])
        table(label.replace("/","-")+"-samples", [
            dict(lo=x[0],hi=x[1],cpu=x[2],waiting=x[3],slices=x[4],tid=x[5],state=chr(x[6]))
            for x in samples if left-15000000<=x[0]<=right+15000000])
        print(label,"R-D ms",r["RD_hi"]/1e6,"trigger CPU ms",round((c1-c0)/1e6,4),evidence)
    return rec


for series in ("controls","tests"):
    for mode in ("work","runnable","sleep","outside"):
        audit(base/series/mode,mode)
for pair in range(1,7):
    off,on = [audit(base/"pairs"/f"{pair}-{m}",m) for m in ("off","on")]
    assert (off["start"]<on["start"]) == bool(pair%2)
    row = dict(pair=pair,order="off/on" if pair%2 else "on/off")
    for field in ("cpu_ms","RD_hi_p99_ms","RD_hi_max_ms","EB_p99_ms","EB_max_ms","DB_p99_ms"):
        row["off_"+field] = off[field]
        row["on_"+field] = on[field]
        row["delta_"+field] = round(on[field]-off[field],8)
    costs.append(row)

for filename,data in [("cases",cases),("joined",joined),("controls",controls),("topics",routes),("pairs",costs)]:
    table(filename,data)
for mode in ("off","on"):
    selected = [r for r in cases if r["mode"]==mode]
    subset = [r for r in joined if r["case"] in {c["case"] for c in selected}]
    print(mode, "CPU",sum(c["cpu_ms"] for c in selected), "median", np.median([c["cpu_ms"] for c in selected]))
    for field in ("RD_hi","EB","DB"):
        print(mode,stats(field,[r[field] for r in subset]))
    if mode=="on":
        for field in ("sampler_cpu_ms","gap_median_ms","gap_p99_ms","gap_max_ms","bytes_added","first_sample_lag_ms"):
            v = [c[field] for c in selected]
            print(field,min(v),np.median(v),max(v))
for key in costs[0]:
    if key.startswith("delta_"):
        print(key,"median",np.median([r[key] for r in costs]),"pairs",[r[key] for r in costs])
print("PASS",len(cases),"runs",len(joined),"K4",sum(c.get("callbacks",0) for c in cases),"callbacks")
