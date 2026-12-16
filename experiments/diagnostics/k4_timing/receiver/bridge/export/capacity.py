"""Whole-run occupancy model. Reads only retained CSV and JSON files."""
import csv
import json
from pathlib import Path
import math
import sys

if not __debug__:
    raise RuntimeError("assertions required")

logs = Path("experiments/logs/b3test")
run = "b3test_room74_k4_timing_03"
base = logs/(run+"_evidence")
stage = json.loads((base/"acquisition.json").read_text())["stages"]
duration = (stage["teardown"]["started_epoch"] - stage["simulator"]["started_epoch"]
            + stage["teardown"]["wall_s"])
# Include a sample at t=0 and round up the whole outer stage span.
estimate = 1+math.ceil(duration*100)
reference = {}
for path in sorted((logs/"traces"/run).glob("*.csv")):
    with path.open() as f:
        rd = csv.reader(f)
        _,_,stream,tag,pid = next(rd)
        counts = {"C":0, "E":0}
        for k,a,b,c in rd:
            if k=="F":
                attempts,drops,cal_loss = map(int,(a,b,c))
                assert counts["E"]+drops==attempts and next(rd,None) is None
                reference[stream+"-"+tag] = dict(events=counts["E"],attempts=attempts,loss=drops,
                                                  pairs=counts["C"],cal_loss=cal_loss)
                break
            counts[k]+=1
        else:
            raise ValueError(f"missing footer {path}")
assert len(reference)==6
receiver, = (base/"receiver").glob("receiver-*.csv")
with receiver.open() as f:
    rows = list(csv.DictReader(f))
foot = rows.pop()
assert foot["stage"]=="F" and int(foot["stamp_ns"])==len(rows) and int(foot["lo_ns"])==0
d = sum(r["stage"]=="D" for r in rows)
assert d*2==len(rows)
other = int(foot["hi_ns"])
assert d==reference["pose-E"]["attempts"]==27829 and other==1467967
report = dict(whole_outer_s=round(duration,6),whole_receiver_s=(int(rows[-1]["lo_ns"])-int(rows[0]["lo_ns"]))/1e9,
              writers=reference,other=other,k4=d,callbacks_proxy=other+d,samples_proxy=estimate)
if len(sys.argv)>1:
    case = json.loads(Path(sys.argv[1]).read_text())
    assert case["complete"] and case["case"]=="full"
    w = case["writers"]
    def buffer(capacity, stride, prior, peak):
        assert peak<=capacity and prior<=capacity
        return dict(capacity=capacity,bytes_per_slot=stride,buffer_bytes=capacity*stride,
                    prior=prior,used=peak,used_pct=round(peak*100/capacity,4),remaining=capacity-peak)
    buffers = dict(callbacks=buffer(2000000,48,other+d,case["callbacks"]),
                   samples=buffer(1000000,48,estimate,case["samples"]),
                   receiver=buffer(2*65536+8,40,len(rows),case["receiver_events"]),
                   flush_keys=buffer(256,8,max(int(v) for v in
                       json.loads((base/"receiver-audit.json").read_text())["batch_sizes"]),case["max_flush"]))
    for k in "BP":
        prior = reference["pose-"+k]
        buffers[k] = buffer(65536,16,prior["attempts"],w[k]["events"])
        buffers[k+"_cal"] = buffer(4096,24,prior["pairs"],w[k]["calibrations"])
    # E runs in the simulator, and clock B/P in a separate bridge.
    # These buffers are sized from 03 only. No such processes run here.
    elsewhere = {}
    for name in ("pose-E", "clock-E", "clock-B", "clock-P"):
        r = reference[name]
        capacity = 262144 if name.startswith("clock") else 65536
        assert r["attempts"] <= capacity and r["pairs"] <= 4096
        elsewhere[name] = dict(capacity=capacity,events_bytes=16*capacity,
                               cal_capacity=4096,cal_bytes=24*4096)
    report.update(other_processes_03_only=elsewhere,buffers=buffers,buffer_bytes=sum(v["buffer_bytes"] for v in buffers.values()),
                  output_bytes=case["files"],trace_bytes=case["trace_bytes"])
print(json.dumps(report,indent=2))
