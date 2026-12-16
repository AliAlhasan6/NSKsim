"""Audit one offline case independently of launcher success. No writes in the case."""
from collections import Counter
import csv
import json
from pathlib import Path
import re
import struct
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from verify import read_writer
from invocation import launch_flags

logs = Path("experiments/logs/b3test").resolve()
old = logs/"b3test_room74_k4_timing_03_evidence"
gate = json.loads((old/"receiver-gate.json").read_text())
passive = logs/"room74_k4_service_d36f0be/sparse/passive"
manifest = json.loads((passive/"diagnostic.json").read_text())
topics = gate["topics"]
names = [a.split("@")[0] for a in topics]
limits = {"prefix":(12,10500), "early":(0,10500), "short":(120,10500), "full":(27829,10500), "interrupt":(27829,1500)}
MS = 1000000


def require(ok, message):
    if not ok:
        raise ValueError(message)


def expected(blocks):
    for tick in range(blocks*5):
        stamp = (tick+1)*10000000
        for i in range(5):
            yield i*5+4, stamp
            if tick%2 == 0:
                yield i*5+1, stamp
                if i < 4:
                    yield 25, stamp+i
            if tick%20 == 0:
                yield i*5+2, stamp
        if tick%5 == 4:
            for i in range(5):
                yield i*5+3, stamp


def total(blocks):
    ticks = blocks*5
    return ticks*5 + ((ticks+1)//2)*9 + ((ticks+19)//20)*5 + blocks*5


def read_records(path):
    with path.open("rb") as f:
        while chunk := f.read(48*4096):
            yield from struct.iter_unpack("<5qii",chunk)


def identity(case, spec, rt, stop, blocks):
    pid = rt["pid"]
    exe = gate["objects"]["parameter_bridge"]["path"]
    require(rt["argv"]==[exe,*topics] and spec["topics"]==topics, "bridge arguments")
    if spec["mode"] == "prefix":
        flags = launch_flags(spec["child"], spec["prefix"], spec["install"])
        require(spec["leader"][-4:]==flags, "launch prefix mismatch")
    require(rt["parent"]==stop["leader"] and pid==stop["bridge"], "parent or PID")
    require(all(rt["pipes"][k][1] for k in ("1","2")), "unverified launch pipes")
    env = rt["env"]
    for k,v in {**spec["env"],**spec["child"]}.items():
        require(env[k]==v, "environment mismatch "+k)
    loader = str(passive)+":"+json.loads((old/"loader-env.json").read_text())["LD_LIBRARY_PATH"]
    require(env["LD_LIBRARY_PATH"]==loader and env["LD_DEBUG"]=="bindings", "loader environment")
    require(env["ROS_AUTOMATIC_DISCOVERY_RANGE"]=="OFF" and env["GZ_IP"]=="127.0.0.1",
            "discovery settings")
    require(not set(env).intersection(("K4_TEST_INJECT","SERVICE_CONTROL","LD_PRELOAD","LD_AUDIT")),
            "active controls or loader override")
    require(Path(env["SERVICE_DIR"]).parent==Path(env["K4_TRACE_DIR"]).parent and
            Path(env["SERVICE_DIR"]).name=="service" and
            Path(env["K4_TRACE_DIR"]).name==env["GZ_PARTITION"], "destination mismatch")
    for k,obj in {**gate["objects"],"bridge":manifest["bridge"],"probe":manifest["probe"]}.items():
        require(all(obj[key]==rt["libs"][k][key] for key in ("path","build_id","sha256")), "library "+k)
    raw = (case/f"bindings.{pid}").read_text(errors="replace")
    refs = re.findall(r"binding file (\S+/libgz-transport13\.so\.13) \[0\] to (\S+) \[0\]: normal symbol .(zmq_\w+)'",raw)
    required = {"zmq_ctx_new","zmq_poll","zmq_socket"}
    if blocks:
        required.add("zmq_msg_recv")
    require(required <= {k for _,_,k in refs}, "missing bindings")
    require(all(provider==exe and str(Path(lib).resolve())==rt["libs"]["libgz-transport13"]["path"]
                for lib,provider,_ in refs), "binding provider")
    log = (case/"launch.log").read_text()
    require(log.count("process started with pid")==1 and f"process started with pid [{pid}]" in log,
            "ambiguous launch")
    require(log.count("Creating GZ->ROS Bridge:")==26 and log.count("Creating ROS->GZ Bridge:")==10,
            "direction count")
    for arg in topics:
        name = arg.split("@")[0]
        require(log.count("Creating GZ->ROS Bridge: ["+name+" ")==1, "route "+name)
        require(log.count("Creating ROS->GZ Bridge: ["+name+" ")==int(arg.count("@")==2),
                "reverse route "+name)
    return sorted(k for _,_,k in refs)


def receiver(path,pid,keys):
    with path.open() as f:
        header,*body,footer = csv.reader(f)
    require(header=="stage stamp_ns lo_ns hi_ns tid batch".split(),"receiver header")
    require(footer==["F",str(2*len(keys)),"0",str(total(len(keys))-len(keys)),str(pid),"0"],
            "receiver footer, overflow or other count")
    require(len(body)==2*len(keys), "receiver size")
    taps = {}
    for kind in "RD":
        rows = [tuple(map(int,r[1:])) for r in body if r[0]==kind]
        require([x[0] for x in rows]==keys,"receiver keys "+kind)
        require(all(x[1]<=y[1] for x,y in zip(rows,rows[1:])),"receiver order "+kind)
        require(len({x[3] for x in rows})==int(bool(keys)), "thread change "+kind)
        taps[kind] = rows
    batches = {}
    for _,lo,hi,_,batch in taps["R"]:
        require(batch>0 and batch in (len(batches),len(batches)+1) and
                batches.setdefault(batch,(lo,hi))==(lo,hi),"flush sequence")
    peak = max(Counter(r[4] for r in taps["R"]).values(),default=0)
    require(peak<=256,"flush batch capacity")
    return taps,peak


def service_data(directory,blocks,pid,rt,report):
    fields = (directory/"footer").read_text().splitlines()
    require(len(fields)==30 and fields[0]==f"pid {pid}" and
            fields[4:]==["topic "+n for n in names], "service footer identity or topic")
    require(fields[1]==f"callbacks {total(blocks)} {total(blocks)} 0","unfinished or lost callbacks")
    _,count,dropped = fields[2].split()
    n = int(count)
    require(fields[2]==f"samples {n} 0" and 0<=n<=1000000 and bool(n)==bool(blocks),
            "samples footer or overflow")
    kind,worker,worker_cpu = fields[3].split()
    require(kind=="sampler" and worker in rt["threads"],"sampler identity")
    require(total(blocks)<=2000000 and (directory/"callbacks.bin").stat().st_size==48*total(blocks),
            "callback file length")
    require((directory/"samples.bin").stat().st_size==48*n,"sample file length")
    k4 = []
    order = iter(expected(blocks))
    counts = Counter()
    readers = set()
    leave = cpu_out = 0
    first = None
    for stamp,a,b,c,d,tid,topic in read_records(directory/"callbacks.bin"):
        require((topic,stamp)==next(order,None),"callback sequence mismatch")
        require(leave<=a<=b and cpu_out<=c<=d,"callback wall or CPU order")
        if first is None:
            first = a
        readers.add(tid)
        counts[names[topic]]+=1
        if topic==23:
            k4.append((stamp,a,b))
        leave,cpu_out = b,d
    require(next(order,None) is None and len(k4)==blocks, "undrained callbacks")
    report.update(callbacks=sum(counts.values()),topic_counts=dict(counts),samples=n,worker=int(worker),
                  worker_cpu_ms=int(worker_cpu)/MS,callback_overflow=0,sample_overflow=0)
    if blocks:
        rx, = readers
        require(str(rx) in rt["threads"] and str(rx)!=worker, "reader identity")
        require(k4[-1][2]==leave,"K4 did not close the final block")
        v = np.memmap(directory/"samples.bin",dtype=np.dtype("5<i8, <i4, <i4"),mode="r")
        samples = v["f0"]
        require(np.all(v["f1"]==rx), "sampler followed a different TID")
        require(np.all(samples[:,0]<=samples[:,1]) and np.all(samples[:-1,1]<=samples[1:,0]),
                "sample order")
        require(np.all(np.diff(samples[:,2:],axis=0)>=0),"counter reversal")
        gaps = np.diff(samples[:,0])
        require(len(gaps)>1 and 10000000<=np.median(gaps)<15000000, "sampler cadence")
        require(samples[-1,0]>leave and samples[0,0]<k4[0][1], "sampler did not cover K4 stream")
        report.update(reader=rx,first_callback=first,last_callback=leave,
                      gaps_above_20ms=int(np.count_nonzero(gaps>20000000)),
                      sample_gap_ms=[float(x)/MS for x in np.percentile(gaps,[0,50,99,100])],
                      first_sample_lo=int(samples[0,0]),last_sample_hi=int(samples[-1,1]))
    return k4


def audit(case):
    def load(name):
        return json.loads((case/(name+".json")).read_text())

    spec,rt,stop,child = map(load,["spec","runtime","shutdown","exit"])
    blocks,tick_us = limits[spec["mode"]]
    require((spec["blocks"],spec["tick_us"])==(blocks,tick_us), "source parameters")
    pid = rt["pid"]
    trace = case/Path(spec["child"]["K4_TRACE_DIR"]).name
    directory = case/"service"
    files = {f.name:f.stat().st_size for root in (trace,directory) for f in root.iterdir()}
    issues = []
    report = dict(case=spec["mode"],bridge=pid,leader=stop["leader"],launch_exit=stop["launch_exit"],
                  child_exit=child["code"],sigint=stop["sigint"],observed_end=stop["end"],
                  launch_stop_ms=(stop["end"]-stop["sigint"])/MS,files=files,trace_bytes=sum(files.values()),
                  peak_before_stop_kib=stop["peak_kib_before_shutdown"],issues=issues)
    report["bindings"] = identity(case,spec,rt,stop,blocks)
    if stop["launch_exit"]!=0 or stop["child_tasks"]:
        issues.append("leader exit or remaining bridge task")
    require(child["leader"]==stop["leader"] and child["pid"]==pid, "exit identity")
    log = (case/"launch.log").read_text()
    if child["code"]!=0:
        issues.append(f'bridge exit {child["code"]}')
    if log.count(f"process has finished cleanly [pid {pid}]")!=1:
        issues.append("missing clean child wait record")
    if "sending signal 'SIGINT'" not in log or "sending signal 'SIGTERM'" in log or "sending signal 'SIGKILL'" in log:
        issues.append("unexpected shutdown sequence")
    if stop.get("publisher",{}).get("code",0)!=0:
        issues.append("publisher exit")
    if "stop_sent" in stop:
        report["interruption"] = stop.get("frozen",{})
    needed = {f"pose-{k}-{pid}.csv" for k in "BP"} | {f"receiver-{pid}.csv"}
    for root,want in [(trace,needed),(directory,{"callbacks.bin","samples.bin","footer"})]:
        actual = {f.name for f in root.iterdir()}
        if want!=actual:
            issues.append(f"missing {sorted(want-actual)}, unexpected {sorted(actual-want)}")
    if files.get("callbacks.bin",-1)!=48*total(blocks):
        issues.append("callback byte count")
        report["expected_callback_bytes"] = 48*total(blocks)
    keys = [50000000*(i+1) for i in range(blocks)]
    emissions = []
    if blocks:
        with (case/"emissions.csv").open() as f:
            emissions = [tuple(map(int,r.values())) for r in csv.DictReader(f)]
        require([r[0] for r in emissions]==keys and all(r[1]<=r[2] and r[3]==total(i+1)
                for i,r in enumerate(emissions)), "source keys or counts")
        require(all(a[2]<=b[1] for a,b in zip(emissions,emissions[1:])), "source time reversal")
        require(stop["publisher"]["end"]<=stop["sigint"], "source not stopped first")
        report.update(offered=emissions[-1][-1],source_span_s=(emissions[-1][1]-emissions[0][1])/1e9)
    writers = {}
    report["writers"] = {}
    for k in "PB":
        path = trace/f"pose-{k}-{pid}.csv"
        if path.exists():
            w = read_writer(path,trace.name)
            writers[k] = w
            report["writers"][k] = dict(events=len(w.events),loss=w.dropped,calibrations=len(w.cal.pairs),
                                         cal_loss=w.cal_dropped,export_start=w.cal.pairs[-1][0])
            if (w.dropped or w.cal_dropped or w.cal.steps or len(w.cal.pairs)<2 or
                    [s for _,s,t in w.events]!=keys):
                issues.append(k+" footer, calibration or keys")
    if issues:
        return report
    taps,peak = receiver(trace/f"receiver-{pid}.csv",pid,keys)
    k4 = service_data(directory,blocks,pid,rt,report)
    report.update(receiver_events=2*blocks,receiver_overflow=0,other=total(blocks)-blocks,
                  max_flush=peak,joined=0)
    previous = 0
    for i,stamp in enumerate(keys):
        _,lo,hi,io,batch = taps["R"][i]
        _,d,d2,rx,zero = taps["D"][i]
        b,p = [writers[k].events[i][2] for k in "BP"]
        key,a,z = k4[i]
        require(key==stamp and emissions[i][1]<=lo<=hi and previous<=d==d2 and
                lo<=d<=a<=b<=p<=z and zero==0,"K4 join or timing")
        require(io!=rx==report["reader"] and rt["threads"][str(io)]=="ZMQbg/IO/0",
                "I/O or callback TID")
        report.update(io=io,joined=i+1,last_join=dict(stamp=stamp,E=emissions[i][1],
                      R_lo=lo,R_hi=hi,D=d,callback_in=a,B=b,P=p,callback_out=z,batch=batch))
        previous = z
    events = stop["events"]

    # Observations can share timestamps. Check the kernel's order separately.
    required = [(f"pose-{k}-{pid}.csv",128) for k in "PB"]
    required += [(f,m) for f in ("callbacks.bin","samples.bin") for m in (256,8)]
    required += [("footer",128),(f"receiver-{pid}.csv",128)]
    require([(e["name"],e["mask"]) for e in events if (e["name"],e["mask"]) in required]
            ==required, "finalization order")

    def event(name,mask):
        e, = [e for e in events if e["name"]==name and e["mask"]==mask]
        return e

    opened = event("callbacks.bin",256)
    finalized = event("footer",128)
    receiver_end = event(f"receiver-{pid}.csv",128)
    require(report["worker"] not in opened["tasks"], "sampler still present during service export")
    start = writers["P"].cal.pairs[-1][0]
    require(stop["sigint"]<=start<=writers["B"].cal.pairs[-1][0]<=opened["seen"]<=
            finalized["seen"]<=receiver_end["seen"]<=stop["end"], "export order")
    require(report["launch_stop_ms"]<5000,"SIGTERM boundary exceeded")
    report.update(export_start=start,service_open_seen=opened["seen"],footer_seen=finalized["seen"],
                  receiver_final_seen=receiver_end["seen"],
                  service_upper_ms=(finalized["seen"]-writers["B"].cal.pairs[-1][0])/MS,
                  service_observed_ms=(finalized["seen"]-opened["seen"])/MS,
                  export_upper_ms=(receiver_end["seen"]-start)/MS)
    if blocks:
        require(previous<=stop["publisher"]["end"] and previous<start,"callback during export")
        require(report["reader"]!=report["worker"]!=report["io"],"worker TID collision")
        require(report["last_sample_hi"]<=opened["seen"], "sample after service export")
        report.update(last_callback_before_export_ms=(start-previous)/MS,
                      last_sample_minus_export_ms=(report["last_sample_hi"]-start)/MS,
                      reader_present_at_service_open=report["reader"] in opened["tasks"],
                      reader_present_at_receiver_close=report["reader"] in receiver_end["tasks"])
    return report


if __name__=="__main__":
    try:
        report = audit(Path(sys.argv[1]))
    except (ValueError, KeyError, OSError, IndexError, TypeError, struct.error) as error:
        report = dict(issues=[f"{type(error).__name__} {error}"])
    report["complete"] = not report["issues"]
    print(json.dumps(report,indent=2))
    sys.exit(0 if report["complete"] else 1)
