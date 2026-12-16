"""Cross-check a fixed K4 window, shutdown tail, writer lifetimes and export."""
import csv
import hashlib
import json
import struct
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"export"))
import audit as prior
from audit import require, read_records, read_writer

WINDOW = [i*50000000 for i in range(1,65)]
HELD, FINAL = 8888888888, 9999999999


def journal(path, emitted, bounds, counts, times, threads, mode, sig, trigger, export):
    flight = mode=="flight"
    cut,pending,drained,joined = bounds
    rows = []
    for line in path.read_text().splitlines():
        t,tid,action,stage,key = line.split()
        rows.append((int(t),int(tid),action,stage,int(key)))
    require(rows==sorted(rows,key=lambda r:r[0]),"journal time")
    special = [(a,k,t) for t,_,a,s,k in rows if a not in "+-x"]
    require([(a,k) for a,k,_ in special]==(
        [("H",HELD),("K",pending),("U",HELD),("Z",0)] if flight else
        [("K",pending),("F",0),("Z",0)] if mode=="during" else [("K",pending),("Z",0)]), "barrier sequence")
    if mode=="during":
        snap = json.loads((path.parent/"snapshot.json").read_text())
        require(joined<=export<=special[1][-1]<=snap["at"]<=emitted[FINAL]<=special[2][-1],
                "challenge outside export")
    else:
        require(joined<=emitted[FINAL]<=special[-1][-1]<=export, "late challenge before export")
    live = []
    offered = {k:[] for k in "RDC"}
    accepted = {k:[] for k in "RDCS"}
    done = {k:[] for k in accepted}
    denied = {k:[] for k in accepted}
    for t,tid,a,s,k in rows:
        if a=="K":
            # R is a single flush scope even when it contains several keys.
            require(cut<=t<=drained and len({stage for stage,_ in live})==pending,
                    "cutoff occupancy")
        if a not in "+-x":
            continue
        require(tid==threads[s], "journal thread")
        if a!="-" and s!="S":
            offered[s].append(k)
            require(emitted[k]<=t, "attempt before emission")
        if a=="+":
            require(t<=cut,"admission after cutoff")
            live.append((s,k))
            accepted[s].append((k,t))
        elif a=="-":
            require((s,k) in live and t<=drained,"unknown or late completion")
            live.remove((s,k))
            done[s].append((k,t))
        else:
            require(t>=cut,"premature rejection")
            denied[s].append(k)
    require(not live,"incomplete admission")
    for s in accepted:
        if s!="S":
            require(offered[s]==list(emitted) and denied[s][-1:]==[FINAL],
                    "missing attempt or late challenge "+s)
        require(len(accepted[s])==len(done[s])==counts[s], "admission count "+s)
        for (key,a),(endkey,z),(stamp,lo,hi) in zip(accepted[s],done[s],times[s]):
            require(key==endkey==stamp and lo<=hi<=z and a<=z, "stamp or completion "+s)
            # D timestamps the successful receive before parsing and admission.
            require((lo<=a if s=="D" else a<=lo), "admission order "+s)
    report = dict(excluded=denied,last_done={s:v[-1][1] for s,v in done.items()},
                  late_callback=next(t for t,_,a,s,k in rows if (a,s,k)==("x","C",FINAL)))
    require(report["late_callback"]<=special[-1][-1],"challenge not acknowledged")
    if flight:
        hold,_,release,_ = (t for _,_,t in special)
        require(times["C"][-1][0]==HELD and pending>=1 and
                times["B"][-1][2]<=hold<=trigger<=sig<=cut<=release<=times["P"][-1][1],
                "callback did not straddle cutoff")
        report.update(held=hold,released=release)
    return report


def check(case, root):
    def load(name):
        return json.loads((case/(name+".json")).read_text())

    spec,rt,stop,exit = map(load,["spec","runtime","shutdown","exit"])
    mode = spec["mode"]
    require(mode in ("flight","active","passive","interrupt","during") and spec["window"]==64,"case")
    pid = rt["pid"]
    sig = stop["sigint"]
    ms = (stop["end"]-sig)/1000000
    service = case/"service"
    trace = case/Path(spec["child"]["K4_TRACE_DIR"]).name
    prior.passive = root.resolve()/"build"
    prior.manifest = json.loads((prior.passive/"diagnostic.json").read_text())
    variant = "passive" if mode=="passive" else "witness"
    prior.gate["objects"]["parameter_bridge"] = prior.manifest[variant]
    refs = prior.identity(case,spec,rt,stop,1)
    report = dict(mode=mode,bindings=len(refs),pid=pid,leader=stop["launch_exit"],bridge=exit["code"],
                  publisher=stop["publisher"]["code"],sigint=sig,elapsed_ms=ms)
    require(exit["pid"]==pid and exit["leader"]==stop["leader"] and not stop["child_tasks"]
            and report["publisher"]==report["leader"]==0, "supervision")
    require(min(stop["free_after"],*(x[1] for x in stop["disk"]))>10000000000,"SSD floor")
    log = (case/"launch.log").read_text()
    required = {f"pose-{k}-{pid}.csv" for k in "BP"} | {f"receiver-{pid}.csv"}
    required |= {"callbacks.bin","samples.bin","footer","boundary"}
    files = {f.name for directory in (trace,service) for f in directory.iterdir()}
    if exit["code"] or files!=required or ms>=5000:
        report.update(complete=False,missing=sorted(required-files),extra=sorted(files-required),
                      frozen=stop.get("frozen"),error="child status, grace or incomplete export")
        return report
    require(0<ms and f"process has finished cleanly [pid {pid}]" in log and
            "sending signal 'SIGINT'" in log and "SIGKILL" not in log and
            "sending signal 'SIGTERM'" not in log, "shutdown signals")
    fields = [line.split() for line in (service/"boundary").read_text().splitlines()]
    require([r[0] for r in fields]=="pid cutoff pending drained joined R D O C S".split()
            and fields[0]==["pid",str(pid)], "boundary identity")
    bounds = [int(v) for _,v in fields[1:5]]
    cut,pending,drained,joined = bounds
    require(0<=pending<=3 and stop["trigger"]<=sig<=cut<=drained<=joined<=stop["end"],
            "drain order")
    counts = {s:int(n) for s,n,m in fields[5:] if n==m}
    require(len(counts)==5 and counts["O"]==0,"unfinished admission")
    with (case/"emissions.csv").open() as f:
        source = [tuple(map(int,r)) for r in csv.reader(f)]
    emitted = {k:t for k,t,_ in source}
    tail = [HELD] if mode=="flight" else [4000000000+i*1000000 for i in range(1,len(source)-64)]
    require([r[0] for r in source]==WINDOW+tail+[FINAL] and
            all(a<=b for _,a,b in source) and all(a[2]<=b[1] for a,b in zip(source,source[1:]))
            and source[63][2]<=sig and joined<=emitted[FINAL]<=stop["end"],"emission schedule")
    if mode!="flight":
        require(len(tail)>=16 and emitted[tail[0]]<sig<emitted[FINAL],"inactive at SIGINT")
    if mode in ("active","during"):
        require(any(sig<t<=cut for t in emitted.values()),"no traffic between signal and cutoff")
    require(64<=counts["C"]<=counts["D"]<=counts["R"]<len(source),"window gap or final included")
    keys = {s:list(emitted)[:counts[s]] for s in "RDC"}
    times = {}
    threads = {}
    with (trace/f"receiver-{pid}.csv").open() as f:
        header,*body,footer = csv.reader(f)
    require(header=="stage stamp_ns lo_ns hi_ns tid batch".split() and
            footer==["F",str(len(body)),"0","0",str(pid),"0"] and
            len(body)==counts["R"]+counts["D"],"receiver footer")
    for s in "RD":
        rows = [tuple(map(int,r[1:])) for r in body if r[0]==s]
        require([r[0] for r in rows]==keys[s],"receiver prefix "+s)
        times[s] = [r[:3] for r in rows]
        threads[s], = {r[3] for r in rows}
        batches = {}
        for k,lo,hi,_,batch in rows:
            require(emitted[k]<=lo<=hi<=drained,"receiver bounds")
            if s=="R":
                require(batch>0 and batch in (len(batches),len(batches)+1) and
                        batches.setdefault(batch,(lo,hi))==(lo,hi),"flush sequence")
            else:
                require(lo==hi and not batch,"completed read")
    require(rt["threads"][str(threads["R"])]=="ZMQbg/IO/0" and threads["R"]!=threads["D"],"IO TID")
    footer = (service/"footer").read_text().splitlines()
    worker,tid,cpu = footer[3].split()
    threads["S"] = int(tid)
    require(worker=="sampler" and int(cpu)>0 and tid in rt["threads"] and
            len(set(threads.values()))==3, "sampler TID")
    require(footer[:3]==[f"pid {pid}",f'callbacks {counts["C"]} {counts["C"]} 0',
                         f'samples {counts["S"]} 0'] and footer[4:]==["topic "+n for n in prior.names],
            "service footer")
    callbacks = list(read_records(service/"callbacks.bin"))
    threads["C"] = threads["D"]
    times["C"] = []
    end = cpu_end = 0
    for stamp,a,b,c,d,reader,topic in callbacks:
        require(reader==threads["D"] and str(reader) in rt["threads"] and topic==23 and
                end<=a<=b<=drained and cpu_end<=c<=d,"callback span")
        end,cpu_end = b,d
        times["C"].append((stamp,a,b))
    require([r[0] for r in callbacks]==keys["C"],"callback prefix")
    times["S"] = []
    end = 0
    counters = [0]*3
    for lo,hi,cpu,wait,slices,reader,state in read_records(service/"samples.bin"):
        require(reader==threads["D"] and end<=lo<=hi<=drained and
                all(x<=y for x,y in zip(counters,[cpu,wait,slices])),"sampler record")
        counters = [cpu,wait,slices]
        times["S"].append((0,lo,hi))
        end = hi
    require(len(times["S"])==counts["S"]>=3 and
            times["S"][0][1]<emitted[WINDOW[5]] and end>=emitted[WINDOW[-5]],"sampler coverage")
    starts = []
    for s in "PB":
        w = read_writer(trace/f"pose-{s}-{pid}.csv",trace.name)
        require(not (w.dropped or w.cal_dropped or w.cal.steps) and len(w.cal.pairs)>=2 and
                [k for _,k,t in w.events]==keys["C"],"pose footer or keys "+s)
        times[s] = [(k,t,t) for _,k,t in w.events]
        starts.append(w.cal.pairs[-1][0])
    require(joined<=starts[0]<=starts[1],"export before join")
    for i,(_,d,_) in enumerate(times["D"]):
        require(times["R"][i][1]<=d, "read before availability")
    for i,(stamp,a,b) in enumerate(times["C"]):
        r,d,x,y = (times[s][i][1] for s in "RDBP")
        require(emitted[stamp]<=r<=d<=a<=x<=y<=b,"exact join")
    require(times["C"][63][2]<=sig, "registered window still open")
    order = [("boundary",128)] + [(f"pose-{s}-{pid}.csv",128) for s in "PB"]
    order += [(name,mask) for name in ("callbacks.bin","samples.bin") for mask in (256,8)]
    order += [("footer",128),(f"receiver-{pid}.csv",128)]
    events = [e for e in stop["events"] if (e["name"],e["mask"]) in order]
    require([(e["name"],e["mask"]) for e in events]==order and
            starts[1]<=events[3]["seen"]<=events[-1]["seen"]<=stop["end"] and
            threads["S"] not in events[3]["tasks"],"export order or sampler still present")
    if mode=="during":
        snap = load("snapshot")
        paths = [trace/f"pose-{k}-{pid}.csv" for k in "BP"] + [service/"callbacks.bin"]
        require(snap["hashes"]=={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
                "closed trace changed")
        report.update(snapshot=snap["at"],unchanged=sorted(snap["hashes"]))
    if mode!="passive":
        report["journal"] = journal(case/"journal",emitted,bounds,counts,times,threads,
                                    mode,sig,stop["trigger"],starts[0])
    else:
        require(not (case/"journal").exists(),"passive observer")
    return dict(report,complete=True,cutoff=cut,pending=pending,drained=drained,joined=joined,
                export_start=starts[0],receiver_seen=events[-1]["seen"],threads=threads,
                offered=len(source),admitted=counts,window_joined=64,shutdown_joined=counts["C"]-64,
                outside_window_unrecorded={s:list(emitted)[counts[s]:] for s in keys},
                last_join={s:times[s][counts["C"]-1] for s in "RDCBP"})


if __name__=="__main__":
    case = Path(sys.argv[1])
    try:
        result = check(case,case.parent)
    except (ValueError, KeyError, OSError, IndexError, TypeError, struct.error) as error:
        result = dict(complete=False,error=str(error))
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["complete"] else 1)
