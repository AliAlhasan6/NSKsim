"""One private ROS launch, one directly supervised shared bridge. No simulator."""
import ctypes
import json
import os
from pathlib import Path
import re
import resource
import select
import shutil
import signal
import struct
import subprocess as sp
import sys
import time
import uuid

if not __debug__:
    raise RuntimeError("assertions required")
resource.setrlimit(resource.RLIMIT_CORE, (0,0))
now = time.monotonic_ns
j = Path(__file__).resolve().parents[1]
diag = j.parents[1]
sys.path.insert(0,str(diag))
import objects
from invocation import launch_flags

logs = Path("experiments/logs/b3test").resolve()
old = logs/"b3test_room74_k4_timing_03_evidence"
build = logs/"room74_k4_bridge_b8ce6ef/build"
passive = logs/"room74_k4_service_d36f0be/sparse/passive"
install = build/"probe"
exe = install/"lib/ros_gz_bridge/parameter_bridge"
gate = json.loads((old/"receiver-gate.json").read_text())
manifest = json.loads((passive/"diagnostic.json").read_text())
topics = gate["topics"]
assert len(set(topics)) == len(topics) == 26 and str(exe)==gate["objects"]["parameter_bridge"]["path"]
assert manifest["bridge"]["sha256"] == "97fce10fccd477e7c62e1a5afa5e356efaf27e225ce4df749b19743a12f9eaa0"
base = Path(sys.argv[1]).resolve()
mode = sys.argv[2]
blocks, tick_us = {"prefix":(12,10500), "early":(0,10500), "short":(120,10500),
                   "full":(27829,10500), "interrupt":(27829,1500)}[mode]
folder = base/mode
assert shutil.disk_usage(base).free > 11000000000
folder.mkdir()
service = folder/"service"
trace = folder/("export_"+uuid.uuid4().hex)
for p in (trace,service):
    p.mkdir()


def save(name,data):
    (folder/name).write_text(json.dumps(data,indent=2)+"\n")


def identify(pid,leader):
    proc = Path("/proc")/str(pid)
    raw = (proc/"maps").read_text()
    (folder/"bridge.maps").write_text(raw)
    argv = (proc/"cmdline").read_bytes().decode().strip("\0").split("\0")
    assert argv == [str(exe),*topics] and (proc/"exe").resolve()==exe
    assert int((proc/"stat").read_text().rsplit(")",1)[1].split()[1])==leader.pid
    pipes = {}
    for fd in ("1","2"):
        target = os.readlink(proc/"fd"/fd)
        assert target.startswith("pipe:")
        peers = [p.name for p in (Path("/proc")/str(leader.pid)/"fd").iterdir()
                 if os.readlink(p)==target]
        assert peers
        pipes[fd] = [target,peers]
    env = dict(s.split("=",1) for s in (proc/"environ").read_bytes().decode().strip("\0").split("\0"))
    allowed = {k:v for k,v in env.items() if k.startswith(
               ("K4_", "SERVICE_", "GZ_", "ROS_", "LD_", "RMW_"))}
    assert all(allowed[k]==v for k,v in {**settings,**child}.items())
    assert not any(k in env for k in ("K4_TEST_INJECT","SERVICE_CONTROL","LD_PRELOAD","LD_AUDIT"))
    libs = objects.mapped(pid,"bridge",manifest)
    for k,item in gate["objects"].items():
        p = Path(item["path"])
        (dev,ino,path), = {tuple(line.split(maxsplit=5)[3:]) for line in raw.splitlines()
                           if len(line.split(maxsplit=5))==6 and
                           Path(line.split(maxsplit=5)[5]).name.split(".so")[0]==k}
        st = p.stat()
        assert path==str(p) and int(ino)==st.st_ino
        assert tuple(int(s,16) for s in dev.split(":"))==(os.major(st.st_dev),os.minor(st.st_dev))
        libs[k] = objects.identity(p)
        assert all(item[name]==v for name,v in libs[k].items())
    save("runtime.json",dict(pid=pid,parent=leader.pid,pipes=pipes,argv=argv,libs=libs,env=allowed,
         threads={p.name:(p/"comm").read_text().strip() for p in (proc/"task").iterdir()},
         affinity=sorted(os.sched_getaffinity(pid)),policy=os.sched_getscheduler(pid),
         status=[s for s in (proc/"status").read_text().splitlines()
                 if s.startswith(("Uid:","CapEff:","Seccomp:","VmHWM:"))]))


def tasks(pid):
    try:
        return sorted(int(p.name) for p in Path(f"/proc/{pid}/task").iterdir())
    except FileNotFoundError:
        return []


def shutdown(leader,pid):
    # Watch only the two trace directories. Times are observations, not syscall timestamps.
    libc = ctypes.CDLL(None,use_errno=True)
    fd = libc.inotify_init1(os.O_NONBLOCK|os.O_CLOEXEC)
    assert fd>=0
    watches = {}
    for folder_ in (service,trace):
        wd = libc.inotify_add_watch(fd,os.fsencode(folder_),0x100|0x80|0x8|0x2)
        assert wd>0
        watches[wd]=folder_
    events = []
    stopped = False
    result.update(pre_stop_tasks=tasks(pid),sigint=now())
    leader.send_signal(signal.SIGINT)
    start = time.monotonic()
    try:
        while True:
            if select.select([fd],[],[],.005)[0]:
                data = os.read(fd,65536)
                seen = now()
                pos = 0
                while pos<len(data):
                    wd,mask,cookie,size = struct.unpack_from("iIII",data,pos)
                    name = data[pos+16:pos+16+size].rstrip(b"\0").decode()
                    pos += 16+size
                    assert wd in watches and not mask&0x4000
                    path = watches[wd]/name
                    if mode=="interrupt" and not stopped and name=="callbacks.bin" and mask&0x100:
                        assert (Path(f"/proc/{pid}/exe")).resolve()==exe
                        os.kill(pid,signal.SIGSTOP)
                        result["stop_sent"] = now()
                        stopped = True
                    if mask&0x2 and any(e["name"]==name and e["mask"]==mask for e in events):
                        continue
                    try:
                        length = path.stat().st_size
                    except FileNotFoundError:
                        length = None
                    events.append(dict(seen=seen,name=name,mask=mask,size=length,tasks=tasks(pid)))
            elif leader.poll() is not None:
                break
            if stopped and "frozen" not in result:
                proc = Path(f"/proc/{pid}")
                state = (proc/"stat").read_text().rsplit(")",1)[1].split()[0]
                if state=="T":
                    result["frozen"]=dict(at=now(),state=state,
                        files={p.name:p.stat().st_size for p in service.iterdir()})
            if time.monotonic()-start>60:
                raise TimeoutError("launch did not stop")
    finally:
        os.close(fd)
        result.update(end=now(),events=events,launch_exit=leader.poll(),child_tasks=tasks(pid))


def stop(p):
    for sig,timeout in ((signal.SIGINT,60),(signal.SIGTERM,30),(signal.SIGKILL,5)):
        if p.poll() is not None:
            return
        p.send_signal(sig)
        try:
            p.wait(timeout=timeout)
        except sp.TimeoutExpired:
            pass


env = {k:v for k,v in os.environ.items() if not k.startswith(
    ("K4_","SERVICE_","LD_DEBUG","LD_PRELOAD","LD_AUDIT","GZ_","IGN_","ROS_","RMW_","FASTRTPS_","FASTDDS_"))}
port = 31000+os.getpid()%11000
settings = dict(GZ_PARTITION=trace.name,GZ_IP="127.0.0.1",GZ_DISCOVERY_MSG_PORT=str(port),
    GZ_DISCOVERY_SRV_PORT=str(port+1),ROS_DOMAIN_ID=str(60+os.getpid()%35),
    ROS_AUTOMATIC_DISCOVERY_RANGE="OFF",ROS_LOG_DIR=str(folder/"roslogs"),ROS_HOME=str(folder/"ros"))
env.update(settings,BRIDGE_CASE=str(folder))
child = dict(K4_TRACE_DIR=str(trace),SERVICE_DIR=str(service),LD_DEBUG="bindings",
             LD_DEBUG_OUTPUT=str(folder/"bindings"),
             LD_LIBRARY_PATH=str(passive)+":"+json.loads((old/"loader-env.json").read_text())["LD_LIBRARY_PATH"])
cmd = ["ros2","launch",str(j/"bridge.launch.py"),"--noninteractive"]
if mode == "prefix":
    # The original launcher passes this via the simulator role's environment.
    env["K4_TRACE_DIR"] = child["K4_TRACE_DIR"]
    cmd = ["ros2","launch",str(j/"export/prefix.launch.py"),"--noninteractive",
           *launch_flags(child, diag/"exec_pose.sh", install)]
pubcmd = [str(base/"publish"),str(folder/"emissions.csv"),str(blocks),str(tick_us)]
save("spec.json",dict(install=str(install),prefix=str(diag/"exec_pose.sh"),topics=topics,child=child,
     env=settings,leader=cmd,publisher=pubcmd,mode=mode,blocks=blocks,tick_us=tick_us))
log = folder/"launch.log"
result = dict(start=now(),disk=[])
with log.open("xb") as f:
    leader = sp.Popen(cmd,env=env,stdout=f,stderr=sp.STDOUT,start_new_session=True)
pub = None
try:
    until = time.monotonic()+15
    while time.monotonic()<until:
        raw = log.read_text(errors="replace")
        m = re.search(r"process started with pid \[(\d+)\]",raw)
        if m and raw.count("Creating GZ->ROS Bridge:")==26 and (trace/f"pose-P-{m[1]}.csv.partial").exists():
            break
        assert leader.poll() is None
        time.sleep(.025)
    else:
        raise TimeoutError(log)
    pid = int(m[1])
    identify(pid,leader)
    result.update(leader=leader.pid,bridge=pid)
    print(mode,leader.pid,pid,"ready",time.ctime(),flush=True)
    if blocks:
        with (folder/"publish.log").open("xb") as f:
            pub = sp.Popen(pubcmd,env=env,stdout=f,stderr=sp.STDOUT,start_new_session=True)
        result["publisher"]=dict(pid=pub.pid,exe=objects.identity(base/"publish"),start=now())
        deadline = time.monotonic()+blocks*5*tick_us/1e6+25
        while pub.poll() is None:
            free = shutil.disk_usage(base).free
            result["disk"].append([now(),free])
            assert free>10500000000 and leader.poll() is None and time.monotonic()<deadline
            try:
                pub.wait(timeout=5)
            except sp.TimeoutExpired:
                continue
        result["publisher"].update(code=pub.returncode,end=now())
        assert pub.returncode==0
    assert leader.poll() is None
    status = Path(f"/proc/{pid}/status").read_text()
    result["peak_kib_before_shutdown"]=int(re.search(r"VmHWM:\s+(\d+)",status)[1])
    shutdown(leader,pid)
    print(mode,"launch",leader.returncode,"child",(folder/"exit.json").read_text(),flush=True)
finally:
    if pub:
        stop(pub)
    stop(leader)
    result["free_after"]=shutil.disk_usage(base).free
    save("shutdown.json",result)
