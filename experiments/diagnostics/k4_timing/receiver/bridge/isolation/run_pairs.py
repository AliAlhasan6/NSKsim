"""Directly supervise the retained bridge, one publisher and one passive ROS sink."""
import gzip
import json
import os
from pathlib import Path
import resource
import shutil
import signal
import subprocess as sp
import sys
import time
import uuid

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parents[2]))
import objects

assert __debug__
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
logs = Path("experiments/logs/b3test")
gate = json.loads((logs / "b3test_room74_k4_timing_03_evidence/receiver-gate.json").read_text())
build = (logs / "room74_k4_bridge_b8ce6ef/build").resolve()
overlay = (logs / "room74_k4_timing_b2d77ba/build").resolve()
manifest = json.loads((overlay / "diagnostic.json").read_text())
identities = json.loads((build / "identities.json").read_text())
exe = build / "probe/lib/ros_gz_bridge/parameter_bridge"
topics = gate["topics"]
k4, = [a for a in topics if a.startswith("/model/robot_4/pose@")]
assert len(set(topics)) == len(topics) == 26
assert str(exe) == gate["objects"]["parameter_bridge"]["path"]
load, dest = [Path(p).resolve() for p in sys.argv[1:3]]
dest.mkdir()


def write(path, data):
    path.write_text(json.dumps(data, indent=2) + "\n")


def capture(folder, tag, proc, bridge):
    root = Path("/proc") / str(proc.pid)
    raw = (root / "maps").read_text()
    with gzip.open(folder / (tag+".maps.gz"), "wt") as f:
        f.write(raw)
    argv = (root / "cmdline").read_bytes().decode().strip("\0").split("\0")
    assert argv == proc.args and (root / "exe").resolve() == Path(argv[0]).resolve()
    assert int((root / "stat").read_text().rsplit(")", 1)[1].split()[1]) == os.getpid()
    libs = {}
    if bridge:
        libs.update(objects.mapped(proc.pid, "bridge", manifest))
    if bridge or tag == "publish":
        for key, record in gate["objects"].items():
            if key == "parameter_bridge" and not bridge:
                continue
            path = Path(record["path"])
            st = path.stat()
            matches = {tuple(line.split(maxsplit=5)[3:]) for line in raw.splitlines()
                       if len(line.split(maxsplit=5)) == 6 and
                       Path(line.split(maxsplit=5)[5]).name.split(".so")[0] == key}
            (dev, ino, mapped), = matches
            assert mapped == str(path) and int(ino) == st.st_ino
            assert tuple(int(s, 16) for s in dev.split(":")) == (os.major(st.st_dev), os.minor(st.st_dev))
            libs[key] = objects.identity(path)
            assert libs[key] == identities[str(path)]
            assert all(record[k] == v for k, v in libs[key].items())
    write(folder / (tag+".json"), dict(pid=proc.pid, parent=os.getpid(), argv=argv, libs=libs,
          executable=objects.identity((root / "exe").resolve()), nice=os.getpriority(os.PRIO_PROCESS, proc.pid),
          affinity=sorted(os.sched_getaffinity(proc.pid)), policy=os.sched_getscheduler(proc.pid),
          threads={t.name: (t / "comm").read_text().strip() for t in (root / "task").iterdir()}))


def case(label, workload, arm, index):
    print(label, time.ctime(), flush=True)
    folder = dest / label
    folder.mkdir()
    free = shutil.disk_usage(folder).free
    assert free > 10500000000
    trace = folder / "traces"
    trace.mkdir()
    port = 31000 + os.getpid() % 10000
    env = {k:v for k,v in os.environ.items() if not k.startswith(
           ("GZ_", "IGN_", "K4_", "LD_PRELOAD", "LD_DEBUG", "ROS_", "RMW_", "FASTRTPS_", "FASTDDS_"))}
    settings = dict(GZ_PARTITION="k4"+uuid.uuid4().hex, GZ_IP="127.0.0.1",
                    GZ_DISCOVERY_MSG_PORT=str(port), GZ_DISCOVERY_SRV_PORT=str(port+1),
                    ROS_DOMAIN_ID=str(60+(os.getpid()+index)%35), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                    ROS_LOG_DIR=str(folder/"roslogs"), ROS_HOME=str(folder/"ros"))
    env.update(settings)
    extra = dict(K4_TRACE_DIR=str(trace), LD_LIBRARY_PATH=str(overlay/"overlay")+":"+env["LD_LIBRARY_PATH"])
    groups = {"shared": topics} if arm == "A" else {"rest": [a for a in topics if a != k4], "solo": [k4]}
    write(folder / "spec.json", dict(topics=topics, groups=groups, workload=workload, arm=arm,
          settings=settings, extra=extra, free=free, parent=os.getpid(), start=time.monotonic_ns()))
    procs, status = {}, {}

    def spawn(tag, args, child_env):
        with (folder / (tag+".log")).open("xb") as f:
            procs[tag] = sp.Popen(list(map(str, args)), env=child_env, stdout=f,
                                  stderr=sp.STDOUT, start_new_session=True)

    def usage():
        return {tag: list(map(int, Path(f"/proc/{procs[tag].pid}/stat").read_text().split()[13:15]))
                for tag in groups}

    try:
        for tag, args in groups.items():
            spawn(tag, [exe, *args], dict(env, **extra))
        for tag in ("observe", "publish"):
            spawn(tag, [sys.executable, "-B", here/"traffic.py", tag, folder, load/(workload+".csv")], env)
        until = time.monotonic()+12
        while not (folder/"ready").exists():
            assert time.monotonic() < until and all(p.poll() is None for p in procs.values())
            time.sleep(.025)
        for tag, p in procs.items():
            capture(folder, tag, p, tag in groups)
        status.update(ticks=os.sysconf("SC_CLK_TCK"), before=usage(), go=time.monotonic_ns())
        (folder/"go").touch()
        status["publish"] = procs["publish"].wait(timeout=20)
        assert status["publish"] == 0
        status.update(after=usage(), done=time.monotonic_ns())
        (folder/"done").touch()
        status["observe"] = procs["observe"].wait(timeout=5)
        assert status["observe"] == 0
        for tag in groups:
            p = procs[tag]
            assert p.poll() is None
            p.send_signal(signal.SIGINT)
        for tag in groups:
            p = procs[tag]
            until = time.monotonic()+20
            while time.monotonic() < until:
                pid, code, ru = os.wait4(p.pid, os.WNOHANG)
                if pid:
                    p.returncode = os.waitstatus_to_exitcode(code)
                    status[tag] = dict(pid=pid, code=p.returncode, signal="SIGINT",
                                       user=ru.ru_utime, system=ru.ru_stime)
                    assert p.returncode == 0
                    break
                time.sleep(.01)
            else:
                raise TimeoutError(tag)
        assert not list(trace.glob("*.partial"))
        assert len(list(trace.glob("*.csv"))) == len(groups)+2
    finally:
        for tag, p in procs.items():
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except sp.TimeoutExpired:
                    p.kill()
                    p.wait()
            status[tag+"_exit"] = p.returncode
        write(folder / "exit.json", status)


if sys.argv[3] == "pilot":
    for j, a in enumerate("AB"):
        case("pilot-"+a, "burst", a, j)
else:
    assert sys.argv[3] == "measure"
    for pair in range(6):
        for j, workload in enumerate(("ordinary", "burst")):
            for n, a in enumerate("AB" if (pair+j)%2 == 0 else "BA"):
                case(f"{workload}-{pair+1}-{a}", workload, a, 4*pair+2*j+n)
