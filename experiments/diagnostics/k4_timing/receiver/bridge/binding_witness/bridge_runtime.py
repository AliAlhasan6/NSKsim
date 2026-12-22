"""Linux direct-child supervision. Only bridge_pairs.run calls the real arm path."""
import ctypes
import os
from pathlib import Path
import resource
import signal
import socket
import stat
import struct
import time

from . import bridge_contract as c, bridge_journal as j, bridge_review as review
from .bridge_contract import NS, canonical, require, sha

now = time.monotonic_ns
libc = ctypes.CDLL(None, use_errno=True)
cancelled = False


def cancel(*_):
    global cancelled
    cancelled = True


def save(path, data):
    with path.open("xb") as f:
        f.write(data if type(data) is bytes else canonical(data))
        f.flush()
        os.fsync(f.fileno())


def limits(apply=False):
    for name, value in c.LIMITS.items():
        kind = getattr(resource, "RLIMIT_"+name)
        _, hard = resource.getrlimit(kind)
        require(hard == resource.RLIM_INFINITY or hard >= value, "unsupported limit "+name)
        if apply:
            resource.setrlimit(kind, (value, value))


def free():
    s = os.statvfs(c.si.LOGS)
    return s.f_bavail*s.f_frsize


def preflight():
    c.si.directory(c.si.LOGS.absolute())
    device = c.si.LOGS.stat().st_dev
    block = Path(f"/sys/dev/block/{os.major(device)}:{os.minor(device)}").resolve(strict=True)
    disk = block.parent if (block/"partition").exists() else block
    require(device == Path("/").stat().st_dev and (disk/"queue/rotational").read_text().strip() == "0"
            and os.getuid() == os.geteuid() != 0 and c.si.LOGS.stat().st_uid == os.getuid()
            and not c.si.LOGS.stat().st_mode & 0o002, "owned Ubuntu SSD parent required")
    require(os.sched_getscheduler(0) == 0 and os.getpriority(os.PRIO_PROCESS, 0) == 0 and
            len(list(Path("/proc/self/task").iterdir())) == 1, "ordinary single-thread parent")
    require(not any(k.startswith("LD_") or k == "GLIBC_TUNABLES" for k in os.environ)
            and not Path("/etc/ld.so.preload").exists(), "loader overrides")
    limits()
    require(c.storage.decision(free(), "prelaunch") == "launch", "launch storage")


def check_ports(env):
    for key in ("GZ_DISCOVERY_MSG_PORT", "GZ_DISCOVERY_SRV_PORT"):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(("127.0.0.1", int(env[key])))


def usage(folder):
    total = 0
    for p in folder.rglob("*"):
        try:
            s = p.lstat()
        except FileNotFoundError:  # atomic .partial rename
            continue
        require(stat.S_ISDIR(s.st_mode) or stat.S_ISREG(s.st_mode), "nonregular output")
        total += max(s.st_blocks*512, s.st_size)
    return total


def terminal(pid):
    return os.waitid(os.P_PID, pid, os.WEXITED | os.WNOHANG | os.WNOWAIT) is not None


def reap(child, options=0):
    pid, status, ru = os.wait4(child["pid"], options)
    require(pid == child["pid"], "child still running")
    user, system = (round(t*1e6) for t in (ru.ru_utime, ru.ru_stime))
    child.update(waited=pid, status=status, code=os.waitstatus_to_exitcode(status), end=now(),
                 cpu_us=user+system, user_us=user, system_us=system)


def send(child, sig):
    t = now()
    os.kill(child["pid"], sig)  # direct, unreaped child
    child["signals"].append([t, int(sig)])
    return t


def cleanup(child, grace=2):
    if "waited" in child:
        return
    if not terminal(child["pid"]):
        send(child, signal.SIGTERM)
        until = now()+grace*NS
        while not terminal(child["pid"]) and now() < until:
            time.sleep(.01)
        if not terminal(child["pid"]):
            send(child, signal.SIGKILL)
    reap(child)


def _spawn(role, label, owner, fd, approval):
    """Derive both command lines here. No alternate command or environment parameter."""
    m = owner["manifest"]
    require(approval == "WORK-APPROVED-W5C2B-"+m["operation"] and
            owner["parent"] == os.getpid() and role in ("bridge", "publish"), "pilot release")
    folder = c.X/label
    spec = c.spec(m, label)
    argv, env = spec[role]["argv"], spec[role]["env"]
    require(argv[0] == str((c.elf.PASSIVE if role == "bridge" else c.PUBLISH).absolute()),
            "fixed executable")
    for obj in c.identities(m, role, label.endswith("B")):
        require(c.elf.stamp(Path(obj["path"])) == obj["identity"], "changed launch object")
    parent = os.getpid()
    with (folder/(role+".log")).open("xb") as log, open(os.devnull, "rb") as null:
        start = now()
        pid = os.fork()
        if pid == 0:
            try:
                if libc.prctl(1, signal.SIGKILL, 0, 0, 0) or os.getppid() != parent:
                    os._exit(124)
                os.setsid()
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGPIPE, signal.SIGXFSZ):
                    signal.signal(sig, signal.SIG_DFL)
                os.dup2(null.fileno(), 0)
                os.dup2(log.fileno(), 1)
                os.dup2(1, 2)
                if role == "bridge":
                    header = j.initial(spec["token"], parent, os.getpid())
                    if os.pwrite(fd, header, 0) != len(header):
                        os._exit(123)
                    os.dup2(fd, 3)
                    os.set_inheritable(3, True)
                os.closerange(4 if role == "bridge" else 3, 1 << 20)
                limits(True)
                os.chdir(folder)
                os.execve(argv[0], argv, env)
            finally:
                os._exit(125)
    return dict(pid=pid, start=start, signals=[])


def tasks(pid):
    return sorted(int(p.name) for p in Path(f"/proc/{pid}/task").iterdir())


def capture(folder, tag, role, child, m, spec, owner, row):
    pid = child["pid"]
    proc = Path("/proc")/str(pid)
    fields = (proc/"stat").read_text().rsplit(")", 1)[1].split()
    raw = (proc/"maps").read_bytes()
    save(folder/(tag+".maps"), raw)
    entries = (proc/"environ").read_bytes().rstrip(b"\0").decode().split("\0")
    env = dict(s.split("=", 1) for s in entries)
    require(len(entries) == len(env) and env == spec[role]["env"], "effective environment")
    threads = {t.name: (t/"comm").read_text().strip() for t in (proc/"task").iterdir()}
    children = [v for tid in threads for v in (proc/"task"/tid/"children").read_text().split()]
    obs = row[tag] = dict(pid=pid, parent=int(fields[1]), birth=int(fields[19]),
                          exe=os.readlink(proc/"exe"), env=env, threads=threads, children=children,
                          argv=(proc/"cmdline").read_bytes().rstrip(b"\0").decode().split("\0"),
                          affinity=sorted(os.sched_getaffinity(pid)), policy=os.sched_getscheduler(pid),
                          nice=os.getpriority(os.PRIO_PROCESS, pid), at=now())
    review.process(m, role, spec, owner, obs, pid, raw.decode())


def watch(folder, trace):
    fd = libc.inotify_init1(os.O_CLOEXEC | os.O_NONBLOCK)
    require(fd >= 0, "inotify")
    try:
        for path in (folder/trace, folder/"service"):
            require(libc.inotify_add_watch(fd, os.fsencode(path), 256 | 128 | 8) > 0, "watch")
        return fd
    except BaseException:
        os.close(fd)
        raise


def notifications(fd, pid, events):
    while True:
        try:
            block = os.read(fd, 65536)
        except BlockingIOError:
            return
        pos = 0
        while pos < len(block):
            wd, mask, _, size = struct.unpack_from("iIII", block, pos)
            name = block[pos+16:pos+16+size].rstrip(b"\0").decode()
            pos += 16+size
            require(wd > 0 and mask in (256, 128, 8), "notification loss")
            if not name.endswith(".partial"):
                events.append(dict(name=name, mask=mask, seen=now(), tasks=tasks(pid)))


def deadline(limit):
    if cancelled:
        raise InterruptedError("cancelled")
    if now() >= limit:
        raise TimeoutError("phase deadline")


def arm(label, owner, approval):
    m = owner["manifest"]
    spec = c.spec(m, label)
    folder = c.X/label
    folder.mkdir(mode=0o700)
    save(folder/"spec.json", spec)
    for name in (spec["trace"], "service", "roslogs"):
        (folder/name).mkdir()
    row = dict(errors=[], resources=[], exports=[])
    fd = notify = None
    children = []
    snapshots = []
    prior = usage(folder.parent)-usage(folder)

    def attempt(fn, *args):
        try:
            return fn(*args)
        except BaseException as exc:
            row["errors"].append(repr(exc))

    def guard(phase="active"):
        n = sum(len(tasks(p["pid"])) for p in children if "waited" not in p)
        size = usage(folder)
        sample = [phase, free(), n, size, prior+size]
        row["resources"].append([now(), *sample])
        review.resource_check(*sample)
        if phase != "teardown":
            deadline(end)

    def checkpoint(name):
        row[name+"_begin"] = now()
        raw = j.snapshot(fd)
        row[name] = now()
        save(folder/(name+".bin"), raw)
        snapshots.append((row[name+"_begin"], row[name], raw))
        header = j.initial(spec["token"], owner["parent"], b["pid"])
        j.checkpoints(snapshots, header, j.expected(m), label.endswith("B"),
                      b["start"], row["ready"]["at"])

    end = now()+60*NS
    try:
        fd = j.channel()
        check_ports(spec["bridge"]["env"])
        guard("prelaunch")
        b = row["bridge"] = _spawn("bridge", label, owner, fd, approval)
        children.append(b)
        pid = b["pid"]
        limit = b["start"]+15*NS
        while True:
            deadline(limit)
            require(not terminal(pid), "early bridge exit")
            if "startup" not in row and os.readlink(f"/proc/{pid}/exe") == spec["bridge"]["argv"][0]:
                row["startup"] = now()
            log = (folder/"bridge.log").read_bytes()
            if "startup" in row and review.routes(log.decode(), spec["bridge"]["argv"]):
                row.update(ready_size=len(log), ready_hash=sha(log))
                break
            guard()
            time.sleep(.01)
        capture(folder, "ready", "bridge", b, m, spec, owner, row)
        attempt(checkpoint, "before")
        guard()
        deadline(limit)
        require(row["resources"][-1][2] >= c.storage.LAUNCH, "publisher launch storage")
        if row["errors"]:
            return  # finally still stops and waits for the bridge
        require(not terminal(pid), "bridge lost before traffic")
        p = row["publish"] = _spawn("publish", label, owner, fd, approval)
        children.append(p)
        limit = p["start"]+20*NS
        while not terminal(p["pid"]):
            require(not terminal(pid), "bridge lost during traffic")
            deadline(limit)
            guard()
            if "active" not in row and now() >= p["start"]+NS:
                capture(folder, "publisher", "publish", p, m, spec, owner, row)
                capture(folder, "active", "bridge", b, m, spec, owner, row)
            time.sleep(.05)
        reap(p)
        require(p["status"] == 0 and "active" in row, "publisher failed")
        deadline(limit)
        capture(folder, "stop", "bridge", b, m, spec, owner, row)
        # A failed drain invalidates the arm. Still request orderly export.
        attempt(checkpoint, "drain")
        notify = watch(folder, spec["trace"])
        require(not terminal(pid), "early shutdown")
        row["sigint"] = send(b, signal.SIGINT)
        limit = row["sigint"]+15*NS
        guard()
        while not terminal(pid):
            deadline(limit)
            notifications(notify, pid, row["exports"])
            time.sleep(.005)
            guard()
        notifications(notify, pid, row["exports"])
        reap(b)
        deadline(limit)
        deadline(end)
    except BaseException as exc:
        row["errors"].append(repr(exc))
    finally:
        for child in reversed(children):
            try:
                cleanup(child)
            except BaseException as exc:
                row["errors"].append(repr(exc))
                if "waited" in child:
                    continue
                # Retry an interrupted cleanup without another TERM grace.
                # Reconfirm ownership before signalling an unreaped PID.
                stopped = attempt(terminal, child["pid"])
                if stopped is False:
                    stopped = attempt(send, child, signal.SIGKILL) is not None
                attempt(reap, child, 0 if stopped else os.WNOHANG)
        if notify is not None:
            attempt(os.close, notify)
        if fd is not None:
            raw = attempt(j.snapshot, fd, True)
            if raw is None:
                raw = attempt(j.snapshot, fd)
            if raw is not None:
                attempt(save, folder/"final.bin", raw)
            attempt(os.close, fd)
        attempt(guard, "teardown")
        save(folder/"native.json", row)
