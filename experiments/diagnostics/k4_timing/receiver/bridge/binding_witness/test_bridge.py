"""Disposable children and offline data only. Never invoke the pilot."""
from collections import Counter
from contextlib import redirect_stderr
from io import StringIO
import os
from pathlib import Path
import select
import signal
import struct
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from . import bridge_contract as c, bridge_journal as j, bridge_measure as measure
from . import bridge_pairs as cli, bridge_review as review, bridge_runtime as rt
from .bridge_contract import NS, canonical, elf, sha


def disposable(root, *, negative=False, cap=j.LIMIT):
    def cc(name, *args):
        subprocess.run(["/usr/bin/gcc", "-O2", "-Wl,-z,lazy", *args, "-o", root/name],
                       cwd=c.HERE, check=True, timeout=20, preexec_fn=lambda: elf.limits(True),
                       env=dict(elf.ENV, TMPDIR=str(root)))

    for name in ("caller", "other"):
        cc(name+".so", "-fPIC", "-shared", name+".c")
    cc("toy", "-DNEGATIVE" if negative else "-DPOSITIVE", "-no-pie", "-rdynamic", "-pthread",
       "toy.c", "-Wl,--no-as-needed", root/"caller.so", root/"other.so")
    exe, source = elf.inspect(root/"toy"), elf.inspect(root/"caller.so")
    elf.caller(source)
    config = c.header(root, exe["identity"], source["identity"], ["aa"*16])
    c.compile_observer(root, config, synthetic_limit=cap)
    observer = elf.inspect(root/c.OBSERVER.name)
    elf.require(not observer["now"] and not observer["plt"] and set(observer["audit"]) ==
                {"la_version", "la_objopen", "la_preinit", "la_symbind64", "la_objclose"}, "audit build")
    return {1: (exe, exe["exports"]), 2: (source, {})}


def toy(root, mode="", cap=j.LIMIT):
    fd = j.channel(cap)
    parent = os.getpid()
    argv = [str(root/"toy")]
    if mode == "wrong":
        (root/"wrong").write_bytes((root/"toy").read_bytes())
        (root/"wrong").chmod(0o700)
        argv = [str(root/"wrong")]
    if mode in ("repeat", "kill"):
        argv.append(mode)
    env = dict(elf.ENV)
    if mode != "missing":
        env["LD_AUDIT"] = str(root/c.OBSERVER.name)
    start = rt.now()
    pid = os.fork()
    if not pid:
        try:
            os.pwrite(fd, j.initial("aa"*16, parent, os.getpid(), cap, j.TOY), 0)
            os.dup2(fd, 3)
            os.set_inheritable(3, True)
            with open(os.devnull, "wb") as out:
                os.dup2(out.fileno(), 1)
            os.closerange(4, 1 << 20)
            elf.limits()
            os.execve(argv[0], argv, env)
        finally:
            os._exit(125)
    child = dict(pid=pid, start=start, signals=[])
    handle = os.pidfd_open(pid)
    try:
        if not select.select([handle], [], [], 5)[0]:
            rt.cleanup(child)
            raise TimeoutError
        rt.reap(child)
        return j.snapshot(fd, True), child, j.initial("aa"*16, parent, pid, cap, j.TOY)
    finally:
        os.close(handle)
        os.close(fd)


def split(raw):
    head = list(j.HEADER.unpack_from(raw))
    return head, [list(j.EVENT.unpack_from(raw, j.HEADER.size+i*j.EVENT.size)) for i in range(head[6])]


def encode(head, events, recount=True):
    head = head.copy()
    head[6] = len(events)
    if recount:
        counts = Counter(e[-1].rstrip(b"\0").decode() for e in events if e[1] == j.BIND)
        head[11:-1] = [counts[k] for k in c.SYMBOLS]
    return (j.HEADER.pack(*head) + b"".join(j.EVENT.pack(i, *e[1:]) for i, e in enumerate(events, 1))
            + bytes((head[4]-len(events))*j.EVENT.size))


class Observer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory(dir="/tmp")
        cls.addClassCleanup(tmp.cleanup)
        cls.root = Path(tmp.name)
        cls.objects = disposable(cls.root)
        cls.raw, cls.child, cls.header = toy(cls.root)

    def decode(self, raw):
        return j.decode(raw, self.child["start"], self.child["end"], self.header, self.objects)

    def test_concurrent_late(self):
        result = self.decode(self.raw)
        self.assertEqual(set(result["observed"]), elf.NAMES)
        self.assertGreater(result["first"]["zmq_msg_size"], result["quorum"])
        self.assertEqual(len({e[3] for e in split(self.raw)[1]}), 5)
        self.assertEqual(self.child["status"], 0)

    def test_omitted_wrong_exe_reexec_and_kill(self):
        for mode in ("missing", "wrong", "repeat", "kill"):
            with self.subTest(mode):
                raw, child, header = toy(self.root, mode)
                self.assertEqual(child["status"], 9 if mode == "kill" else 0)
                self.assertEqual(j.HEADER.unpack_from(raw)[5], {"repeat": 2, "kill": 1}.get(mode, 0))
                with self.assertRaises(ValueError):
                    j.decode(raw, child["start"], child["end"], header, self.objects)

    def test_wrong_provider_and_overflow(self):
        for wrong, cap, reason in ((True, j.LIMIT, "provider"), (False, 8, "overflow")):
            with tempfile.TemporaryDirectory(dir="/tmp") as name:
                root = Path(name)
                objects = disposable(root, negative=wrong, cap=cap)
                raw, child, header = toy(root, cap=cap)
                self.assertEqual(child["status"], 0)
                with self.assertRaisesRegex(ValueError, reason):
                    j.decode(raw, child["start"], child["end"], header, objects)

    def test_optional_activity_loss(self):
        h, events = split(self.raw)
        events = [e for e in events if not e[-1].startswith(b"zmq_msg_size")]
        self.assertIn("zmq_msg_size", self.decode(encode(h, events))["unresolved"])
        with self.assertRaisesRegex(ValueError, "activity loss"):
            self.decode(encode(h, events, False))

    def test_missing_mandatory(self):
        h, events = split(self.raw)
        with self.assertRaisesRegex(ValueError, "mandatory"):
            self.decode(encode(h, [e for e in events if not e[-1].startswith(b"zmq_poll")]))

    def test_duplicate_checked_before_reduction(self):
        h, events = split(self.raw)
        k = next(i for i, e in enumerate(events) if e[1] == j.BIND)
        events.insert(k, events[k].copy())
        self.assertEqual(max(self.decode(encode(h, events))["observed"].values()), 2)
        events[k+1][5] = 0
        with self.assertRaisesRegex(ValueError, "provider"):
            self.decode(encode(h, events))

    def test_caller_alias_process_index_symbol(self):
        for kind, field, value in ((j.OPEN, -1, b"/alias"), (j.BIND, 4, 1), (j.BIND, 6, 0),
                                   (j.BIND, 2, 0), (j.BIND, -1, b"zmq_unexpected"), (j.BIND, 8, 0)):
            h, events = split(self.raw)
            next(e for e in events if e[1] == kind)[field] = value
            with self.assertRaises(ValueError):
                self.decode(encode(h, events))

    def test_generation_loss_and_interrupt(self):
        for field in (1, 5, 7, 8, 9, 10):
            h, events = split(self.raw)
            h[field] = bytes(16) if field == 1 else h[field]+1
            with self.assertRaises(ValueError):
                self.decode(encode(h, events))
        for raw in (self.raw[:-1], self.raw[:144]+bytes(4)+self.raw[148:], self.raw[:-1]+b"x"):
            with self.assertRaises(ValueError):
                self.decode(raw)

    def test_prefix_terminal_and_wait(self):
        h, events = split(self.raw)
        prefix = encode(h, [e for e in events if e[1] != j.CLOSE])
        with self.assertRaisesRegex(ValueError, "terminal"):
            self.decode(prefix)
        end = self.child["end"]
        last = max(e[8] for e in events if e[1] != j.CLOSE)
        snaps = [(last, last, prefix), (last, last, prefix), (end, end, self.raw)]

        def check(child):
            j.reconcile(snaps, self.header, self.objects, True, child["start"], child, last)

        check(self.child)
        for key in ("status", "code", "waited"):
            with self.assertRaisesRegex(ValueError, "wait"):
                check(dict(self.child, **{key: 9}))
        snaps[1] = (last, last, encode(h, [e for e in events if e[1] not in (j.BIND, j.CLOSE)]))
        with self.assertRaisesRegex(ValueError, "continuity"):
            check(self.child)


class Contract(unittest.TestCase):
    def test_refused(self):
        with patch.object(rt, "_spawn") as spawn, patch.object(rt, "preflight") as preflight:
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                cli.main([])
            with self.assertRaisesRegex(ValueError, "release"):
                cli.main(["run", "--revision", "main", "--operation", "test",
                          "--build-sha256", "0", "--authorize", "yes"])
            spawn.assert_not_called()
            preflight.assert_not_called()

    def test_storage_and_limits(self):
        for phase, minimum in (("prelaunch", 13683266304), ("active", 11931423489),
                               ("teardown", 10000000000)):
            review.resource_check(phase, minimum, 64, c.ARM_BYTES, c.TOTAL_BYTES)
            with self.assertRaises(ValueError):
                review.resource_check(phase, minimum-1, 1, 0, 0)
        for limits in ((65, 0, 0), (1, c.ARM_BYTES+1, c.TOTAL_BYTES), (2, 0, c.TOTAL_BYTES+1)):
            with self.assertRaises(ValueError):
                review.resource_check("active", 1 << 34, *limits)
        with patch.object(rt.resource, "getrlimit", return_value=(1, 1)), self.assertRaises(ValueError):
            rt.limits()

    def test_timeout_and_reap(self):
        with patch.object(rt, "now", return_value=42), self.assertRaises(TimeoutError):
            rt.deadline(42)
        pid = os.fork()
        if not pid:
            signal.alarm(3)
            signal.pause()
            os._exit(1)
        child = dict(pid=pid, signals=[])
        rt.cleanup(child, grace=0)
        self.assertEqual(child["waited"], pid)
        self.assertIn(child["code"], (-9, -15))
        with self.assertRaises(ChildProcessError):
            os.waitpid(pid, os.WNOHANG)

    def test_refused_arm_preserves_evidence(self):
        for cancelled in (False, True):
            free = 1 << 34 if cancelled else c.storage.LAUNCH-1
            with tempfile.TemporaryDirectory(dir="/tmp") as name, patch.object(c, "X", Path(name)), \
                    patch.object(rt, "free", return_value=free), patch.object(rt, "check_ports"), \
                    patch.object(rt, "cancelled", cancelled), patch.object(rt, "_spawn") as spawn:
                rt.arm("1A", OWNER, "no release")
                spawn.assert_not_called()
                folder = Path(name)/"1A"
                row = review.load(folder/"native.json")
                self.assertIn("InterruptedError" if cancelled else "refusal", row["errors"][0])
                self.assertEqual(row["resources"][-1][1], "teardown")
                self.assertTrue((folder/"final.bin").exists())
                with self.assertRaises(FileExistsError):
                    rt.arm("1A", OWNER, "no release")

    def test_mapped_substitution(self):
        raw = make_maps("bridge", True)
        objects = c.identities(M, "bridge", True)
        review.maps(raw, objects)
        for alias in ("/tmp/wrong", str(c.SONAME), str(elf.TRANSPORT)+" (deleted)"):
            with self.assertRaises(ValueError):
                review.maps(raw.replace(str(elf.TRANSPORT), alias), objects)
        with self.assertRaises(ValueError):
            review.maps(raw, c.identities(M, "bridge", False))

    def test_wire(self):
        self.assertEqual([len(measure.WIRE), len(measure.KEYS)], [6450, 120])
        self.assertEqual(Counter(t % 5 if t != 25 else 25 for t, _ in measure.WIRE),
                         {1: 1500, 2: 150, 3: 600, 4: 3000, 25: 1200})
        self.assertEqual(measure.WIRE[-1], (23, 6*NS))
        self.assertEqual(measure.MARKERS[:2], [(50_000_000, 62), (100_000_000, 110)])

    def test_pairs(self):
        self.assertEqual(c.ORDER, "1A 1B 2B 2A 3A 3B 4B 4A 5A 5B 6B 6A".split())
        for role in ("bridge", "publish"):
            configs = [c.spec(M, label)[role] for label in c.ORDER]
            for field in ("GZ_PARTITION", "ROS_DOMAIN_ID", "GZ_DISCOVERY_MSG_PORT"):
                self.assertEqual(len({s["env"][field] for s in configs}), 12)
            for s, label in zip(configs, c.ORDER):
                env = s["env"]
                self.assertEqual("LD_AUDIT" in env, role == "bridge" and label.endswith("B"))
                self.assertFalse({"LD_BIND_NOW", "K4_TEST_INJECT", "SERVICE_CONTROL", "LD_DEBUG"} & env.keys())
                for key in ("GZ_PARTITION", "ROS_DOMAIN_ID", "GZ_DISCOVERY_MSG_PORT",
                            "GZ_DISCOVERY_SRV_PORT", "HOME", "ROS_LOG_DIR", "ROS_HOME", "LD_AUDIT",
                            "K4_TRACE_DIR", "SERVICE_DIR"):
                    env.pop(key, None)
                if role == "publish":
                    s["argv"].pop(1)
                self.assertEqual(s, configs[0])


def setUpModule():
    global M, OWNER
    M = c.static(c.si.revision(), "12"*16)
    M["observer"] = dict(path=str(c.OBSERVER.absolute()), identity=[1, 999, 100, 1])
    OWNER = dict(parent=21, affinity=[0], manifest=M)


def make_maps(role, enabled):
    lines = []
    for obj in c.identities(M, role, enabled):
        dev, ino = obj["identity"][:2]
        lines.append(f"1000-2000 r-xp 00000000 {os.major(dev):x}:{os.minor(dev):x} {ino} {obj['path']}\n")
    return "".join(lines)


def write_journals(folder, spec, start):
    h = j.initial(spec["token"], 21, 22)
    blank = h+bytes(j.LIMIT*j.EVENT.size)
    if "LD_AUDIT" not in spec["bridge"]["env"]:
        for name in ("before", "drain", "final"):
            rt.save(folder/(name+".bin"), blank)
        return
    head, events = split(blank)
    head[5] = 1
    head[10] = 2
    objects = j.expected(M)

    def record(kind, src=0, symbol="", t=0):
        obj = objects[src][0] if kind == j.OPEN else {}
        events.append([0, kind, 22, 22, src, int(bool(symbol)), objects[1][1].get(symbol, 0), 0,
                       start+t+len(events), *obj.get("identity", [0]*4), obj.get("path", symbol).encode()])

    record(j.ACTIVATE)
    record(j.OPEN, 1)
    record(j.OPEN, 2)
    record(j.PREINIT, 1)
    rt.save(folder/"before.bin", encode(head, events))
    for symbol in elf.MANDATORY:
        record(j.BIND, 2, symbol, NS+1000)
    rt.save(folder/"drain.bin", encode(head, events))
    for i in (1, 2):
        record(j.CLOSE, i, t=9*NS)
    rt.save(folder/"final.bin", encode(head, events))


def fixture(folder, label):
    folder.mkdir()
    spec = c.spec(M, label)
    rt.save(folder/"spec.json", spec)
    start = (c.ORDER.index(label)+1)*20*NS
    stop = start+9*NS
    tick = start+1_600_000_000
    threads = {"22": "main", "23": "ZMQbg/IO/0", "24": "reader", "25": "worker"}
    bridge = dict(pid=22, waited=22, start=start, end=stop+NS, cpu_us=900000, system_us=100000,
                  user_us=800000, status=0, code=0, signals=[[stop, 2]])
    pub = dict(bridge, pid=26, waited=26, start=start+NS, end=stop-100, signals=[])
    row = dict(bridge=bridge, publish=pub, sigint=stop, startup=start+1,
               before_begin=start+3, before=start+4, drain_begin=stop-20,
               drain=stop-10, errors=[], resources=[[t, phase, 1 << 34, n, 0, 0] for t, phase, n in (
                   (start, "prelaunch", 0), (start+5, "active", 4), (tick, "active", 6),
                   (stop, "active", 4), (stop+NS, "teardown", 0))],
               exports=[dict(name=n, mask=v, seen=stop+500, tasks=[]) for n, v in measure.export_order(22)])
    for tag, t in (("ready", start+3), ("active", tick+NS), ("publisher", start+2*NS), ("stop", stop-30)):
        role = "publish" if tag == "publisher" else "bridge"
        pid = row[role]["pid"]
        row[tag] = dict(spec[role], parent=21, pid=pid, exe=spec[role]["argv"][0], birth=pid,
                        threads=threads if pid == 22 else {"26": "publish"}, children=[],
                        affinity=[0], policy=0, nice=0, at=t)
        rt.save(folder/(tag+".maps"), make_maps(role, label.endswith("B")).encode())
    log = ""
    for arg in M["argv"][1:]:
        topic, types = arg.split("@", 1)
        ros, gz = types.replace("[", "@").split("@")
        log += f"Creating GZ->ROS Bridge: [{topic} ({gz}) -> {topic} ({ros})] (Lazy 0)\n"
        if "@" in types:
            log += f"Creating ROS->GZ Bridge: [{topic} ({ros}) -> {topic} ({gz})] (Lazy 0)\n"
    row.update(ready_hash=sha(log.encode()), ready_size=len(log))
    log += "signal_handler(SIGINT/SIGTERM)\n"
    (folder/"roslogs").mkdir()
    (folder/"bridge.log").write_text(log)
    (folder/"roslogs/parameter_bridge_22_123.log").write_text(log)
    rt.save(folder/"native.json", row)
    write_journals(folder, spec, start)
    trace = folder/spec["trace"]
    service = folder/"service"
    trace.mkdir()
    service.mkdir()
    with (service/"callbacks.bin").open("wb") as cb, (folder/"emissions.csv").open("w") as out, \
            (trace/"receiver-22.csv").open("w") as rx:
        print("stamp_ns,E,returned,count", file=out)
        print("stage,stamp_ns,lo_ns,hi_ns,tid,batch", file=rx)
        taps = []
        for i, (topic, stamp) in enumerate(measure.WIRE, 1):
            t = tick+(stamp//10_000_000-1)*10_500_000+i*1000
            cb.write(struct.pack("<5qii", stamp, t+10, t+30, i*10, i*10+5, 24, topic))
            if topic == 23:
                print(f"{stamp},{t},{t+1},{i}", file=out)
                taps.append((stamp, t))
                print(f"R,{stamp},{t+2},{t+5},23,{len(taps)}", file=rx)
                print(f"D,{stamp},{t+4},{t+4},24,0", file=rx)
        print("F,240,0,6330,22,0", file=rx)
    (folder/"publish.log").write_text(f"120 blocks 6450 messages {t+100}\n")
    for n, stage in enumerate("PB"):
        with (trace/f"pose-{stage}-22.csv").open("w") as f:
            print(f"H,{trace.name},pose,{stage},22", file=f)
            for u in (start, stop+10+n*10):
                print(f"C,{u},{u+1000},{u+1}", file=f)
            for i, (key, t) in enumerate(taps):
                print(f"E,{i},{key},{t+15-n}", file=f)
            print("F,120,0,0", file=f)
    with (service/"samples.bin").open("wb") as f:
        for i in range(650):
            t = tick+10000+i*10_100_000
            f.write(struct.pack("<5qii", t, t+20, i*1000, i*20, i+1, 24, 82))
    (service/"footer").write_text("pid 22\ncallbacks 6450 6450 0\nsamples 650 0\nsampler 25 10000\n"+
                                  "".join("topic "+a.split("@")[0]+"\n" for a in M["argv"][1:]))
    (service/"boundary").write_text(f"pid 22\ncutoff {stop}\npending 0\ndrained {stop+1}\njoined {stop+2}\n"
                                    "R 120 120\nD 120 120\nO 6330 6330\nC 6450 6450\nS 650 650\n")


class Release(unittest.TestCase):
    """Real channel and arm control flow with synthetic children and observations."""

    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory(dir="/tmp")))
        self.source = self.root/"source"
        self.source.mkdir()
        self.start = 40*NS
        write_journals(self.source, c.spec(M, "1B"), self.start)
        self.blank = j.initial(c.spec(M, "1B")["token"], 21, 22)+bytes(j.LIMIT*j.EVENT.size)
        self.before = (self.source/"before.bin").read_bytes()
        self.drain = (self.source/"drain.bin").read_bytes()

    def simulate(self, label, before, drain=None, fail_term=False):
        root = self.root/"operation"
        root.mkdir()
        roles, signals, waits = [], [], []
        spec = c.spec(M, label)
        finished = set()
        clock = self.start+10

        def dispatch(role, label, owner, fd, approval):
            nonlocal clock
            roles.append(role)
            if role == "bridge":
                (root/label/"bridge.log").touch()
                os.pwrite(fd, before, 0)
                return dict(pid=22, start=self.start, signals=[])
            start = clock
            clock += 2*NS
            os.pwrite(fd, drain if drain is not None else before, 0)
            return dict(pid=26, start=start, signals=[])

        def capture(folder, tag, role, child, m, spec, owner, row):
            row[tag] = dict(at=rt.now())
            if tag == "active":
                finished.add(26)

        def kill(pid, sig):
            signals.append(sig)
            if fail_term and sig == signal.SIGTERM:
                raise OSError("secondary TERM failure")
            finished.add(pid)

        def wait4(pid, options):
            waits.append(pid)
            return pid, 0, rt.resource.struct_rusage((0.1, 0.1)+(0,)*14)

        with patch.object(c, "X", root), patch.object(rt, "_spawn", dispatch), \
                patch.object(rt.os, "readlink", return_value=spec["bridge"]["argv"][0]), \
                patch.object(rt, "now", lambda: clock), \
                patch.object(rt, "terminal", finished.__contains__), patch.object(rt, "capture", capture), \
                patch.object(rt.os, "kill", kill), patch.object(rt.os, "wait4", wait4), \
                patch.object(rt, "tasks", return_value=[22]), patch.object(rt, "check_ports"), \
                patch.object(rt, "free", return_value=1 << 34), patch.object(rt.time, "sleep"), \
                patch.object(rt, "watch", side_effect=lambda *_: os.open(os.devnull, os.O_RDONLY)), \
                patch.object(rt, "notifications"), patch.object(review, "routes", return_value=True):
            rt.arm(label, OWNER, "synthetic")
        folder = root/label
        row = review.load(folder/"native.json")
        self.assertEqual((folder/"before.bin").read_bytes(), before)
        self.assertTrue((folder/"final.bin").exists())
        self.assertEqual(row["resources"][-1][1], "teardown")
        self.assertEqual(waits, [26, 22] if "publish" in roles else [22])
        self.assertEqual(row["bridge"]["waited"], 22)
        return roles, signals, row["errors"]

    def blocked(self, before, reason, label="1B"):
        roles, signals, errors = self.simulate(label, before)
        self.assertEqual(roles, ["bridge"])
        self.assertEqual(signals, [signal.SIGTERM])
        self.assertIn(reason, errors[0])

    def test_missing_activation(self):
        self.blocked(self.blank, "missing activation")

    def test_unexpected_baseline_activation(self):
        self.blocked(self.before, "baseline activation", "1A")

    def test_wrong_object(self):
        h, events = split(self.before)
        events[2][9] += 1
        self.blocked(encode(h, events), "object identity")

    def test_wrong_provider(self):
        h, events = split(self.drain)
        events[4][5] = 0
        events[4][8] = self.start+5
        self.blocked(encode(h, events[:5]), "provider")

    def test_missing_preinit(self):
        h, events = split(self.before)
        self.blocked(encode(h, events[:-1]), "missing preinit")

    def test_activity_without_record(self):
        h, events = split(self.drain)
        self.blocked(encode(h, events[:4], False), "activity loss")

    def test_inconclusive_live_copy(self):
        h, events = split(self.before)
        h[9] = 1
        self.blocked(encode(h, events), "active")

    def test_valid_baseline(self):
        raw = j.initial(c.spec(M, "1A")["token"], 21, 22)+bytes(j.LIMIT*j.EVENT.size)
        self.assertEqual(self.simulate("1A", raw), (["bridge", "publish"], [signal.SIGINT], []))

    def test_lazy_quorum(self):
        self.assertEqual(self.simulate("1B", self.before, self.drain),
                         (["bridge", "publish"], [signal.SIGINT], []))

    def test_missing_drain_quorum_still_exports(self):
        roles, signals, errors = self.simulate("1B", self.before)
        self.assertEqual((roles, signals), (["bridge", "publish"], [signal.SIGINT]))
        self.assertIn("drain: missing mandatory", errors[0])

    def test_interrupted_validation_and_cleanup_failure(self):
        with patch.object(j, "checkpoints", side_effect=KeyboardInterrupt("validation")):
            roles, signals, errors = self.simulate("1B", self.before, fail_term=True)
        self.assertEqual(roles, ["bridge"])
        self.assertEqual(signals, [signal.SIGTERM, signal.SIGKILL])
        self.assertEqual(errors, ["KeyboardInterrupt('validation')", "OSError('secondary TERM failure')"])


def retrospective(folder):
    (folder/"drain.bin").write_bytes((folder/"before.bin").read_bytes())


def shutdown_only(folder):
    for name in ("drain.bin", "final.bin"):
        path = folder/name
        h, events = split(path.read_bytes())
        sock = next(e for e in events if e[-1].startswith(b"zmq_socket"))
        events.remove(sock)
        if name == "final.bin":
            close = next(i for i, e in enumerate(events) if e[1] == j.CLOSE)
            sock[8] = events[close][8]-1
            events.insert(close, sock)
        path.write_bytes(encode(h, events))


def edit_calls(folder, *, previous_exit=None, cpu_jump=0, gap_jump=0):
    path = folder/"service/callbacks.bin"
    calls = [list(r) for r in measure.callbacks(folder)]
    k = next(i for i, r in enumerate(calls) if r[-1] == 23)
    if previous_exit is not None:
        calls[k-1][2] = calls[k][1]+previous_exit
    calls[k][3] += gap_jump
    calls[k][4] += gap_jump+cpu_jump
    for r in calls[k+1:]:
        r[3] += gap_jump+cpu_jump
        r[4] += gap_jump+cpu_jump
    path.write_bytes(b"".join(struct.pack("<5qii", *r) for r in calls))


def contradictory_batch(root):
    changes = {"1B": retrospective, "2B": shutdown_only,
               "3B": lambda f: edit_calls(f, previous_exit=-1),
               "4B": lambda f: edit_calls(f, cpu_jump=100_000_000)}
    rt.save(root/"operation.json", OWNER)
    for label in c.ORDER:
        folder = root/label
        fixture(folder, label)
        if label in changes:
            changes[label](folder)
    reports = {k: review.assess(root/k, k, M, OWNER) for k in c.ORDER}
    receipt = dict(inventory=review.inventory(root), reports=reports, error=None)
    rt.save(root/"receipt.json", receipt)
    return reports, sha(canonical(receipt))


class Evidence(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.arm = self.root/"1B"
        fixture(self.arm, "1B")

    def assess(self):
        return review.assess(self.arm, "1B", M, OWNER)

    def test_entire_pilot_and_external_receipt(self):
        rt.save(self.root/"operation.json", OWNER)
        reports = {}
        for label in c.ORDER:
            folder = self.root/label
            if label != "1B":
                fixture(folder, label)
            report = reports[label] = review.assess(folder, label, M, OWNER)
            self.assertEqual(report["findings"], {})
        receipt = dict(inventory=review.inventory(self.root), reports=reports, error=None)
        path = self.root/"receipt.json"
        rt.save(path, receipt)
        digest = sha(canonical(receipt))
        with self.assertRaisesRegex(ValueError, "external"):
            review.verify(self.root, M, "0"*64)
        result = review.verify(self.root, M, digest)
        self.assertTrue(result["complete"])
        self.assertEqual(result["paired"]["rd_lower.max"]["differences"], [0]*6)
        self.assertEqual(result["arms"]["1B"]["metrics"]["rd_upper"]["max"], 2)
        self.assertTrue(result["arms"]["1B"]["witness"]["after_release"])
        reports["1A"]["metrics"]["cpu"] += 1
        path.write_bytes(canonical(receipt))
        with self.assertRaisesRegex(ValueError, "contradictory"):
            review.verify(self.root, M, sha(canonical(receipt)))
        (self.arm/"final.bin").write_bytes(b"")
        with self.assertRaisesRegex(ValueError, "disagreement"):
            review.verify(self.root, M, sha(canonical(receipt)))

    def test_recomputed_contradictory_batch(self):
        with tempfile.TemporaryDirectory(dir="/tmp") as name:
            root = Path(name)
            reports, digest = contradictory_batch(root)
            with self.assertRaisesRegex(ValueError, "continued after failure"):
                review.verify(root, M, digest)
            self.assertEqual([k for k, v in reports.items() if v["findings"]],
                             ["1B", "2B", "3B", "4B"])
            for label, category, reason in (("1B", "binding", "retrospective"),
                                            ("2B", "binding", "drain: missing mandatory"),
                                            ("3B", "timing", "reader D"),
                                            ("4B", "timing", "callback thread CPU")):
                findings = reports[label]["findings"]
                self.assertEqual(set(findings), {category})
                self.assertIn(reason, findings[category])

    def test_missing_and_reversed_checkpoints(self):
        path = self.arm/"native.json"
        row = review.load(path)
        path.write_bytes(canonical(dict(row, drain_begin=row["drain"]+1)))
        self.assertEqual(set(self.assess()["findings"]), {"teardown", "binding"})
        path.write_bytes(canonical(row))
        (self.arm/"drain.bin").unlink()
        self.assertEqual(set(self.assess()["findings"]), {"verification", "binding"})

    def test_shutdown_only(self):
        shutdown_only(self.arm)
        self.assertIn("drain: missing mandatory ['zmq_socket']", self.assess()["findings"]["binding"])

    def test_missing_drain_and_bad_shutdown_provider(self):
        shutdown_only(self.arm)
        path = self.arm/"final.bin"
        h, events = split(path.read_bytes())
        events[-3][5] = 0
        path.write_bytes(encode(h, events))
        reason = self.assess()["findings"]["binding"]
        self.assertIn("drain: missing mandatory", reason)
        self.assertIn("provider", reason)

    def test_retrospective_mandatory(self):
        retrospective(self.arm)
        reason = self.assess()["findings"]["binding"]
        self.assertIn("drain: missing mandatory", reason)
        self.assertIn("final: retrospective record", reason)

    def test_late_optional_and_capture_uncertainty(self):
        path = self.arm/"final.bin"
        h, events = split(path.read_bytes())
        begin = review.load(self.arm/"native.json")["drain_begin"]
        late = events[-3].copy()
        late[-1] = b"zmq_close"
        late[6] = j.expected(M)[1][1]["zmq_close"]
        events.insert(-2, late)
        for t in (begin, begin+1, events[-2][8]-1, begin-1):
            late[8] = t
            path.write_bytes(encode(h, events))
            report = self.assess()
            if t < begin:
                self.assertIn("retrospective", report["findings"]["binding"])
            else:
                self.assertEqual(report["findings"], {})
                self.assertEqual(len(report["witness"]["unresolved"]), 15)

    def test_concurrent_reservations_and_thread_regression(self):
        for tid in (24, 22):
            for name in ("drain.bin", "final.bin"):
                path = self.arm/name
                h, events = split(path.read_bytes())
                events[5][3] = tid
                events[5][8] = events[4][8]-1
                path.write_bytes(encode(h, events))
            findings = self.assess()["findings"]
            if tid == 24:
                self.assertEqual(findings, {})
            else:
                self.assertIn("thread time", findings["binding"])

    def test_new_records_across_first_copy(self):
        begin = review.load(self.arm/"native.json")["before_begin"]
        for t in (begin, begin-1):
            for name in ("drain.bin", "final.bin"):
                path = self.arm/name
                h, events = split(path.read_bytes())
                events[4][3], events[4][8] = 24, t
                path.write_bytes(encode(h, events))
            findings = self.assess()["findings"]
            if t == begin:
                self.assertEqual(findings, {})
            else:
                self.assertIn("drain: retrospective", findings["binding"])

    def test_repeated_definition_after_drain(self):
        path = self.arm/"final.bin"
        h, events = split(path.read_bytes())
        late = events[4].copy()
        late[8] = events[-2][8]-1
        events.insert(-2, late)
        path.write_bytes(encode(h, events))
        self.assertEqual(self.assess()["witness"]["observed"]["zmq_ctx_new"], 2)
        late[5] = 0
        path.write_bytes(encode(h, events))
        self.assertIn("provider", self.assess()["findings"]["binding"])

    def test_reader_inclusive_boundaries(self):
        edit_calls(self.arm, previous_exit=-6)
        self.assertEqual(self.assess()["findings"], {})
        edit_calls(self.arm, previous_exit=-5)
        self.assertIn("reader D", self.assess()["findings"]["timing"])
        edit_calls(self.arm, previous_exit=0)
        path = next(self.arm.glob("*/receiver-22.csv"))
        rows = path.read_text().splitlines()
        fields = rows[2].split(",")
        fields[2] = fields[3] = str(int(fields[2])+6)
        rows[2] = ",".join(fields)
        path.write_text("\n".join(rows)+"\n")
        self.assertEqual(self.assess()["findings"], {})

    def test_callback_cpu_boundary(self):
        # 20 ns bracket permits 24 ns including clock uncertainty.
        edit_calls(self.arm, cpu_jump=19)
        self.assertEqual(self.assess()["metrics"]["initial_callback_cpu"], 24)
        edit_calls(self.arm, cpu_jump=1)
        self.assertIn("callback thread CPU", self.assess()["findings"]["timing"])

    def test_between_callback_cpu_boundary(self):
        # Previous entry to this exit spans 1020 ns. The gap itself is
        # only 980 ns and excludes both outer clock reads.
        edit_calls(self.arm, gap_jump=1010)
        self.assertEqual(self.assess()["findings"], {})
        edit_calls(self.arm, gap_jump=1)
        self.assertIn("callback thread CPU", self.assess()["findings"]["timing"])

    def test_gross_cpu_jump(self):
        edit_calls(self.arm, cpu_jump=100_000_000)
        self.assertIn("callback thread CPU", self.assess()["findings"]["timing"])

    def test_bad_output(self):
        (self.arm/"extra").touch()
        self.assertIn("verification", self.assess()["findings"])

    def test_impossible_first_receive(self):
        for name in ("drain.bin", "final.bin"):
            path = self.arm/name
            h, events = split(path.read_bytes())
            recv = next(e for e in events if e[-1].startswith(b"zmq_msg_recv"))
            recv[8] += NS
            path.write_bytes(encode(h, events))
        report = self.assess()
        self.assertIn("after receiver D", report["findings"]["binding"])
        self.assertEqual(report["provider"], "unverified")

    def test_wait_birth_and_maps(self):
        path = self.arm/"native.json"
        row = review.load(path)
        row["active"]["birth"] += 1
        row["publish"]["waited"] += 1
        path.write_bytes(canonical(row))
        self.assertEqual(set(self.assess()["findings"]), {"identity", "teardown"})
        with self.assertRaises(ValueError):
            review.maps(make_maps("bridge", True)*2, c.identities(M, "bridge", True))

    def test_timing_export_and_coverage(self):
        path = self.arm/"native.json"
        row = review.load(path)
        row["bridge"].update(cpu_us=1, user_us=0, system_us=1)
        path.write_bytes(canonical(row))
        self.assertIn("thread accounting", self.assess()["findings"]["timing"])
        row["exports"][3]["tasks"] = [25]
        path.write_bytes(canonical(row))
        self.assertIn("sampler", self.assess()["findings"]["instrumentation"])

    def test_publish_bounds(self):
        path = self.arm/"emissions.csv"
        lines = path.read_text().splitlines()
        fields = lines[1].split(",")
        fields[1] = "1"
        lines[1] = ",".join(fields)
        path.write_text("\n".join(lines)+"\n")
        findings = self.assess()["findings"]
        self.assertIn("communication", findings)
        self.assertIn("timing", findings)
        self.assertNotIn("instrumentation", findings)

    def test_invalid_emission_and_join(self):
        for path in (self.arm/"emissions.csv", next(self.arm.glob("*/pose-B-*.csv")),
                     next(self.arm.glob("*/receiver-*.csv")), self.arm/"service/footer",
                     self.arm/"service/boundary", self.arm/"service/callbacks.bin",
                     self.arm/"service/samples.bin"):
            raw = path.read_bytes()
            path.write_bytes(raw[:-6])
            self.assertIn("timing", self.assess()["findings"], path)
            path.write_bytes(raw)
        path = self.arm/"service/callbacks.bin"
        raw = bytearray(path.read_bytes())
        for offset in (0, 8, 24, 40):
            tmp = raw.copy()
            struct.pack_into("<q", tmp, offset, -1)
            path.write_bytes(tmp)
            self.assertIn("timing", self.assess()["findings"])

    def test_incomplete_arm(self):
        (self.arm/"native.json").write_bytes(canonical(dict(errors=["timeout"])))
        result = self.assess()
        self.assertIn("supervision", result["findings"])
        self.assertIn("teardown", result["findings"])
        self.assertIn("binding", result["findings"])


if __name__ == "__main__":
    unittest.main()
