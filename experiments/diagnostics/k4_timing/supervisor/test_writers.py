"""Offline writer audit. No host process reads, Popen, ROS context or acquisition plan."""
from copy import deepcopy
import hashlib
from io import BytesIO
from itertools import count
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from storage import LAUNCH
from supervise import DiagnosticRuntime, supervise
from publishers import BEFORE_EXPLORE
from writers import (Writers, _Audit, SIM, POSE, CLOCK, CLOCK_ROUTE, POSE_ROUTE,
                     contract, launch_flags)
from experiments.diagnostics.k4_timing.supervisor.writer_proc import (
    Difference, Linux, MAX_BINDING_SOURCES, MAX_LINE, REQUIRED, bindings)

PIDS = {SIM: 11, POSE: 12, CLOCK: 13}
LEADER = 10
SECRET = "never-copy-this"
WORLD = Path.cwd() / "worlds/gen/room_74.sdf"


def fingerprint(path):
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    return dict(path=str(path), sha256=digest, build_id=digest[:40])


def fixture(root):
    def obj(name):
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(name)
        return fingerprint(path)

    server = dict(core=obj("overlay/libgz-sim8.so.8"),
                  plugin=obj("overlay/libgz-sim8-pose-publisher-system.so.8"),
                  probe=obj("overlay/libk4_timing.so"))
    shared = dict(exe=obj("build/passive/lib/ros_gz_bridge/parameter_bridge"),
                  resolved=dict(probe=server["probe"], bridge=obj("build/libros_gz_bridge.so")))
    for name in ("libgz-transport13", "libgz-msgs10", "libzmq"):
        shared["resolved"][name] = obj(name + ".so.13")
    clock = dict(exe=obj("stock/parameter_bridge"),
                 resolved=dict(probe=server["probe"], bridge=obj("overlay/libros_gz_bridge.so")))
    loader = dict(server_plugin_check=server, shared=shared, clock=clock)
    pair = deepcopy(dict(passive=shared["exe"], bridge=shared["resolved"]["bridge"]))
    pose = [shared["exe"]["path"], POSE_ROUTE, *[f"/fixture_{n}@type" for n in range(25)]]
    spec = dict(sim_exe=obj("ruby"), loader=loader, passive_pair=pair, bridge_after_exec=pose)
    run = "b3test_writer_fixture"
    evidence, trace = root / (run + "_evidence"), root / "traces" / run
    evidence.mkdir()
    trace.mkdir(parents=True)
    env = dict(GZ_PARTITION=run, K4_TRACE_DIR=str(trace), LD_LIBRARY_PATH=str(root / "overlay"),
               GZ_SIM_INSTALL_PREFIX=str(evidence / "prefix"),
               GZ_SIM_SYSTEM_PLUGIN_PATH=str(root / "overlay"), ROS_LOG_DIR=str(evidence / "roslogs/sim"))
    prefix = dict(LD_LIBRARY_PATH=str(root / "build") + ":" + env["LD_LIBRARY_PATH"],
                  SERVICE_DIR=str(evidence / "service"), LD_DEBUG="bindings",
                  LD_DEBUG_OUTPUT=str(evidence / "bindings"))
    sim = ["ros2", "launch", "nsk_swarm", "swarm_sim.launch.py", "headless:=true",
           "nav_robots:=[4]", "truth_odom_robots:=[4]", "seed:=0", f"world_path:={WORLD}",
           "world_name:=room_74", "--noninteractive", *launch_flags(prefix,
           Path.cwd() / "experiments/diagnostics/k4_timing/exec_pose.sh", root / "build/passive")]
    return dict(run=run, review_only=True, evidence=str(evidence), trace=str(trace),
                bag=str(root / "bag"), writers=spec, registered_window_sim_s=1200, grace_s=5,
                commands=dict(sim=sim, record=["bash", "experiments/slam/record_run.sh"]),
                role_env=dict(sim=env, record=dict(EXPLORER="4", RUN=run)),
                topics_before_explore=sorted(BEFORE_EXPLORE),
                later=["/robot_4/map", "/robot_4/map_metadata"])


def stat_line(pid, parent=LEADER, ticks=100, state="S"):
    return f"{pid} (a ) name) {state} {parent}" + " 0" * 17 + f" {ticks} 0\n"


def mapping(path):
    st = path.stat()
    dev = f"{os.major(st.st_dev):x}:{os.minor(st.st_dev):x}"
    return f"1-2 r-xp 0 {dev} {st.st_ino} {path}\n"


class Tree(Linux):
    def __init__(self, root, plan):
        self.root = root / "proc"
        self.hashes = 0
        self.leader = self.process(LEADER)
        objects, argv, env = contract(plan)
        argv[CLOCK].append("/tmp/launch_params_0123")
        for role, pid in [("launch", LEADER), *PIDS.items()]:
            proc = self.process(pid)
            task = proc / "task" / str(pid)
            task.mkdir(parents=True)
            (task / "comm").write_text("worker\n")
            (proc / "fd").mkdir()
            (proc / "fdinfo").mkdir()
            (proc / "stat").write_text(stat_line(pid, 1 if pid == LEADER else LEADER))
            values = dict(env.get(role, env[SIM]), NSK_RUN_OWNER=SECRET,
                          NSK_RUN_ROLE="sim", UNRELATED=SECRET)
            (proc / "environ").write_bytes(b"".join(f"{k}={v}\0".encode() for k, v in values.items()))
            if role == "launch":
                self.child_list = task / "children"
                self.child_list.write_text("11 12 13")
                continue
            (proc / "exe").symlink_to(objects[role]["exe"]["path"])
            (proc / "cmdline").write_bytes(("\0".join(argv[role]) + "\0").encode())
            (proc / "maps").write_text("".join(mapping(Path(o["path"])) for o in objects[role].values()))
            for fd in ("1", "2"):
                pipe = f"pipe:[{pid}{fd}]"
                (proc / "fd" / fd).symlink_to(pipe)
                (proc / "fdinfo" / fd).write_text("flags: 01")
                (self.leader / "fdinfo" / f"{pid}{fd}").write_text("flags: 00")
                (self.leader / "fd" / f"{pid}{fd}").symlink_to(pipe)
        self.pose = self.process(PIDS[POSE])
        io = self.pose / "task/14"
        io.mkdir()
        (io / "comm").write_text("ZMQbg/IO/0\n")
        self.partial = Path(plan["trace"]) / "receiver-12.csv.partial"
        self.partial.touch()
        (self.pose / "fd/3").symlink_to(self.partial)
        (self.pose / "fdinfo/3").write_text("flags:\t0100001\n")
        self.log = Path(plan["evidence"]) / "bindings.12"
        transport = objects[POSE]["libgz-transport13"]["path"]
        self.log.write_text("".join(
            f"  12:\tbinding file {transport} [0] to {argv[POSE][0]} [0]: "
            f"normal symbol `{symbol}'\n" for symbol in sorted(REQUIRED)))

    def fingerprint(self, path):
        self.hashes += 1
        return fingerprint(path)


class Offline(DiagnosticRuntime):
    def __init__(self, root):
        super().__init__()
        self.token = SECRET
        self.lock_root = root
        self.active = True
        self.stopped = []

    def validate(self, plan):
        if not plan["review_only"]:
            raise AssertionError("fixture plan only")

    def read_free(self, directory):
        return LAUNCH

    def conflicts(self):
        return {}

    def members(self, role):
        return [SimpleNamespace(pid=p) for p in (10, 11, 12, 13)] if self.active else []

    def dispatch(self, role, argv, logfile, extra):
        if role != SIM:
            raise AssertionError("recorder must remain gated")
        logfile.write_text("[truth_odom_tf_robot_4]: truth odometry for robot_4: anchor A = (0, 0, 0 deg)\n"
                           "[truth_odom_tf_robot_4]: first transform: x=0 y=0 yaw=0 deg\n" +
                           "".join(f"[spawn_robot_{i}]: Entity creation successful\n" for i in range(5)))
        self.children[SIM] = self.handle(argv)
        return self.children[SIM]

    def handle(self, argv):
        return SimpleNamespace(pid=LEADER, args=argv, poll=lambda: None if self.active else 0)

    def stop(self, role, flush=None):
        self.stopped.append(role)
        self.active = False
        raise ValueError("secondary stop failure")


class BindingTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.lib = Path(tmp.name).resolve() / "libgz-transport13.so.d/libgz-transport13.so.13.6.0"
        self.lib.parent.mkdir()
        self.lib.touch()
        self.base = b"".join(self.line(symbol) for symbol in sorted(REQUIRED))
        self.other = self.line("read", source="other", target="libc")

    def line(self, symbol="zmq_poll", pid=12, source=None, target="bridge"):
        return (f"  {pid}:\tbinding file {source or self.lib} [0] to {target} [0]: "
                f"normal symbol `{symbol}'\n").encode()

    def parse(self, extra):
        return bindings(BytesIO(self.base + extra), 12, self.lib, "bridge")

    def test_unrelated_records(self):
        source = self.lib.with_name("other.so")
        source.touch()
        self.assertFalse(source.samefile(self.lib))
        other = (self.other + b"  12:\tcalling init: " + bytes(self.lib) + b"\n"
                 + b"  12:\ttrying file=/tmp/bindings/libgz-transport13.so.notes\n"
                 + self.line("zmq_send", source=source, target=self.lib)
                 + self.line("zmq_send", source=source, pid=13, target="other")
                 + self.line("read", target="libc")[:-1] + b" [GLIBC_2.2.5]\n"
                 + self.line("_ZTVN10__cxxabiv1E", target="libstdc++")
                 + b"\xff loader text\n")
        self.assertEqual(self.parse(other), sorted(REQUIRED))

    def test_duplicate_identity_after_quorum(self):
        alias = self.lib.with_name("libgz-transport13.so.13")
        alias.symlink_to(self.lib.name)
        self.assertEqual(self.parse(self.line(source=alias)), sorted(REQUIRED))
        via_link = self.base.replace(bytes(self.lib), bytes(alias))
        self.assertEqual(bindings(BytesIO(via_link), 12, self.lib, "bridge"), sorted(REQUIRED))
        alternate = self.lib.with_suffix(".14")
        alternate.touch()
        for field, line in (("binding PID", self.line(pid=13)),
                            ("Transport object", self.line(source=alternate)),
                            ("ZeroMQ provider", self.line(target="different"))):
            with self.subTest(field=field):
                with self.assertRaisesRegex(Difference, field):
                    self.parse(line)
                with self.assertRaisesRegex(Difference, "Transport binding"):
                    self.parse(self.other[:-1] + line)

    def test_unapproved_aliases(self):
        symbolic = self.lib.with_name("other.so")
        symbolic.symlink_to(self.lib)
        hard = self.lib.with_name("hard.so")
        hard.hardlink_to(self.lib)
        lookalike = self.lib.with_name("libgz-transport13.so.alias")
        lookalike.symlink_to(self.lib.name)
        for alias in (symbolic, hard, lookalike):
            with self.subTest(alias=alias.name):
                self.assertTrue(alias.samefile(self.lib))
                for field, change in (("binding PID", dict(pid=13)),
                                      ("ZeroMQ provider", dict(target="wrong")),
                                      ("Transport object", {})):
                    with self.assertRaisesRegex(Difference, field):
                        self.parse(self.line(source=alias, **change))
                sole = self.base.replace(self.line(), self.line(source=alias))
                self.assertNotEqual(sole, self.base)
                with self.assertRaisesRegex(Difference, "Transport object"):
                    bindings(BytesIO(sole), 12, self.lib, "bridge")

    def test_unsafe_sources(self):
        root = self.lib.parent
        broken, loop, pipe = (root / name for name in ("broken", "loop", "fifo"))
        broken.symlink_to("missing")
        loop.symlink_to(loop)
        os.mkfifo(pipe)
        alternate = root / "copy-libgz-transport13.so.13"
        alternate.touch()
        outside = root.parent / "other.so"
        outside.touch()
        for source in ("other", broken, loop, pipe, root / "missing", root / "..",
                       outside, root / "../other.so", alternate):
            with self.subTest(source=source), self.assertRaises(Difference):
                self.parse(self.line(source=source))

    def test_source_limit(self):
        extra = []
        for i in range(MAX_BINDING_SOURCES):
            source = self.lib.with_name(f"other{i}.so")
            source.touch()
            extra.append(self.line(source=source))
        self.assertEqual(self.parse(b"".join(extra[:-1])), sorted(REQUIRED))
        with self.assertRaisesRegex(Difference, "binding sources"):
            self.parse(b"".join(extra))

    def test_source_disappears_during_read(self):
        other = self.lib.with_name("other.so")
        other.touch()

        class ChangingStream(BytesIO):
            def readline(self, limit):
                line = super().readline(limit)
                if not line:
                    other.unlink()
                return line

        raw = self.base + self.line(source=other)
        with self.assertRaisesRegex(Difference, "binding source"):
            bindings(ChangingStream(raw), 12, self.lib, "bridge")

    def test_interleaving(self):
        good = self.line()
        for records in ((good, self.other), (self.other, good), (good, good),
                        (self.other, self.other, good), (self.other, good, self.other),
                        (good, self.line("zmq_send"), self.line(pid=13))):
            with self.subTest(records=records), self.assertRaisesRegex(Difference, "Transport binding"):
                self.parse(b"".join(r[:-1] for r in records) + b"\n")

    def test_malformed(self):
        good = self.line()
        for line in (b"\x00" + good, b"\xff noise " + good, good.replace(b"file ", b"file:"),
                     good.replace(b" [0] to ", b" [0]to "), good.replace(b"binding", b"broken"),
                     good[:-1] + b" junk\n", good[:-1] + b" [GLIBC_2.2.5]\n",
                     good[:-1] + b"\r\n", self.line("zmq_"), self.line("zmq_bad.name"),
                     b" " * MAX_LINE + good):
            with self.subTest(prefix=line[:30]), self.assertRaisesRegex(Difference, "Transport binding"):
                self.parse(line)

    def test_fragments(self):
        good = self.line()
        # An LF alone cannot make a partial source or symbol trustworthy.
        for end in (good.index(b"libgz"), good.index(b".so"), good.index(b" [0]"), good.index(b"zmq_"),
                    good.index(b"zmq_") + 4, len(good) - 2):
            for suffix in (b"", b"\n"):
                with self.subTest(end=end, suffix=suffix):
                    with self.assertRaisesRegex(Difference, "Transport binding"):
                        self.parse(good[:end] + suffix)
        with self.assertRaisesRegex(Difference, "Transport binding"):
            self.parse(good[:-1])


class WriterTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.plan = fixture(self.root)
        self.src = Tree(self.root, self.plan)
        self.pose = self.src.pose
        self.rt = Offline(self.root)
        self.audit = _Audit(self.rt, self.plan, self.src, count(1).__next__)
        self.rt.children[SIM] = self.rt.handle(self.plan["commands"][SIM])

    def reject(self, field, role=POSE, *, initial=True):
        call = self.audit.identify if initial else self.audit.continuity
        with self.assertRaisesRegex(ValueError, field):
            call()
        evidence = self.audit.evidence
        self.assertNotIn(SECRET, json.dumps(evidence))
        failure = evidence["failure"]
        self.assertEqual(failure["role"], role)
        self.assertGreater(failure["at_ns"], 0)
        self.assertNotEqual(failure["expected"], failure["observed"])
        return failure

    def replace(self, path, old, new):
        raw = path.read_text()
        self.assertIn(old, raw)
        path.write_text(raw.replace(old, new))

    def test_valid(self):
        pids = self.audit.identify()
        self.assertEqual(pids, PIDS)
        pids.clear()
        hashes = self.src.hashes
        self.assertEqual(hashes, 11)
        with patch("experiments.diagnostics.k4_timing.supervisor.writer_proc.bindings", side_effect=AssertionError):
            self.assertIsNone(self.audit.continuity())
        self.assertEqual(self.src.hashes, hashes)
        data = self.audit.evidence
        self.assertNotIn(SECRET, json.dumps(data))
        self.assertEqual(data["source"], "synthetic")
        self.assertEqual(data["bindings"]["symbols"], sorted(REQUIRED))
        self.assertEqual(data["roles"][POSE]["threads"]["14"], "ZMQbg/IO/0")
        self.assertEqual(data["samples"][1]["gap_ns"], 1)
        self.assertEqual(data["roles"][POSE]["started_ticks"], 100)
        self.assertIsNone(data["failure"])

    def test_production_boundary(self):
        rt = Offline(self.root)
        with self.assertRaisesRegex(ValueError, "plan mode"):
            Writers(rt, self.plan)
        self.plan["review_only"] = False
        with self.assertRaisesRegex(ValueError, "plan mode"):
            _Audit(rt, self.plan, self.src)
        live = Writers(rt, self.plan)
        self.assertEqual(live.evidence["source"], "linux")
        live.source = self.src
        with self.assertRaisesRegex(ValueError, "observation source"):
            live.identify()
        self.plan["run"] = "b3test_room74_k4_timing_04"
        with self.assertRaisesRegex(ValueError, "fresh diagnostic"):
            Writers(rt, self.plan)

    def test_passive_pair(self):
        self.plan["writers"]["passive_pair"]["bridge"]["sha256"] = "0" * 64
        with self.assertRaisesRegex(ValueError, "passive library"):
            _Audit(Offline(self.root), self.plan, self.src)

    def test_prefix(self):
        self.plan["commands"][SIM][-3] += " other"
        with self.assertRaisesRegex(ValueError, "world and prefix"):
            _Audit(Offline(self.root), self.plan, self.src)

    def test_missing(self):
        self.src.child_list.write_text("11 13")
        remaining = [p for p in self.rt.members(SIM) if p.pid != PIDS[POSE]]
        with patch.object(self.rt, "members", return_value=remaining):
            self.reject("writer count")

    def extra_writer(self):
        self.src.child_list.write_text("11 12 13 14")
        self.src.process(14).mkdir()
        (self.src.process(14) / "stat").write_text(stat_line(14))
        for name in ("exe", "cmdline", "maps"):
            (self.src.process(14) / name).symlink_to(self.pose / name)

    def test_duplicate(self):
        self.extra_writer()
        self.reject("writer count")

    def test_late_duplicate(self):
        self.audit.identify()
        self.extra_writer()
        self.reject("additional writer", initial=False)

    def test_same_pid_two_roles(self):
        with (self.pose / "cmdline").open("ab") as stream:
            stream.write(CLOCK_ROUTE.encode() + b"\0")
        self.reject("ambiguous candidate", "candidate")

    def test_filtered_owner(self):
        remaining = [p for p in self.rt.members(SIM) if p.pid != PIDS[POSE]]
        with patch.object(self.rt, "members", return_value=remaining):
            self.reject("owned member")

    def test_owner(self):
        self.replace(self.pose / "environ", SECRET, "different")
        self.reject("NSK_RUN_OWNER")

    def test_missing_role(self):
        self.replace(self.pose / "environ", "NSK_RUN_ROLE", "OTHER")
        self.reject("missing environment keys")

    def test_parent(self):
        (self.pose / "stat").write_text(stat_line(12, 2))
        self.reject("launch parent")

    def test_exe_variant(self):
        (self.pose / "exe").unlink()
        (self.pose / "exe").symlink_to(self.root / "stock/parameter_bridge")
        self.reject("executable")

    def test_arguments(self):
        self.replace(self.pose / "cmdline", "fixture_0", SECRET)
        self.reject("argv")

    def test_clock_arguments(self):
        self.replace(self.src.process(13) / "cmdline", "clock_bridge", "other")
        self.reject("argv", CLOCK)

    def test_sim_title(self):
        self.replace(self.src.process(11) / "cmdline", " -s ", " -x ")
        self.reject("argv", SIM)

    def test_clock_library(self):
        path = self.src.process(13) / "maps"
        self.replace(path, mapping(self.root / "overlay/libros_gz_bridge.so"),
                     mapping(self.root / "build/libros_gz_bridge.so"))
        self.reject("bridge mapping", CLOCK)

    def test_missing_mapping(self):
        self.replace(self.pose / "maps", mapping(self.root / "libzmq.so.13"), "")
        self.reject("mapped families")

    def test_extra_mapping(self):
        with (self.pose / "maps").open("a") as stream:
            stream.write(mapping(self.root / "overlay/libgz-sim8.so.8"))
        self.reject("mapped families")

    def test_conflicting_mapping(self):
        with (self.pose / "maps").open("a") as stream:
            stream.write(mapping(self.root / "overlay/libros_gz_bridge.so"))
        self.reject("bridge mapping")

    def test_device(self):
        path = self.root / "build/libros_gz_bridge.so"
        line = mapping(path)
        self.replace(self.pose / "maps", line, line.replace(line.split()[3], "ff:ff"))
        self.reject("bridge mapping")

    def test_inode(self):
        path = self.root / "build/libros_gz_bridge.so"
        self.replace(self.pose / "maps", str(path.stat().st_ino) + " ", "0 ")
        self.reject("bridge mapping")

    def test_hash(self):
        (self.root / "build/libros_gz_bridge.so").write_text("changed")
        self.reject("bridge fingerprint")

    def test_build_id(self):
        with patch.object(self.src, "fingerprint", side_effect=lambda p: dict(fingerprint(p), build_id="00")):
            self.reject("fingerprint", SIM)

    def test_pipe(self):
        (self.src.leader / "fd/122").unlink()
        self.reject("launch pipe peer")

    def test_pipe_direction(self):
        (self.src.leader / "fdinfo/121").write_text("flags: 01")
        self.reject("launch pipe reader")

    def test_crossed_pipes(self):
        (self.pose / "fd/2").unlink()
        (self.pose / "fd/2").symlink_to("pipe:[111]")
        self.reject("shared output pipe")

    def test_provider(self):
        self.replace(self.src.log, "passive", "wrong")
        self.reject("ZeroMQ provider")

    def test_missing_binding(self):
        self.replace(self.src.log, "zmq_poll", "zmq_wrong")
        self.reject("missing ZeroMQ")

    def test_transport(self):
        (self.root / "other").mkdir()
        (self.root / "other/libgz-transport13.so.13").touch()
        self.replace(self.src.log, "file " + str(self.root), "file " + str(self.root / "other"))
        self.reject("Transport object")

    def test_binding_owner(self):
        self.replace(self.src.log, "12:", "14:")
        self.reject("binding PID")

    def append_duplicate(self, source, field=None):
        lib = self.root / "libgz-transport13.so.13"
        line = next(row for row in self.src.log.read_bytes().splitlines(keepends=True)
                    if b"zmq_poll" in row)
        self.assertIn(bytes(lib), line)
        if field == "binding PID":
            line = line.replace(b"12:", b"13:")
        elif field == "ZeroMQ provider":
            line = line.replace(b"passive", b"wrong")
        with self.src.log.open("ab") as stream:
            stream.write(line.replace(bytes(lib), bytes(source)))

    def reject_alias(self, field, initial):
        lib = self.root / "libgz-transport13.so.13"
        alias = self.root / "other.so"
        alias.symlink_to(lib)
        self.assertTrue(alias.samefile(lib))
        self.assertEqual(alias.resolve(strict=True), lib)
        if not initial:
            self.assertEqual(self.audit.identify(), PIDS)
        before = self.audit.evidence
        self.append_duplicate(alias, field)
        failure = self.reject(field, initial=initial)
        self.assertEqual(failure["phase"], "identify" if initial else "continuity")
        self.assertEqual(self.reject(field, initial=False), failure)
        for key in ("bindings", "binding_history"):
            self.assertEqual(self.audit.evidence.get(key), before.get(key))

    def test_alias_pid_identification(self):
        self.reject_alias("binding PID", initial=True)

    def test_alias_provider_identification(self):
        self.reject_alias("ZeroMQ provider", initial=True)

    def test_alias_pid_continuity(self):
        self.reject_alias("binding PID", initial=False)

    def test_alias_provider_continuity(self):
        self.reject_alias("ZeroMQ provider", initial=False)

    def test_unrelated_source_replaced_unchanged_log(self):
        source = self.root / "other.so"
        source.touch()
        self.append_duplicate(source, "binding PID")
        self.assertEqual(self.audit.identify(), PIDS)
        self.audit.continuity()
        history = self.audit.evidence["binding_history"]
        replacement = self.root / "replacement"
        replacement.symlink_to(self.root / "libgz-transport13.so.13")
        replacement.replace(source)
        self.reject("binding source stable", initial=False)
        self.assertEqual(self.audit.evidence["binding_history"], history)

    def test_unrelated_source_replaced_changed_log(self):
        source = self.root / "other.so"
        source.touch()
        self.append_duplicate(source)
        self.audit.identify()
        replacement = self.root / "replacement"
        replacement.touch()
        replacement.replace(source)
        self.append_duplicate(source)
        self.reject("binding source stable", initial=False)

    def test_receiver_partial(self):
        self.src.partial.with_name("receiver-other").touch()
        self.reject("receiver partial")

    def test_receiver_fd(self):
        (self.pose / "fdinfo/3").write_text("flags: 0\n")
        self.reject("receiver writable")

    def test_threads(self):
        (self.pose / "task/14/comm").write_text("other")
        self.reject("ZMQbg")

    def test_injection(self):
        with (self.pose / "environ").open("ab") as stream:
            stream.write(b"SERVICE_CONTROL=\0")
        self.reject("instrumentation control")

    def test_duplicate_env(self):
        with (self.pose / "environ").open("ab") as stream:
            stream.write(b"NSK_RUN_ROLE=sim\0")
        self.reject("duplicate NSK_RUN_ROLE")

    def test_thread_loss(self):
        self.audit.identify()
        (self.pose / "task/14/comm").write_text("different")
        self.reject("I/O thread", initial=False)

    def test_repeat_identification(self):
        self.audit.identify()
        self.reject("identification state", "plan")

    def test_leader_argv(self):
        self.rt.children[SIM].args = ["other"]
        self.reject("launch argv", "launch")

    def test_early(self):
        self.reject("identification state", "plan", initial=False)

    def test_pid_reuse(self):
        self.audit.identify()
        (self.pose / "stat").write_text(stat_line(12, ticks=101))
        self.reject("writer identity", initial=False)

    def test_zombie(self):
        self.audit.identify()
        (self.pose / "stat").write_text(stat_line(12, state="Z"))
        self.reject("live process", initial=False)

    def test_disappearance_first_failure(self):
        self.audit.identify()
        (self.pose / "stat").unlink()
        failure = self.reject("process", initial=False)
        self.assertEqual(failure["observed"], "vanished")
        self.rt.active = False
        self.assertEqual(self.reject("process"), failure)

    def test_replacement(self):
        self.audit.identify()
        self.src.child_list.write_text("11 14 13")
        self.pose.rename(self.src.process(14))
        self.reject("process", initial=False)

    def test_launch_replacement(self):
        self.audit.identify()
        self.rt.children[SIM] = self.rt.handle(self.plan["commands"][SIM])
        self.reject("launch replacement", "launch", initial=False)

    def test_reparented(self):
        self.audit.identify()
        (self.pose / "stat").write_text(stat_line(12, parent=1))
        self.reject("launch parent", initial=False)

    def test_role_drift(self):
        self.audit.identify()
        self.replace(self.pose / "environ", "NSK_RUN_ROLE=sim", "NSK_RUN_ROLE=record")
        self.reject("NSK_RUN_ROLE", initial=False)

    def test_visibility(self):
        self.audit.identify()
        with patch.object(self.src, "receiver", side_effect=PermissionError(SECRET)):
            failure = self.reject("observation unavailable", initial=False)
        self.assertEqual(failure["observed"], "PermissionError")

    def test_identification_race(self):
        read = self.src.threads
        def vanish(pid):
            result = read(pid)
            if pid == 12:
                (self.pose / "stat").unlink()
            return result
        with patch.object(self.src, "threads", side_effect=vanish):
            self.reject("process")

    def test_race(self):
        self.audit.identify()
        def race(*args):
            (self.pose / "stat").unlink()
            raise FileNotFoundError
        with patch.object(self.src, "receiver", side_effect=race):
            self.reject("process", initial=False)

    def test_binding_history(self):
        self.audit.identify()
        with self.src.log.open("a") as stream:
            stream.write(self.src.log.read_text().replace("zmq_poll", "zmq_bind"))
        self.audit.continuity()
        history = self.audit.evidence["binding_history"]
        self.assertEqual([row["sample"] for row in history], [0, 1])
        self.assertNotIn("zmq_bind", history[0]["observation"]["symbols"])
        self.assertIn("zmq_bind", history[1]["observation"]["symbols"])

    def test_changed_binding(self):
        self.audit.identify()
        with self.src.log.open("a") as stream:
            stream.write(self.src.log.read_text().replace("passive", "different"))
        self.reject("ZeroMQ provider", initial=False)

    def test_mixed_append_latches_failure(self):
        self.audit.identify()
        self.audit.continuity()
        before = self.audit.evidence
        duplicate = self.src.log.read_bytes().splitlines(keepends=True)[0]
        with self.src.log.open("ab") as stream:
            stream.write(b"  12: binding file other [0] to libc [0]: normal symbol `read'")
            stream.write(duplicate.replace(b"12:", b"13:"))
        failure = self.reject("Transport binding", initial=False)
        self.assertEqual(failure["phase"], "continuity")
        self.assertEqual(self.reject("Transport binding", initial=False), failure)
        for key in ("bindings", "binding_history"):
            self.assertEqual(self.audit.evidence[key], before[key])

    def test_unfinished_identification(self):
        with self.src.log.open("ab") as stream:
            stream.write(self.src.log.read_bytes().split(b"zmq_")[0])
        self.assertNotIn("pids", self.through_supervisor("Transport binding", AssertionError))
        self.assertEqual(self.audit.evidence["failure"]["phase"], "identify")
        self.assertNotIn("binding_history", self.audit.evidence)

    def test_changed_file(self):
        self.audit.identify()
        (self.root / "build/libros_gz_bridge.so").write_text("replacement")
        self.reject("bridge file", initial=False)

    def test_receiver_replaced(self):
        self.audit.identify()
        self.src.partial.rename(self.root / "moved")
        self.src.partial.touch()
        self.reject("receiver", initial=False)

    def test_plan_changed(self):
        self.plan["run"] += "_modified"
        self.reject("plan unchanged", "plan")

    def through_supervisor(self, expected, poll):
        self.rt.children.clear()
        with (self.root / ".runner.lock").open("x") as first, (self.root / ".batch.lock").open("x") as second, \
                patch("supervise.wait_for_publishers", side_effect=poll):
            result = supervise(self.rt, [first, second], self.plan, (0, 0), self.audit, self.root / "scratch")
        self.assertEqual(result["status"], "failed")
        self.assertEqual(result["failed_stage"], "recorder")
        self.assertEqual(result["acquisition_error"], "writer pose_bridge " + expected)
        self.assertEqual(result["error"], result["acquisition_error"])
        self.assertEqual(result["teardown_errors"], ["sim: secondary stop failure"])
        self.assertEqual(self.rt.stopped, [SIM])
        self.assertEqual(list(result["commands"]), [SIM])
        self.assertEqual(result, json.loads((Path(self.plan["evidence"]) / "acquisition.json").read_text()))
        return result

    def test_supervisor_identification(self):
        self.src.partial.unlink()
        self.assertNotIn("pids", self.through_supervisor("receiver partial", AssertionError))

    def test_supervisor_continuity(self):
        def poll(attempt):
            attempt.cancel()
            (self.pose / "stat").write_text(stat_line(12, ticks=200))
            attempt.cancel()
        result = self.through_supervisor("writer identity", poll)
        self.assertEqual(result["pids"], PIDS)
        self.assertEqual(len(self.audit.evidence["samples"]), 3)


if __name__ == "__main__":
    unittest.main()
