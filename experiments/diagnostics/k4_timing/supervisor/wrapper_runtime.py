"""Serialized synthetic supervisor boundary. No role command is executable here."""
from contextlib import chdir, contextmanager, nullcontext
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

import publishers
import storage
import supervise

from . import test_writers as w1
from .admission import ROOTS
from .admission_host import PREFERRED, SECOND
from .reservation_fs import DESTINATIONS, RUN, require
from .review_plan import canonical
from .static_inputs import decode
from .wrapper_files import BINDINGS, MCAP, META, PARTIAL, SPACE, Custody

ORDER = ("record", "explore", "sim")
SIM_LOG = ("[truth_odom_tf_robot_4]: truth odometry for robot_4: anchor A = (0.53, -0.73, 0 deg)\n"
           "[truth_odom_tf_robot_4]: first transform: x=0 y=0 yaw=0 deg\n[nsk_engine]: Seed: 0\n"
           + "".join(f"[spawn_robot_{i}]: Entity creation successful\n"
                     f"Initialised agent {i} (dataset index {i}, 4 nodes)\n" for i in range(5)))
ABORT = ("".join(f"pre-flight attempt {i} of 5: 2 of 25 topic(s) not yet advertised; "
                 "re-checking those in 3s\n" for i in range(1, 5))
         + "ABORT: 2 of 25 topic(s) not advertised after 5 attempt(s) 3s apart:\n"
           "  /kg_share\n  /nsk/convergence\n"
           "Bring up SLAM/Nav2 and wait for all stacks active, then re-run.\n").encode()


class Borrowed:
    def __init__(self, fd):
        self._fd = fd

    def fileno(self):
        return self._fd


class MonitorLog:
    """Adapt only the Monitor's append sink to exclusive, anchored custody."""

    def __init__(self, rt):
        self.rt = rt

    def __truediv__(self, name):
        require(name == SPACE, "unexpected monitor path")
        return self

    @contextmanager
    def open(self, mode):
        from io import StringIO
        require(mode == "a", "append only")
        with StringIO() as stream:
            yield stream
            raw = stream.getvalue().encode()
        self.rt.result.space.append(decode(raw))
        files = self.rt.files
        try:
            if SPACE in files.hashes:
                files.append("monitor", SPACE, raw)
            else:
                files.create("monitor", SPACE, raw)
        except Exception as exc:
            raise OSError("monitor persistence: " + str(exc)) from exc


class Leader:
    """Runtime.stop sends signals only to these inert role handles."""
    def __init__(self, role, argv, rt):
        self.role, self.args, self.rt = role, argv, rt
        self.pid = {"sim": w1.LEADER, "record": 20, "explore": 30}[role]
        self.returncode = None
        self.received = []

    def poll(self):
        return self.returncode

    def send_signal(self, sig):
        self.received.append(sig.name)
        if self.role == "sim" and self.rt.files.streams:
            self.rt.seconds += .010  # virtual drain, join and final calibration
        self.returncode = 0
        if self.role == "record":
            self.rt.files.append("flush", "record.log", b"Recording stopped\n")
            if "no_metadata" not in self.rt.faults:
                self.rt.files.create("flush", META, b"synthetic\n")
        if self.role == "sim" and "leader_error" in self.rt.faults:
            self.returncode = 2


class Tree(w1.Tree):
    def __init__(self, model):
        self.root = model / "proc"

    def populate(self, model, shadow):
        super().__init__(model, shadow)


class Runtime(supervise.DiagnosticRuntime):
    def __init__(self, files, result, faults):
        super().__init__()
        require(type(files) is Custody and files.prepared, "prepared fixture required")
        self.files, self.result, self.faults = files, result, faults
        self.lock_root = files.lease.arena.root / "locks"
        self.token = w1.SECRET
        self.seconds = 10.0
        self.stopping = False
        self.phase = None
        self.ticks = 0
        self.polls = 0
        self.finished = set()
        self.dispatched = {}
        self.attempts = []
        self.stop_errors = []
        self.fallback = {}

    @contextmanager
    def session(self):
        self.files.check()
        with TemporaryDirectory(dir="/tmp") as model, chdir(self.files.lease.arena.root):
            self.model = Path(model)
            self.tree = Tree(self.model)
            self.plan, self.shadow = self._contract()
            self.expected = canonical(self.plan)
            yield self

    def _contract(self):
        """Build from W1's inert fixture, independently of any W2 review bytes."""
        files = self.files
        root = files.lease.arena.root
        require(Path.cwd() == root, "fixture cwd")
        with patch.object(w1, "WORLD", root / "worlds/gen/room_74.sdf"):
            shadow = w1.fixture(self.model)
        # The model's fake proc tree and object files live outside the reserved roots.
        old = shadow["run"]
        shadow = decode(canonical(shadow).replace(old.encode(), RUN.encode()))
        for key in ("trace", "evidence"):
            new = Path(shadow[key])
            new.with_name(new.name.replace(RUN, old)).rename(new)
        if files.streams:
            from .w4c_fixture import ROUTES
            shadow["writers"]["bridge_after_exec"][1:] = ROUTES
        plan = deepcopy(shadow)
        for name in ("evidence", "trace"):
            plan = decode(canonical(plan).replace(shadow[name].encode(),
                                                 str(root / DESTINATIONS[ROOTS.index(name)]).encode()))
        plan.update(source="synthetic", operation=files.handle._operation, bag=str(root / RUN))
        plan["commands"]["explore"] = [
            "ros2", "launch", "nsk_swarm", "explore.launch.py", "robot_id:=4",
            "scan_matching:=false", "free_space_relay:=true"]
        plan["role_env"]["explore"] = {}
        return plan, shadow

    def preflight(self, *args):
        raise ValueError("fixture only")

    def validate(self, plan):
        require(type(self) is Runtime and plan is self.plan and plan["review_only"] is True
                and plan["source"] == "synthetic" and canonical(plan) == self.expected
                and self.lock_root == Path.cwd() / "locks", "fixture contract")
        self.files.check()

    def now(self):
        return 10000.0 + self.seconds

    def monotonic(self):
        return self.seconds

    def monotonic_ns(self):
        self.ticks += 1
        return int(self.seconds * SECOND) + self.ticks

    def time_ns(self):
        return int(self.now() * SECOND) + self.ticks

    def sleep(self, seconds):
        if self.stopping:
            self.monitor.teardown()
        # Model scheduler delays in the long stop wait. All supervisor polls
        # that actually occur still pass through cancel, Monitor and W1.
        if "explore" in self.children and not self.stopping:
            if "interrupt_activity" in self.faults:
                self.interrupted = "synthetic SIGINT"
            if "capacity" not in self.faults:
                seconds = min(90, self.result.record["stop_epoch"] - self.now())
        self.seconds += seconds

    def get_publishers_info_by_topic(self, topic):
        self.polls += 1
        gid = self.polls % 2 if "publishers" in self.faults and topic == "/tf" else 1
        return [SimpleNamespace(endpoint_gid=[gid])]

    def count_subscribers(self, topic):
        return 1

    def conflicts(self):
        return {99: "synthetic"} if self.stopping and "conflict" in self.faults else {}

    def members(self, role):
        leader = self.children[role]
        if leader.poll() is not None:
            if role == "sim" and role in self.finished and "remaining" in self.faults:
                return [SimpleNamespace(pid=11, cmdline=lambda: ["fixture"], send_signal=lambda _: None)]
            return []
        children = [SimpleNamespace(pid=p) for p in w1.PIDS.values()] if role == "sim" else []
        return [leader, *children]

    def read_free(self, directory):
        require(directory is self.monitor.directory, "storage source")
        if self.phase == "prelaunch" and "refuse" in self.faults:
            return storage.LAUNCH - 1
        if self.phase == "active" and "stop" in self.faults and "explore" in self.children:
            return storage.STOP
        if self.phase == "teardown":
            if "monitor_error" in self.faults:
                raise OSError("synthetic measurement unavailable")
            if "decline" in self.faults and not self.result.stops:
                return storage.FLOOR - 1
        return PREFERRED

    def _sim(self):
        self.files.create("sim", "sim.log", SIM_LOG.encode())
        # Construct W1's fake proc observations at dispatch. Transfer only
        # the two producer streams, never adopt unverified files by name.
        tree = self.tree
        tree.populate(self.model, self.shadow)
        for pid in (w1.LEADER, *w1.PIDS.values()):
            path = tree.process(pid) / "environ"
            raw = path.read_bytes()
            for name in ("trace", "evidence"):
                raw = raw.replace(self.shadow[name].encode(), self.plan[name].encode())
            path.write_bytes(raw)
        header = b"synthetic receiver\n"
        if self.files.streams:
            from .w4c_fixture import HEADER
            header = HEADER
            sampler = tree.pose / "task/15"
            sampler.mkdir()
            (sampler / "comm").write_text("sampler\n")
        self.files.create("sim", PARTIAL, header)
        self.files.create("sim", BINDINGS, tree.log.read_bytes())
        fd = tree.pose / "fd/3"
        fd.unlink()
        fd.symlink_to(Path(self.plan["trace"]) / Path(PARTIAL).name)
        if "identify" in self.faults:
            (tree.pose / "task/14/comm").write_text("worker\n")

    def _record(self, child):
        if self.faults & {"abort", "bad_abort", "abort_bag"}:
            child.returncode = 1
            if "abort_bag" in self.faults:
                self.files.create("record", "bag")
            log = ABORT + (b"?\n" if "bad_abort" in self.faults else b"")
        else:
            self.files.create("record", "bag")
            self.files.create("record", MCAP, b"synthetic marker\n")
            topics = publishers.BEFORE_EXPLORE
            if "topics" in self.faults:
                topics = publishers.REQUIRED | {"/robot_4/map"}
            log = ("pre-flight: all 25 required topic(s) advertised\n"
                   f"Starting recording to '{RUN}'\n" +
                   "".join(f"Subscribed to topic '{t}'\n" for t in sorted(topics))).encode()
        self.files.create("record", "record.log", log)

    def Process(self, pid):
        require(self.children["record"].pid == pid, "fixture recorder PID")
        self.files.read(MCAP)
        path = str(Path(self.plan["bag"]) / Path(MCAP).name)
        return SimpleNamespace(open_files=lambda: [] if "closed" in self.faults
                               else [SimpleNamespace(path=path)])

    def dispatch(self, role, argv, logfile, extra):
        self.validate(self.plan)
        require(argv == self.plan["commands"][role] and extra == self.plan["role_env"][role]
                and logfile == Path(self.plan["evidence"]) / (role + ".log")
                and role not in self.children, "fixture dispatch")
        self.files.dispatch(role)
        self.result.enter("activity")
        child = Leader(role, argv, self)
        self.children[role] = child
        self.dispatched[role] = child, child.pid
        if role == "sim":
            self._sim()
        elif role == "record":
            self._record(child)
        else:
            log = f"[{self.now()}] [robot_4.frontier_explorer]: [robot_4] goal #1 -> (\n"
            self.files.create("explore", "explore.log", log.encode())
        return child

    def _owned(self, role):
        child, pid = self.dispatched[role]
        return (type(child) is Leader and self.children.get(role) is child
                and child.rt is self and child.role == role and child.pid == pid)

    def stop(self, role, flush=None):
        require(self._owned(role), "unbound synthetic leader")
        self.files.stopping = True
        self.result.enter("teardown")
        if role not in self.result.stops:
            self.result.stops.append(role)
        self.attempts.append(role)
        try:
            super().stop(role, flush)
            self.finished.add(role)
            if role == "record" and "interrupt_teardown" in self.faults:
                raise KeyboardInterrupt("synthetic teardown interruption")
            if role == "sim" and "stop_error" in self.faults:
                raise ValueError("synthetic stop failure")
        except BaseException as exc:
            # The supervisor may already have a different teardown error.
            self.stop_errors.append(dict(role=role, attempt=len(self.attempts),
                                         kind=type(exc).__name__, detail=str(exc)))
            raise

    def _recover_stops(self):
        """One more opportunity per original live leader with no delivered signal."""
        self.stopping = True
        for role in ORDER:
            if role not in self.dispatched or role in self.finished:
                continue
            child, _ = self.dispatched[role]
            try:
                require(self._owned(role), "unbound synthetic leader")
                if child.poll() is not None:
                    self.fallback[role] = "already exited"
                    continue
                if child.received:
                    self.fallback[role] = "signal already delivered"
                    continue

                def flushed():
                    # Only a still-live recorder reaches this point. An exited
                    # pre-bag recorder keeps the supervisor's original verdict.
                    return (child.poll() is not None and META in self.files.hashes
                            and b"Recording stopped" in self.files.read("record.log"))

                self.stop(role, flushed if role == "record" else None)
                self.fallback[role] = "stop completed"
            except BaseException as exc:
                self.fallback[role] = f"{type(exc).__name__}: {exc}"
            finally:
                try:
                    self.monitor.teardown()
                except BaseException as exc:
                    self.monitor.errors.append(f"fallback monitor: {exc}")

        exits, remaining, received = {}, {}, {}
        for role, (child, _) in self.dispatched.items():
            received[role] = list(child.received)
            exits[role] = remaining[role] = None
            try:
                require(self._owned(role), "unbound synthetic leader")
                exits[role] = child.poll()
                remaining[role] = [p.pid for p in self.members(role)]
            except BaseException as exc:
                self.fallback[role] = f"terminal observation: {exc}"
        self.result.after_stop = dict(
            signals=deepcopy(self.signals), received=received, attempts=self.attempts,
            completed=sorted(self.finished), fallback=self.fallback, stop_errors=self.stop_errors,
            terminated=[k for k in exits if exits[k] is not None],
            unresolved=[k for k in exits if exits[k] is None or remaining[k] != []],
            leader_exit=exits, remaining=remaining, conflicts=self.conflicts(),
            monitor_errors=list(self.monitor.errors) if hasattr(self, "monitor") else [])

    def invoke(self, writers):
        rt = self

        class Monitor(storage.Monitor):
            def __init__(self, outputs, read_free):
                super().__init__(outputs, read_free)
                self.directory = MonitorLog(rt)

            def sample(self, phase):
                rt.phase = phase
                return super().sample(phase)

        def save(path, text):
            rt.result.record = decode(text.encode())
            if "save_error" in rt.faults and rt.result.record.get("status") in ("complete", "failed"):
                raise OSError("synthetic terminal save")
            self.files.save(path, text)

        locks = [Borrowed(fd) for fd in self.files.handle.handoff]
        self.files.supervising = True
        if "validation" in self.faults:
            self.plan["source"] = "foreign"
        with patch.object(supervise, "Monitor", Monitor), patch.object(storage, "time", self), \
                patch.object(publishers, "time", self), patch.object(supervise, "psutil", self), \
                patch.object(publishers, "observer", lambda: nullcontext(self)), \
                patch.object(supervise.run, "atomic_text", save):
            try:
                record = supervise.supervise(
                    self, locks, self.plan, (0.53, -0.73), writers,
                    self.files.lease.arena.root / DESTINATIONS[4])
                self.result.record = decode(canonical(record))
            finally:
                self._recover_stops()
                self.files.supervising = False
