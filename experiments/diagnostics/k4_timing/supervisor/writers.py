"""One plan, one simulator launch, no dispatch or process control."""
from copy import deepcopy
from pathlib import Path
import re
import time

from experiments.diagnostics.k4_timing.receiver.bridge.export.invocation import launch_flags
from experiments.diagnostics.k4_timing.supervisor.writer_proc import (
    Difference, Linux, check, mappings, regular, stamp)

SIM, POSE, CLOCK = ROLES = ("sim", "pose_bridge", "clock_bridge")
CLOCK_ROUTE = "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
POSE_ROUTE = "/model/robot_4/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose"
COMMON = {"probe", "libgz-transport13", "libgz-msgs10", "libzmq"}
SIM_ENV = {"GZ_PARTITION", "K4_TRACE_DIR", "GZ_SIM_INSTALL_PREFIX",
           "GZ_SIM_SYSTEM_PLUGIN_PATH", "LD_LIBRARY_PATH", "ROS_LOG_DIR"}


def stem(path):
    return Path(path).name.split(".so")[0]


def contract(plan):
    """Cross-check a vetted plan. The independent build pair pins loader selection."""
    spec = plan["writers"]
    loader = spec["loader"]
    server = loader["server_plugin_check"]
    shared, clock = loader["shared"], loader["clock"]
    check("server keys", {"core", "plugin", "probe"}, server.keys())
    check("shared keys", COMMON | {"bridge"}, shared["resolved"].keys())
    check("clock keys", {"bridge", "probe"}, clock["resolved"].keys())
    pair = spec["passive_pair"]
    check("passive executable", True, shared["exe"] == pair["passive"])
    check("passive library", True, shared["resolved"]["bridge"] == pair["bridge"])
    library = Path(pair["bridge"]["path"])
    install = library.parent / "passive"
    check("passive layout", True, pair["passive"]["path"] ==
          str(install / "lib/ros_gz_bridge/parameter_bridge"))
    overlay = Path(server["probe"]["path"]).parent
    check("clock overlay", True, Path(clock["resolved"]["bridge"]["path"]) ==
          overlay / "libros_gz_bridge.so")
    for a, b in ((shared["exe"], clock["exe"]),
                 (shared["resolved"]["bridge"], clock["resolved"]["bridge"])):
        check("distinct variants", True, all(a[k] != b[k] for k in ("path", "sha256", "build_id")))
    common = {k: shared["resolved"][k] for k in sorted(COMMON)}
    for obj in (server, clock["resolved"]):
        check("shared probe", True, obj["probe"] == common["probe"])
    objects = {
        SIM: dict(common, **server, exe=spec["sim_exe"]),
        POSE: dict(shared["resolved"], exe=shared["exe"]),
        CLOCK: dict(common, **clock["resolved"], exe=clock["exe"]),
    }
    names = dict(core="libgz-sim8", plugin="libgz-sim8-pose-publisher-system",
                 bridge="libros_gz_bridge", probe="libk4_timing")
    for role, items in objects.items():
        for key, obj in items.items():
            path = Path(obj["path"])
            check("object identity", True, path.is_absolute() and ".." not in path.parts
                  and obj.keys() == {"path", "sha256", "build_id"}
                  and bool(re.fullmatch("[0-9a-f]{64}", obj["sha256"]))
                  and bool(re.fullmatch("(?:[0-9a-f]{2})+", obj["build_id"])))
            if key != "exe":
                check("object family", True, path.name.startswith(names.get(key, key) + ".so"))
            elif role != SIM:
                check("bridge executable", True, path.name == "parameter_bridge")
        check("unique object families", len(items), len({stem(o["path"]) for o in items.values()}))

    run = plan["run"]
    evidence, trace = (Path(plan[k]) for k in ("evidence", "trace"))
    check("run paths", True, evidence.is_absolute() and trace.is_absolute()
          and evidence.name == run + "_evidence" and trace.name == run)
    env = plan["role_env"]["sim"]
    check("sim overrides", True, env.keys() == SIM_ENV and all(env.values()))
    check("trace and partition", True, env["GZ_PARTITION"] == run
          and env["K4_TRACE_DIR"] == str(trace)
          and env["GZ_SIM_INSTALL_PREFIX"] == str(evidence / "prefix")
          and env["ROS_LOG_DIR"] == str(evidence / "roslogs/sim"))
    for key in ("LD_LIBRARY_PATH", "GZ_SIM_SYSTEM_PLUGIN_PATH"):
        check("overlay first", True, env[key].split(":")[0] == str(overlay))
    pose_env = dict(env, SERVICE_DIR=str(evidence / "service"), LD_DEBUG="bindings",
                    LD_DEBUG_OUTPUT=str(evidence / "bindings"),
                    LD_LIBRARY_PATH=str(library.parent) + ":" + env["LD_LIBRARY_PATH"])
    sim = plan["commands"]["sim"]
    world = Path.cwd() / "worlds/gen/room_74.sdf"
    script = Path.cwd() / "experiments/diagnostics/k4_timing/exec_pose.sh"
    check("world and prefix", True, sim[-7:] == ["world_path:=" + str(world),
          "world_name:=room_74", "--noninteractive", *launch_flags(pose_env, script, install)])
    pose = spec["bridge_after_exec"]
    check("shared routes", True, pose[0] == shared["exe"]["path"]
          and len(pose[1:]) == len(set(pose[1:])) == 26 and POSE_ROUTE in pose
          and sum(a.startswith("/model/robot_4/pose@") for a in pose) == 1
          and not any(a.startswith("/clock@") for a in pose))
    argv = {SIM: [f"gz sim -s -r {world}"], POSE: pose,
            CLOCK: [clock["exe"]["path"], CLOCK_ROUTE, "--ros-args", "-r",
                    "__node:=clock_bridge", "--params-file"]}
    return objects, argv, {SIM: env, POSE: pose_env, CLOCK: env}


def candidate(exe, argv, raw):
    roles = []
    if "pose-publisher-system.so" in raw or argv[0].startswith("gz sim "):
        roles.append(SIM)
    if any(a.startswith("/model/robot_4/pose@") for a in argv):
        roles.append(POSE)
    if any(a.startswith("/clock@") for a in argv):
        roles.append(CLOCK)
    if len(roles) > 1 or (not roles and (Path(exe).name == "parameter_bridge"
                                        or "libk4_timing.so" in raw)):
        raise Difference("ambiguous candidate", "one role", roles)
    return roles


class _Audit:
    """The injection seam. Only review-only fixtures may use a substitute."""

    def __init__(self, rt, plan, source, now=time.monotonic_ns):
        self.rt, self.source, self.now = rt, source, now
        self.plan, self.original = deepcopy(plan), plan
        self.token = rt.token
        synthetic = type(source) is not Linux
        self._data = dict(source="synthetic" if synthetic else "linux", samples=[],
                          roles={}, failure=None)
        self.ready = False
        self.leader = None
        self.files = {}
        self.role = "plan"
        self.pid = None
        try:
            check("plan mode", True, plan["review_only"] is synthetic)
            check("unused runtime", True, isinstance(self.token, str) and bool(self.token)
                  and not rt.children)
            check("fresh diagnostic", True, bool(re.fullmatch(r"b3test_[\w-]+", plan["run"]))
                  and not re.fullmatch(r"b3test_room74_k4_timing_0[1-4]", plan["run"]))
            self.objects, self.argv, self.env = contract(self.plan)
            self._data["run"] = plan["run"]
        except Exception as exc:
            reason = exc if isinstance(exc, Difference) else "schema"
            raise ValueError(f"invalid writer plan ({reason})") from None
        self.stems = {stem(obj["path"]) for items in self.objects.values() for obj in items.values()}

    @property
    def evidence(self):
        return deepcopy(self._data)

    def identify(self):
        return self._sample("identify")

    def continuity(self):
        self._sample("continuity")

    def _sample(self, phase):
        failure = self._data["failure"]
        if failure:
            raise ValueError(f"writer {failure['role']} {failure['field']}")
        samples = self._data["samples"]
        start = self.now()
        row = dict(phase=phase, start_ns=start,
                   gap_ns=start - samples[-1]["end_ns"] if samples else None)
        self.role, self.pid = "plan", None
        try:
            check("identification state", phase == "continuity", self.ready)
            check("plan unchanged", True, self.plan == self.original)
            check("observation source", self._data["source"] == "linux", type(self.source) is Linux)
            check("runtime owner", True, self.token == self.rt.token)
            result = self._inspect()
            self.ready = True
            return result
        except Exception as exc:
            details = (exc.details if isinstance(exc, Difference) else
                       dict(field="observation unavailable", expected="readable and valid",
                            observed=type(exc).__name__))
            self._data["failure"] = dict(phase=phase, at_ns=self.now(), role=self.role,
                                         pid=self.pid, **details)
            raise ValueError(f"writer {self.role} {details['field']}") from None
        finally:
            row["end_ns"] = self.now()
            samples.append(row)

    def _launch(self):
        self.role, self.pid = "launch", None
        child = self.rt.children.get(SIM)
        check("launch handle", True, child is not None)
        self.pid = child.pid
        if self.leader is None:
            self.leader = child
            self._data["leader"] = self.source.birth(child.pid)
        check("launch replacement", True, child is self.leader)
        check("launch argv", True, child.args == self.plan["commands"][SIM])
        check("launch exit", None, child.poll())
        check("launch identity", self._data["leader"], self.source.birth(child.pid))
        self.source.controls(child.pid, dict(self.env[SIM], NSK_RUN_OWNER=self.token, NSK_RUN_ROLE=SIM))

    def _discover(self):
        leader = self.leader.pid
        found = self._data["candidates"] = {r: [] for r in ROLES}
        births = {}
        self.role, self.pid = "discovery", None
        members = {p.pid for p in self.rt.members(SIM)}
        direct = self.source.children(leader)
        for pid in sorted((members | direct) - {leader}):
            self.role, self.pid = "candidate", pid
            birth = self.source.birth(pid)
            exe, argv = self.source.command(pid)
            for role in candidate(exe, argv, self.source.mapped(pid)):
                self.role = role
                found[role].append(pid)
                births[role] = birth
            check("candidate race", birth, self.source.birth(pid))
        for role, pids in found.items():
            self.role, self.pid = role, pids[0] if len(pids) == 1 else None
            if len(pids) != 1:
                raise Difference("writer count", 1, pids)
            check("launch parent", leader, births[role]["ppid"])
            check("direct child", True, self.pid in direct)
            check("owned member", True, self.pid in members)
        check("distinct PIDs", 3, len({b["pid"] for b in births.values()}))
        return births

    def _check_children(self, births):
        # Catch replacement/extra bridges even if they lack the owner token.
        # Avoid a system-wide environment scan on every supervisor poll.
        self.role, self.pid = "launch", self.leader.pid
        direct = self.source.children(self.pid)
        for role, birth in births.items():
            self.role, self.pid = role, birth["pid"]
            check("direct child", True, self.pid in direct)
        for pid in direct - {b["pid"] for b in births.values()}:
            self.role, self.pid = "candidate", pid
            exe, argv = self.source.command(pid)
            for role in candidate(exe, argv, ""):
                self.role = role
                raise Difference("additional writer", births[role]["pid"], pid)

    def _objects(self, raw):
        items = self.objects[self.role]
        found = mappings(raw, self.stems)
        expected = {stem(o["path"]) for o in items.values()}
        check("mapped families", sorted(expected), sorted(found))
        result = {}
        for key, obj in items.items():
            path = Path(obj["path"])
            info = stamp(regular(path))
            matches = found[stem(path)]
            check(key + " mapping", [(str(path), *info["file_id"])], sorted(matches))
            if path not in self.files:
                actual = self.source.fingerprint(path)
                check(key + " fingerprint", obj, actual)
                self.files[path] = info
            check(key + " file", self.files[path], info)
            result[key] = dict(obj, **info)
        check("executable inode", result["exe"]["file_id"], self.source.executable(self.pid))
        return result

    def _writer(self, role, birth, peers):
        src, pid = self.source, self.pid
        check("start after launch", True, birth["started_ticks"] >= self._data["leader"]["started_ticks"])
        src.controls(pid, dict(self.env[role], NSK_RUN_OWNER=self.token, NSK_RUN_ROLE=SIM))
        exe, argv = src.command(pid)
        check("executable", True, exe == self.objects[role]["exe"]["path"])
        if role == CLOCK:
            check("clock params", True, bool(re.fullmatch(r"/tmp/launch_params_\w+", argv[-1])))
            check("argv", True, argv[:-1] == self.argv[role])
        else:
            check("argv", True, argv == self.argv[role])
        pipes = src.pipes(pid, self.leader.pid, peers)
        objects = self._objects(src.mapped(pid))
        info = dict(birth, argv=argv, exe=exe, pipes=pipes, objects=objects,
                    owner_verified=True, launch_role=SIM, env_keys=sorted(self.env[role]))
        if role == POSE:
            info["receiver"] = src.receiver(Path(self.plan["trace"]), pid)
            path = Path(self.plan["evidence"]) / f"bindings.{pid}"
            previous = self._data.get("bindings")
            current = src.bindings(path, pid, objects, previous)
            if current != previous:
                self._data["bindings"] = current
                self._data.setdefault("binding_history", []).append(
                    dict(sample=len(self._data["samples"]), observation=current))
        if self.ready:
            old = self._data["roles"][role]
            if role == POSE:
                for tid, name in old["threads"].items():
                    if name == "ZMQbg/IO/0":
                        check("I/O thread", True, src.thread_name(pid, tid) == name)
            for key, value in info.items():
                check(key, old[key], value)
        else:
            info["threads"] = src.threads(pid)
            if role == POSE:
                check("ZMQbg/IO/0 thread", True, "ZMQbg/IO/0" in info["threads"].values())
            self._data["roles"][role] = info
        return pipes

    def _inspect(self):
        self._launch()
        src = self.source
        births = self._data["births"] if self.ready else self._discover()
        self._data["births"] = births
        self.role, self.pid = "launch", self.leader.pid
        peers = src.peers(self.pid)
        links = set()
        for role, birth in births.items():
            self.role, self.pid = role, birth["pid"]
            current = src.birth(self.pid)
            check("launch parent", self.leader.pid, current["ppid"])
            check("writer identity", birth, current)
            try:
                pipes = self._writer(role, birth, peers)
            except OSError:
                # Distinguish an exit or PID race from a lost observation.
                check("writer race", birth, src.birth(self.pid))
                raise
            for link, _ in pipes.values():
                check("shared output pipe", False, link in links)
                links.add(link)
        self._check_children(births)
        if not self.ready:
            for role, items in self.objects.items():
                self.role, self.pid = role, births[role]["pid"]
                for obj in items.values():
                    path = Path(obj["path"])
                    check("file changed during attestation", self.files[path], stamp(regular(path)))
        for role, birth in births.items():
            self.role, self.pid = role, birth["pid"]
            check("writer race", birth, src.birth(self.pid))
        self._launch()
        return {r: b["pid"] for r, b in births.items()}


class Writers(_Audit):
    """Construct before dispatch using the same validated plan and runtime as supervise."""

    def __init__(self, rt, plan):
        super().__init__(rt, plan, Linux())
