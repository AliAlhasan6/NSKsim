"""Pure W4a translation of synthetic W1 snapshots. No process access or wait inference."""
from pathlib import PurePosixPath
import re

from ..shutdown import WRITERS
from .candidate_space import natural
from .reservation_fs import RUN, require
from .review_plan import canonical
from .writer_proc import REQUIRED
from .writers import CLOCK, CLOCK_ROUTE, COMMON, POSE, POSE_ROUTE, ROLES, SIM, SIM_ENV

MAX_SNAPSHOTS = 8
W1_FIELDS = {"source", "run", "leader", "roles", "births", "candidates", "samples",
             "bindings", "binding_history", "failure"}
FAMILIES = dict(core="libgz-sim8", plugin="libgz-sim8-pose-publisher-system",
                bridge="libros_gz_bridge", probe="libk4_timing")
STAMP = {"file_id", "size", "ctime_ns"}


def positive(value):
    return natural(value) and value > 0


def birth(row):
    require(type(row) is dict and row.keys() == {"pid", "ppid", "started_ticks"}
            and all(map(positive, row.values())), "invalid observed birth")
    return row


def absolute(path):
    if type(path) is not str or "\0" in path:
        return False
    p = PurePosixPath(path)
    return p.is_absolute() and p.name and ".." not in p.parts and str(p) == path


def file_id(value):
    return (type(value) is list and len(value) == 3 and all(map(natural, value))
            and positive(value[2]))


def stamp(row):
    return file_id(row["file_id"]) and positive(row["size"]) and natural(row["ctime_ns"])


def check_objects(roles):
    """Compare reported fingerprints and stamps only. Never resolve a supplied path."""
    shared = {}
    paths, identities = {}, {}
    for role, info in roles.items():
        objects = info["objects"]
        keys = COMMON | {"exe"} | ({"core", "plugin"} if role == SIM else {"bridge"})
        require(type(objects) is dict and objects.keys() == keys, "W1 object families")
        stems = set()
        for key, obj in objects.items():
            require(type(obj) is dict and obj.keys() == STAMP | {"path", "sha256", "build_id"}
                    and absolute(obj["path"]) and stamp(obj)
                    and type(obj["sha256"]) is str and type(obj["build_id"]) is str
                    and re.fullmatch("[0-9a-f]{64}", obj["sha256"])
                    and re.fullmatch("(?:[0-9a-f]{2})+", obj["build_id"]), "W1 object identity")
            path = PurePosixPath(obj["path"])
            if key == "exe":
                require(obj["path"] == info["exe"] and (role == SIM or path.name == "parameter_bridge"),
                        "W1 executable")
            else:
                require(path.name.startswith(FAMILIES.get(key, key) + ".so"), "W1 object family")
            stems.add(path.name.split(".so")[0])
            if key in COMMON:
                require(shared.setdefault(key, obj) == obj, "conflicting W1 common object")
            require(paths.setdefault(path, obj) == obj
                    and identities.setdefault(tuple(obj["file_id"]), obj) == obj,
                    "conflicting W1 file identity")
        require(len(stems) == len(keys), "duplicate W1 object family")
        if role == POSE:
            root = PurePosixPath(objects["bridge"]["path"]).parent
            require(PurePosixPath(info["exe"]) == root / "passive/lib/ros_gz_bridge/parameter_bridge",
                    "W1 passive layout")
        if role == CLOCK:
            overlay = PurePosixPath(objects["probe"]["path"]).parent
            require(PurePosixPath(objects["bridge"]["path"]) == overlay / "libros_gz_bridge.so",
                    "W1 clock overlay")
    if POSE in roles and CLOCK in roles:
        for key in ("exe", "bridge"):
            pose, clock = (roles[r]["objects"][key] for r in (POSE, CLOCK))
            require(all(pose[k] != clock[k] for k in ("path", "sha256", "build_id")),
                    "W1 bridge variants")


def descriptor(value):
    return type(value) is str and re.fullmatch("0|[1-9][0-9]*", value)


def check_pipes(roles, failure):
    links, peers = {}, {}
    for role in ROLES:
        if role not in roles:
            continue
        pipes = roles[role]["pipes"]
        require(type(pipes) is dict and pipes.keys() == {"1", "2"}, "W1 outputs")
        for pair in pipes.values():
            require(type(pair) is list and len(pair) == 2, "W1 pipe pair")
            link, fds = pair
            require(type(link) is str and re.fullmatch(r"pipe:\[[0-9]+\]", link)
                    and type(fds) is list and fds
                    and all(map(descriptor, fds)) and sorted(set(fds)) == fds, "W1 pipe peers")
            if link in links:
                # W1 publishes the role before detecting this identification failure.
                require(failure and failure["phase"] == "identify"
                        and failure["field"] == "shared output pipe" and failure["role"] == role
                        and failure["pid"] == roles[role]["pid"] and links[link] == fds
                        and failure["expected"] is False and failure["observed"] is True,
                        "shared W1 pipe")
            links[link] = fds
            for fd in fds:
                require(peers.setdefault(fd, link) == link, "conflicting W1 peer")


def check_inventory(role, info):
    argv, threads = info["argv"], info["threads"]
    env = SIM_ENV | ({"SERVICE_DIR", "LD_DEBUG", "LD_DEBUG_OUTPUT"} if role == POSE else set())
    require(info["env_keys"] == sorted(env) and type(threads) is dict
            and str(info["pid"]) in threads and all(map(descriptor, threads))
            and all(type(v) is str and v for v in threads.values()), "W1 writer inventory")
    require(type(argv) is list and argv and all(type(a) is str for a in argv), "W1 argv")
    if role == SIM:
        world = argv[0].removeprefix("gz sim -s -r ")
        require(len(argv) == 1 and world != argv[0] and absolute(world)
                and world.endswith("/worlds/gen/room_74.sdf"), "W1 simulator argv")
    elif role == CLOCK:
        require(argv[:-1] == [info["exe"], CLOCK_ROUTE, "--ros-args", "-r",
                              "__node:=clock_bridge", "--params-file"]
                and re.fullmatch(r"/tmp/launch_params_\w+", argv[-1]), "W1 clock argv")
    else:
        require(argv[0] == info["exe"] and len(argv[1:]) == len(set(argv[1:])) == 26
                and POSE_ROUTE in argv and sum(a.startswith("/model/robot_4/pose@") for a in argv) == 1
                and not any(a.startswith("/clock@") for a in argv), "W1 pose argv")
        receiver = info["receiver"]
        require("ZMQbg/IO/0" in threads.values() and receiver.keys() == {"path", "file_id", "fd"}
                and descriptor(receiver["fd"]) and receiver["fd"] not in info["pipes"]
                and file_id(receiver["file_id"]) and absolute(receiver["path"])
                and receiver["path"].endswith(f'/{RUN}/receiver-{info["pid"]}.csv.partial'),
                "W1 pose receiver")


def check_bindings(snapshot, previous):
    history = snapshot.get("binding_history", [])
    require(type(history) is list and ("bindings" in snapshot) == bool(history)
            and (POSE not in snapshot["roles"] or history), "binding history")
    if previous is not None:
        old = previous["binding_history"]
        require(canonical(history[:len(old)]) == canonical(old), "rewritten binding history")
        require(all(entry["sample"] >= len(previous["samples"]) for entry in history[len(old):]),
                "backdated binding")
    roles = snapshot["roles"]
    last, prior = -1, None
    for entry in history:
        index = entry["sample"]
        require(entry.keys() == {"sample", "observation"} and natural(index)
                and last < index < len(snapshot["samples"]) and (prior is not None or index == 0),
                "binding sample")
        obs = entry["observation"]
        require(obs.keys() == {"stat", "symbols", "transport", "provider"}
                and obs["stat"].keys() == STAMP and stamp(obs["stat"])
                and absolute(obs["transport"]) and absolute(obs["provider"]), "W1 binding identity")
        symbols = obs["symbols"]
        require(type(symbols) is list
                and all(type(s) is str and re.fullmatch(r"zmq_\w+", s, re.ASCII) for s in symbols)
                and sorted(set(symbols)) == symbols and REQUIRED <= set(symbols), "missing W1 binding")
        # A failed thread check can leave the binding and only the simulator
        # inventory. The transport is common to every published writer.
        require(all(obs["transport"] == r["objects"]["libgz-transport13"]["path"]
                    for r in roles.values()) and (POSE not in roles or obs["provider"] == roles[POSE]["exe"]),
                "W1 binding objects")
        if prior:
            before, after = prior["stat"], obs["stat"]
            require(after["file_id"] == before["file_id"] and after["size"] >= before["size"]
                    and after != before and set(prior["symbols"]) <= set(symbols),
                    "conflicting W1 binding transition")
        last, prior = index, obs
    if history:
        require(canonical(prior) == canonical(snapshot["bindings"]), "binding observation")


def check_source(snapshot):
    require(type(snapshot) is dict and not snapshot.keys() - W1_FIELDS
            and snapshot.get("source") == "synthetic" and snapshot.get("run") == RUN, "W1 source/run")


def translate(snapshot, binding, previous=None):
    """Project only observed candidates and births into shutdown.audit's input shape."""
    return _translate(snapshot, binding, previous, MAX_SNAPSHOTS)


def _translate(snapshot, binding, previous, sample_limit):
    check_source(snapshot)
    samples, failure = snapshot["samples"], snapshot["failure"]
    require(type(samples) is list and 0 < len(samples) <= sample_limit, "W1 sample bound")
    end = None
    for sample in samples:
        start = sample["start_ns"]
        phase = "identify" if end is None else "continuity"
        gap = None if end is None else start - end
        require(sample.keys() == {"phase", "start_ns", "end_ns", "gap_ns"}
                and sample["phase"] == phase and natural(start) and natural(sample["end_ns"])
                and binding["begin_ns"] <= start <= sample["end_ns"] <= binding["end_ns"]
                and (gap is None or gap >= 0)
                and type(sample["gap_ns"]) is type(gap) and sample["gap_ns"] == gap,
                "W1 sample order")
        end = sample["end_ns"]
    if failure is not None:
        require(type(failure) is dict and failure.keys() == {
            "phase", "at_ns", "role", "pid", "field", "expected", "observed"}
            and failure["phase"] == phase and natural(failure["at_ns"])
            and start <= failure["at_ns"] <= end and type(failure["field"]) is str
            and (failure["pid"] is None or positive(failure["pid"])), "W1 failure")
    if previous is not None:
        old = previous["samples"]
        require(previous["failure"] is None and len(samples) > len(old)
                and canonical(samples[:len(old)]) == canonical(old), "rewritten W1 history")
        for key in ("leader", "candidates", "births", "roles"):
            require(canonical(snapshot.get(key)) == canonical(previous.get(key)), "changed " + key)

    roles = snapshot["roles"]
    candidates = snapshot.get("candidates", {})
    births = snapshot.get("births", {})
    for rows in (roles, candidates, births):
        require(type(rows) is dict and rows.keys() <= WRITERS.keys(), "unexpected W1 role")
    leader = birth(snapshot["leader"]) if "leader" in snapshot else None
    processes = [leader] if leader else []
    for pids in candidates.values():
        require(type(pids) is list and all(map(positive, pids)) and len(set(pids)) == len(pids),
                "candidate list")
    for role, row in births.items():
        child = birth(row)
        require(leader and child["ppid"] == leader["pid"] and candidates.get(role) == [child["pid"]]
                and child["pid"] not in [p["pid"] for p in processes], "writer parent or candidate")
        processes.append(child)
    for role, info in roles.items():
        fields = {"pid", "ppid", "started_ticks", "argv", "exe", "pipes", "objects",
                  "owner_verified", "launch_role", "env_keys", "threads"}
        if role == POSE:
            fields.add("receiver")
        require(info.keys() == fields, "incomplete W1 role")
        observed = {k: info[k] for k in ("pid", "ppid", "started_ticks")}
        require(role in births and birth(observed) == births[role]
                and info["started_ticks"] >= leader["started_ticks"]
                and info["owner_verified"] is True and info["launch_role"] == "sim",
                "writer role identity")
        check_inventory(role, info)
    check_objects(roles)
    check_pipes(roles, failure)
    check_bindings(snapshot, previous)
    if failure is None or phase == "continuity":
        require(leader and roles.keys() == births.keys() == candidates.keys() == WRITERS.keys()
                and snapshot.get("binding_history"), "incomplete W1 identification")
    # Discovery may have stopped before W1 published any births. No invented rows.
    return dict(roles=candidates, processes=sorted(processes, key=lambda p: p["pid"]))


def writer_issues(snapshot):
    if snapshot and snapshot["failure"] is not None:
        return ["W1 " + snapshot["failure"]["field"]]
    return []


def check_teardown_source(teardown, operation):
    require(type(teardown) is dict and teardown.get("source") == "synthetic"
            and teardown.get("run") == RUN and teardown.get("operation") == operation
            and teardown.keys() <= {"source", "operation", "run", "acquisition_error",
                                    "teardown_errors", "leader_exit", "native"}, "teardown binding")


def bound_wait(row, birth):
    return (birth is not None and type(row) is dict
            and row.keys() == {"pid", "started_ticks", "returncode"}
            and all(positive(row[k]) and row[k] == birth[k] for k in ("pid", "started_ticks"))
            and (row["returncode"] is None or type(row["returncode"]) is int))


def collect_teardown(snapshot, teardown, issues):
    """Keep independently valid findings even if another field fails validation."""
    error, errors = teardown.get("acquisition_error"), teardown.get("teardown_errors")
    if type(error) is str and error:
        issues.append(error)
    if type(errors) is list:
        issues.extend(e for e in errors if type(e) is str and e)
    if snapshot is None:
        issues.append("no W1 observations")
    elif snapshot["failure"] is None and len(snapshot["samples"]) < 2:
        issues.append("no W1 continuity")
    leaders = teardown.get("leader_exit")
    known = {"sim", "record", "explore"}
    if type(leaders) is dict:
        for role in sorted((leaders.keys() & known) | {"sim"}):
            code = leaders.get(role)
            if code is None or type(code) is int and code != 0:
                issues.append(role + " leader exit nonzero or unknown")
    waits = teardown.get("native")
    births = (snapshot or {}).get("births", {})
    invalid = False
    if type(waits) is dict:
        for role in WRITERS:
            if role in waits and not bound_wait(waits[role], births.get(role)):
                invalid = True
            elif waits.get(role, {}).get("returncode") != 0:
                issues.append(role + " child exit nonzero or unknown")

    require("acquisition_error" in teardown and (error is None or type(error) is str and error)
            and type(errors) is list and all(type(e) is str and e for e in errors),
            "teardown errors")
    require(type(leaders) is dict and leaders.keys() <= known
            and all(v is None or type(v) is int for v in leaders.values()), "leader exits")
    require(type(waits) is dict and waits.keys() <= WRITERS.keys(), "native waits")
    require(not invalid, "unbound native wait")
