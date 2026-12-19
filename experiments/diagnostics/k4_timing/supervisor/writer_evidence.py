"""Pure W4a translation of synthetic W1 snapshots. No process access or wait inference."""
from ..shutdown import WRITERS
from .candidate_space import natural
from .reservation_fs import RUN, require
from .review_plan import canonical
from .writer_proc import REQUIRED

MAX_SNAPSHOTS = 8
W1_FIELDS = {"source", "run", "leader", "roles", "births", "candidates", "samples",
             "bindings", "binding_history", "failure"}


def positive(value):
    return natural(value) and value > 0


def birth(row):
    require(type(row) is dict and row.keys() == {"pid", "ppid", "started_ticks"}
            and all(map(positive, row.values())), "invalid observed birth")
    return row


def translate(snapshot, binding, previous=None):
    """Project only observed candidates and births into shutdown.audit's input shape."""
    require(type(snapshot) is dict and not snapshot.keys() - W1_FIELDS
            and snapshot["source"] == "synthetic" and snapshot["run"] == RUN, "W1 source/run")
    samples, failure = snapshot["samples"], snapshot["failure"]
    require(type(samples) is list and 0 < len(samples) <= MAX_SNAPSHOTS, "W1 sample bound")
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
        history = previous.get("binding_history", [])
        require(canonical(snapshot.get("binding_history", [])[:len(history)])
                == canonical(history), "rewritten binding history")

    history = snapshot.get("binding_history", [])
    require(type(history) is list and ("bindings" in snapshot) == bool(history), "binding history")
    last = -1
    for entry in history:
        index = entry["sample"]
        require(natural(index) and last < index < len(samples)
                and (last != -1 or index == 0), "binding sample")
        if previous is not None and index < len(previous["samples"]):
            require(entry in previous["binding_history"], "backdated binding")
        observation = entry["observation"]
        require(observation.keys() == {"stat", "symbols", "transport", "provider"}
                and REQUIRED <= set(observation["symbols"]), "missing W1 binding")
        last = index
    if history:
        require(canonical(history[-1]["observation"]) == canonical(snapshot["bindings"]),
                "binding observation")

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
        if role == "pose_bridge":
            fields.add("receiver")
            require("ZMQbg/IO/0" in info["threads"].values()
                    and info["receiver"]["path"].endswith(f'/receiver-{info["pid"]}.csv.partial'),
                    "W1 pose receiver")
        require(info.keys() == fields and info["pipes"].keys() == {"1", "2"}
                and info["objects"]["exe"]["path"] == info["exe"]
                and str(info["pid"]) in info["threads"], "incomplete W1 role")
        observed = {k: info[k] for k in ("pid", "ppid", "started_ticks")}
        require(role in births and birth(observed) == births[role]
                and info["started_ticks"] >= leader["started_ticks"]
                and info["owner_verified"] is True and info["launch_role"] == "sim",
                "writer role identity")
    if failure is None or phase == "continuity":
        require(leader and roles.keys() == births.keys() == candidates.keys() == WRITERS.keys()
                and history, "incomplete W1 identification")
    # Discovery may have stopped before W1 published any births. No invented rows.
    return dict(roles=candidates, processes=sorted(processes, key=lambda p: p["pid"]))


def findings(snapshot, teardown, operation):
    """Keep supplied waits separate from W1 identities and supervisor leader status."""
    require(type(teardown) is dict and teardown.keys() == {
        "source", "operation", "run", "acquisition_error", "teardown_errors",
        "leader_exit", "native"} and teardown["source"] == "synthetic"
        and teardown["run"] == RUN and teardown["operation"] == operation, "teardown binding")
    error, errors = teardown["acquisition_error"], teardown["teardown_errors"]
    require((error is None or type(error) is str and error)
            and type(errors) is list and all(type(e) is str and e for e in errors),
            "teardown errors")
    issues = []
    if snapshot and snapshot["failure"] is not None:
        issues.append("W1 " + snapshot["failure"]["field"])
    if error:
        issues.append(error)
    issues.extend(errors)
    if snapshot is None:
        issues.append("no W1 observations")
    elif snapshot["failure"] is None and len(snapshot["samples"]) < 2:
        issues.append("no W1 continuity")
    leaders = teardown["leader_exit"]
    require(type(leaders) is dict and leaders.keys() <= {"sim", "record", "explore"}
            and all(v is None or type(v) is int for v in leaders.values()), "leader exits")
    for role in sorted(leaders.keys() | {"sim"}):
        if leaders.get(role) != 0:
            issues.append(role + " leader exit nonzero or unknown")
    waits = teardown["native"]
    require(type(waits) is dict and waits.keys() <= WRITERS.keys(), "native waits")
    births = (snapshot or {}).get("births", {})
    for role in WRITERS:
        if role in waits:
            row = waits[role]
            require(type(row) is dict and row.keys() == {"pid", "started_ticks", "returncode"}
                    and role in births and all(positive(row[k]) and row[k] == births[role][k]
                                                for k in ("pid", "started_ticks"))
                    and (row["returncode"] is None or type(row["returncode"]) is int),
                    "unbound native wait")
        if waits.get(role, {}).get("returncode") != 0:
            issues.append(role + " child exit nonzero or unknown")
    return issues
