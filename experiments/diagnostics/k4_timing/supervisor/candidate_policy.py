"""Inference on usable W3a-shaped components only. No readers or eligibility."""
from dataclasses import dataclass

from .candidate_space import directory_id, natural
from .host_observer import UNKNOWN, device_changes, failed, package_markers
from .host_sources import DATABASE, LOCKS, MARKERS, SERVICES, TIMERS

RESIDENT = SERVICES[-1]


@dataclass(frozen=True)
class Role:
    """Sanitized, separately attested facts for the unit MainPID in one inventory."""
    pid: int
    before_ticks: int
    after_ticks: int
    unit: str
    invocation: str
    executable_verified: bool

    def __post_init__(self):
        if (self.unit not in SERVICES or self.invocation not in ("shutdown-wait", "other")
                or type(self.executable_verified) is not bool
                or not all(map(natural, (self.pid, self.before_ticks, self.after_ticks)))):
            raise ValueError("invalid sanitized role")


def validate_inventory(rows, start, end):
    """Keep good rows independently. Reject unbound births and bad counter brackets."""
    for pid, row in rows.items():
        if not natural(pid) or not pid:
            raise ValueError("invalid PID")
        if row.keys() - {"pid", "ppid", "started_ticks", "marker", "start_ns", "end_ns",
                         "write_bytes", "owner", "error"}:
            raise ValueError("unexpected process field")
        if failed(row):
            continue
        if (row.get("pid") != pid or not natural(row.get("started_ticks"))
                or not row["started_ticks"]):
            rows[pid] = dict(error="invalid_birth")
            continue
        marker = row.get("marker")
        if not failed(marker) and (not isinstance(marker, str) or marker not in MARKERS | {"other"}):
            row["marker"] = dict(error="invalid_marker")
        if not (natural(row.get("start_ns")) and natural(row.get("end_ns"))
                and start <= row["start_ns"] <= row["end_ns"] <= end):
            row["write_bytes"] = dict(error="invalid_clock")
        elif not failed(row.get("write_bytes")) and not natural(row.get("write_bytes")):
            row["write_bytes"] = dict(error="invalid_counter")
        if row.get("owner") not in ("diagnostic", "external"):
            row["owner"] = UNKNOWN


def device_pair(fs, devices, old_fs, old_devices):
    directory = directory_id(fs)
    if not directory or not devices:
        return dict(state=UNKNOWN, reason="device_or_filesystem_unavailable")
    target = f"{directory[0]}:{directory[1]}"
    direct = "partition" if "partition" in devices else "disk"
    for name, row in devices.items():
        if failed(row):
            continue
        key = row.get("identity", {})
        if (not key.get("dev") or not natural(key.get("inode"))
                or not natural(key.get("diskseq")) or not natural(row.get("sectors_written"))
                or (name == direct and key["dev"] != target)):
            devices[name] = dict(error="invalid_device_sample")
    if not old_fs or old_fs.get("identity") != fs["identity"]:
        old_devices = None
    return device_changes(devices, old_devices or {})


def role_key(raw):
    unit = raw.get("units", {}).get(RESIDENT, {})
    pid = unit.get("MainPID")
    row = raw.get("inventory", {}).get(pid, {})
    proof = raw.get("role")
    birth = row.get("started_ticks")
    entered = unit.get("ActiveEnterTimestampMonotonic")
    if (not failed(unit) and unit.get("LoadState") == "loaded" and unit.get("ActiveState") == "active"
            and unit.get("SubState") == "running" and natural(pid) and pid > 1
            and natural(entered) and entered and natural(birth) and birth
            and not failed(row) and row.get("pid") == pid and row.get("ppid") == 1
            and row.get("marker") == "unattended-upgr"
            and proof == Role(pid, birth, birth, RESIDENT, "shutdown-wait", True)):
        return pid, birth, entered


def problem(value):
    return value["error"] if failed(value) else "missing_or_invalid"


def visibility(raw, reference):
    """Report each gap in its own dimension. Raw components retain individual errors."""
    data = raw.get("visibility", {})
    rows = raw.get("inventory", {})
    gaps = {}
    if not natural(reference) or not reference:
        gaps["reference"] = "missing_independent_reference"
    for key in ("observer_ns", "init_ns"):
        value = data.get(key)
        if not natural(value) or not value:
            gaps[key] = problem(value)
        elif value != reference:
            gaps[key] = "mismatch_or_unreferenced"
    depth = data.get("nspid")
    if not isinstance(depth, list) or len(depth) != 1 or not natural(depth[0]) or not depth[0]:
        gaps["nspid"] = "depth_or_visibility"
    mount = data.get("mount", {})
    if not (mount.get("procfs") is True and mount.get("root") is True
            and natural(mount.get("id")) and isinstance(mount.get("limits"), list)
            and not set(mount["limits"]) - {"hidepid=0", "hidepid=off"}):
        gaps["mount"] = mount.get("error", "restricted_or_missing")
    if rows.get(1, {}).get("marker") != "systemd":
        gaps["pid1"] = "missing_systemd"
    if not any(row.get("marker") == "systemd-journal" for row in rows.values()):
        gaps["journal"] = "missing_journald"
    ids = [row for row in rows.values() if not failed(row)]
    markers = sum(isinstance(row.get("marker"), str) for row in ids)
    counters = sum(natural(row.get("write_bytes")) for row in ids)
    if not rows or len(ids) != len(rows):
        gaps["identities"] = "missing_process_identity"
    if not rows or markers != len(rows):
        gaps["markers"] = "incomplete_markers"
    return dict(reference=reference, observer=data.get("observer_ns"), init=data.get("init_ns"),
                gaps=gaps, listed=len(rows) if "inventory" in raw else None,
                identities=len(ids), markers=markers, counters=counters,
                counter_coverage="observed" if rows and counters == len(rows) else UNKNOWN,
                between_polls=UNKNOWN)


def stamp_ok(item):
    key = item.get("file_id")
    return (not failed(item) and isinstance(key, list) and len(key) == 3
            and all(map(natural, key)) and natural(item.get("size"))
            and natural(item.get("ctime_ns")))


def maintenance(raw, earlier, scope, epoch_ns):
    """Earlier maps each component to its own preceding compatible sample."""
    units = raw.get("units", {})
    rows = raw.get("inventory", {})
    markers = package_markers(rows)
    gaps = list(scope["gaps"])
    active, scheduled, changes, owners = [], [], [], []
    for group, keys in (("database", DATABASE), ("locks", LOCKS)):
        for name in keys:
            old = earlier.get(group, {}).get(name, {})
            new = raw.get(group, {}).get(name, {})
            if not stamp_ok(new) or (group == "locks" and not isinstance(new.get("holders"), list)):
                gaps.append(name + ":" + problem(new))
                continue
            if not stamp_ok(old) or (group == "locks" and not isinstance(old.get("holders"), list)):
                gaps.append("baseline:" + name)
            elif new != old:
                changes.append(name)
                if group == "database":
                    active.append("metadata:" + name)
                else:
                    gaps.append("lock_transition:" + name)
            if group != "locks":
                continue
            for holder in new["holders"]:
                active.append("held:" + name)
                pid = holder.get("pid")
                ticks = rows.get(pid, {}).get("started_ticks")
                birth = holder.get("birth", {})
                matched = (natural(ticks) and ticks and birth.get("pid") == pid
                           and birth.get("started_ticks") == ticks)
                owners.append((name, pid, ticks if matched else UNKNOWN))
                if not matched:
                    gaps.append("owner:" + name)
    for name in TIMERS:
        timer = units.get(name, {})
        due = timer.get("next_epoch_ns")
        if (not failed(timer) and timer.get("LoadState") == "loaded"
                and timer.get("ActiveState") == "active"
                and timer.get("SubState") == "waiting" and natural(due) and due > epoch_ns):
            scheduled.append(name)
        else:
            gaps.append(name + ":" + timer.get("error", "missing_or_stale_timer"))

    current = role_key(raw)
    verified = current is not None and current == role_key(earlier)
    for name in SERVICES:
        unit = units.get(name, {})
        state = unit.get("ActiveState")
        if unit.get("LoadState") != "loaded" or failed(unit):
            gaps.append(name + ":" + problem(unit))
        elif state in ("active", "activating", "reloading", "deactivating"):
            if name != RESIDENT:
                active.append(name)
                if unit.get("SubState") == "dead" or not natural(unit.get("MainPID")):
                    gaps.append("inconsistent:" + name)
            elif not verified:
                gaps.append("unverified_resident")
        elif not (state == "inactive" and unit.get("SubState") == "dead"
                  and natural(unit.get("MainPID")) and unit["MainPID"] == 0):
            gaps.append("inconsistent:" + name)
    if "role" in raw and current is None:
        gaps.append("inconsistent_role")
    for pid, birth, label in markers:
        if not verified or (pid, birth) != current[:2]:
            gaps.append("ambiguous_marker:" + label)
    state = ("ACTIVE" if active else UNKNOWN if gaps else
             "RESIDENT_IDLE" if verified else "NONE_OBSERVED")
    return dict(state=state, coverage=UNKNOWN if gaps else "observed", gaps=gaps,
                positive=active, scheduled=scheduled, markers=markers, owners=owners,
                changes=changes, role_verified=verified, transaction=UNKNOWN)
