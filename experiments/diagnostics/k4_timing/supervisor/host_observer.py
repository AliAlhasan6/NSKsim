"""One observation at a time. Evidence states concern individual signals only."""
from copy import deepcopy

from .host_sources import DATABASE, LOCKS, SERVICES, TIMERS, LinuxSources, read

CLEAR, ACTIVE, UNKNOWN = "CLEAR", "ACTIVE", "UNKNOWN"


def failed(value):
    return isinstance(value, dict) and "error" in value


def finding(active, gaps):
    return dict(state=ACTIVE if active else UNKNOWN if gaps else CLEAR,
                signals=active, gaps=gaps)


def visibility(raw, expected_ns):
    data = raw["visibility"]
    rows = raw["inventory"]
    gaps = []
    restricted = []
    if failed(data):
        gaps.append("visibility_unavailable")
    else:
        for name, value in data.items():
            if failed(value):
                gaps.append(name)
        if not expected_ns:
            gaps.append("unverified_host_namespace")
        namespaces = {n for n in (data["observer_ns"], data["init_ns"]) if not failed(n)}
        if expected_ns:
            namespaces.add(expected_ns)
        if len(namespaces) > 1 or (not failed(data["nspid"]) and len(data["nspid"]) > 1):
            restricted.append("pid_namespace")
        mount = data["mount"]
        if not failed(mount) and (not mount["root"] or not mount["procfs"] or
                                  set(mount["limits"]) - {"hidepid=0", "hidepid=off"}):
            restricted.append("proc_mount")
    if failed(rows):
        gaps.append("inventory_unavailable")
        rows = {}
    if rows.get(1, {}).get("marker") != "systemd":
        gaps.append("pid1_systemd")
    if not any(row.get("marker") == "systemd-journal" for row in rows.values()):
        gaps.append("journald")
    identities = [row for row in rows.values() if not failed(row)]
    markers = sum(not failed(row["marker"]) for row in identities)
    counters = sum(not failed(row["write_bytes"]) for row in identities)
    if markers != len(rows):
        gaps.append("incomplete_inventory")
    return dict(**finding(restricted, gaps), listed=len(rows), identities=len(identities),
                counters=counters, markers=markers, complete=len(rows) == markers == counters
                and not (gaps or restricted))


def package_markers(rows):
    if failed(rows):
        return []
    return sorted((pid, row["started_ticks"], row["marker"]) for pid, row in rows.items()
                  if not failed(row) and isinstance(row["marker"], str)
                  and row["marker"] not in ("systemd", "systemd-journal", "other"))


def unit_signals(units, epoch_ns):
    signals, gaps, scheduled = [], [], []
    for name in SERVICES + TIMERS:
        unit = units.get(name, {})
        if unit.get("LoadState") != "loaded":
            gaps.append(name)
            continue
        state = unit["ActiveState"]
        if state == "inactive" and unit["SubState"] == "dead":
            continue
        if name in TIMERS:
            if state == "active" and unit["SubState"] == "waiting":
                if unit.get("next_epoch_ns", 0) > epoch_ns:
                    scheduled.append(name)
                else:
                    gaps.append("missing_or_stale_schedule:" + name)
            else:
                gaps.append(name)
        elif state in ("activating", "active", "deactivating", "reloading"):
            signals.append(name)
        else:
            gaps.append(name)
    return signals, gaps, scheduled


def maintenance(raw, previous, scope, epoch_ns, prior_gaps):
    """Separate present indicators from evidence of changes between polls."""
    signals, gaps, scheduled = unit_signals(raw["units"], epoch_ns)
    if scope["state"] != CLEAR:
        gaps.append("host_scope")
    rows = raw["inventory"]
    markers = package_markers(rows)
    signals.extend(f"marker:{pid}:{marker}" for pid, _, marker in markers)
    owners = {}
    for name in LOCKS:
        lock = raw["locks"].get(name)
        if not lock or failed(lock):
            gaps.append(name)
            continue
        owners[name] = []
        for holder in lock["holders"]:
            signals.append(name)
            pid = holder["pid"]
            ticks = rows.get(pid, {}).get("started_ticks")
            if ticks is None or ticks != holder.get("birth", {}).get("started_ticks"):
                gaps.append("unknown_lock_owner:" + name)
                ticks = None
            owners[name].append(dict(pid=pid, mode=holder["mode"], observed_ticks=ticks,
                                     correlation=UNKNOWN if ticks is None else "matched"))
    for name in DATABASE:
        if name not in raw["database"] or failed(raw["database"][name]):
            gaps.append(name)

    changes, missing = [], []
    if not previous:
        missing.append("no_baseline")
    else:
        # A negative comparison requires coverage at both endpoints.
        missing.extend(prior_gaps)
        missing.extend(gaps)
        if "host_scope" not in missing and markers != package_markers(previous["inventory"]):
            changes.append("package_markers")
        for group, keys in (("units", SERVICES + TIMERS), ("locks", LOCKS), ("database", DATABASE)):
            for key in keys:
                old, new = previous[group].get(key), raw[group].get(key)
                if not old or not new or failed(old) or failed(new):
                    missing.append(key)
                elif old != new:
                    changes.append(key)
    return dict(current=finding(signals, gaps), scheduled=scheduled, owners=owners,
                transitions=finding(changes, sorted(set(missing))))


def process_changes(rows, earlier):
    if failed(rows) or failed(earlier):
        return dict(state=UNKNOWN, reason="inventory_unavailable")
    if earlier is None:
        return dict(state=UNKNOWN, reason="no_baseline")
    events = {}
    for pid in sorted(rows.keys() | earlier.keys()):
        old, new = earlier.get(pid), rows.get(pid)
        if not old or not new:
            reason = "appeared" if new else "disappeared"
        elif failed(old) or failed(new):
            reason = "identity_unavailable"
        elif old["started_ticks"] != new["started_ticks"]:
            reason = "pid_reused"
        elif failed(old["write_bytes"]) or failed(new["write_bytes"]):
            reason = "counter_unavailable"
        elif new["write_bytes"] < old["write_bytes"]:
            reason = "counter_reset"
        elif (not old["start_ns"] <= old["end_ns"] <= new["start_ns"] <= new["end_ns"]
              or new["end_ns"] <= old["end_ns"]):
            reason = "stale_counter"
        else:
            delta = new["write_bytes"] - old["write_bytes"]
            owner = new["owner"] if old["owner"] == new["owner"] else UNKNOWN
            events[pid] = dict(state=ACTIVE if delta else CLEAR, owner=owner, delta_bytes=delta,
                               interval_ns=new["end_ns"] - old["end_ns"],
                               gap_ns=new["start_ns"] - old["end_ns"])
            continue
        events[pid] = dict(state=UNKNOWN, reason=reason)
    return dict(events=events, attribution=UNKNOWN, reason="between_poll_lifetimes_unobserved")


def filesystem_changes(fs, old):
    if failed(fs) or failed(old):
        return dict(state=UNKNOWN, reason="filesystem_unavailable")
    if not old:
        return dict(state=UNKNOWN, reason="no_baseline")
    if fs["identity"] != old["identity"]:
        return dict(state=UNKNOWN, reason="filesystem_changed")
    if failed(fs["available"]) or failed(old["available"]):
        return dict(state=UNKNOWN, reason="available_unavailable")
    loss = old["available"] - fs["available"]
    before, after = old["allocated"], fs["allocated"]
    if failed(before) or failed(after) or before.keys() != after.keys():
        return dict(state=UNKNOWN, available_loss=loss, reason="unpaired_allocations")
    growth = {k: after[k] - before[k] for k in after}
    residual = loss - sum(growth.values())
    return dict(state=ACTIVE if residual > 0 else CLEAR, available_loss=loss,
                allocation_growth=growth, unattributed=residual)


def device_changes(devices, old):
    if failed(devices) or failed(old):
        return dict(state=UNKNOWN, reason="device_unavailable")
    results = {}
    for name in devices.keys() | old.keys():
        now, before = devices.get(name), old.get(name)
        if failed(now) or failed(before):
            reason = "statistics_unavailable"
        elif not now or not before:
            reason = "no_matching_device"
        elif now["identity"] != before["identity"]:
            reason = "device_changed"
        elif now["sectors_written"] < before["sectors_written"]:
            reason = "counter_reset"
        else:
            delta = now["sectors_written"] - before["sectors_written"]
            results[name] = dict(state=ACTIVE if delta else CLEAR, write_bytes=delta * 512)
            continue
        results[name] = dict(state=UNKNOWN, reason=reason)
    return results


def interpret(raw, prior, expected_ns, epoch_ns):
    previous = prior["raw"] if prior else {}
    gaps = prior["gaps"] if prior else []
    scope = visibility(raw, expected_ns)
    return dict(visibility=scope,
                maintenance=maintenance(raw, previous, scope, epoch_ns, gaps),
                processes=process_changes(raw["inventory"], previous.get("inventory")),
                filesystem=filesystem_changes(raw["filesystem"], previous.get("filesystem")),
                devices=device_changes(raw["devices"], previous.get("devices", {})))


def timing(start, end, prior):
    return dict(start_ns=start, end_ns=end, duration_ns=end-start,
                gap_ns=start-prior["end_ns"] if prior else None,
                interval_ns=end-prior["end_ns"] if prior else None)


class HostObserver:
    """One local stream. Live construction accepts no injected reader or prior record."""

    def __init__(self, directory, outputs, *, host_pid_ns=None):
        self._source = LinuxSources(directory, outputs)
        self._live = True
        self._expected = host_pid_ns
        self._last = None

    @classmethod
    def synthetic(cls, source, *, host_pid_ns=None):
        observer = cls.__new__(cls)
        observer._source = source
        observer._live = False
        observer._expected = host_pid_ns
        observer._last = None
        return observer

    def sample(self, *, verified_owned=(), verified_external=(), walk=False):
        """Pass independently verified (PID, start ticks) pairs for this poll only."""
        src = self._source
        if self._live and type(src) is not LinuxSources:
            raise ValueError("substituted source")
        origin = "linux" if self._live else "synthetic"
        prior = self._last
        if prior and prior["source"] != origin:
            raise ValueError("mixed sources")
        owned, external = set(verified_owned), set(verified_external)
        if owned & external:
            raise ValueError("contradictory ownership")
        start, epoch = src.mono(), src.wall()
        raw, costs = {}, {}

        def measure(name, operation, *args):
            begin = src.mono()
            raw[name] = read(operation, *args)
            old = prior["costs"][name] if prior else None
            costs[name] = timing(begin, src.mono(), old)

        measure("visibility", src.visibility)
        measure("inventory", src.inventory)
        if not failed(raw["inventory"]):
            for pid, row in raw["inventory"].items():
                if not failed(row):
                    key = (pid, row["started_ticks"])
                    row["owner"] = ("diagnostic" if key in owned else
                                    "external" if key in external else UNKNOWN)
        measure("locks", src.locks)
        measure("database", src.database)
        measure("units", src.units)
        measure("filesystem", src.filesystem, walk)
        measure("devices", src.devices, raw["filesystem"])
        findings = interpret(raw, prior, self._expected, epoch)
        baseline = deepcopy(dict(source=origin, raw=raw, costs=costs,
                                 gaps=findings["maintenance"]["current"]["gaps"]))
        record = dict(source=origin, observation_only=True, epoch_ns=epoch, raw=raw,
                      host_pid_ns=self._expected, costs=costs, findings=findings)
        end = src.mono()
        record.update(timing(start, end, prior))
        points = [start]
        for cost in costs.values():
            points.extend((cost["start_ns"], cost["end_ns"]))
        points.append(end)
        stale = prior and (record["gap_ns"] < 0 or record["interval_ns"] <= 0)
        if stale or points != sorted(points):
            record["findings"] = dict(state=UNKNOWN, reason="inconsistent_monotonic_clock")
            self._last = None
        else:
            self._last = dict(baseline, end_ns=end)
        return record
