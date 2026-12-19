"""Two virtual workers. Only an injected, nonblocking offline source supplies data."""
from copy import deepcopy
from dataclasses import dataclass

from .calibration_stats import SECOND
from .candidate_policy import (RESIDENT, Role, device_pair, maintenance, mapping, problem,
                               role_key, stamp_ok, timer_valid, valid_holder, valid_holders,
                               validate_inventory, visibility)
from .candidate_space import filesystem_pair, natural
from .host_observer import UNKNOWN, failed, package_markers, process_changes
from .host_sources import DATABASE, LOCKS, SERVICES, TIMERS

FAST = ("visibility", "filesystem", "devices", "locks", "database")
SLOW = ("inventory", "units", "role")
GROUPS = {"frequent": FAST, "expensive": SLOW}
TTL = {"frequent": 2 * SECOND, "expensive": 12 * SECOND}


@dataclass(frozen=True)
class Sample:
    scheduled_ns: int
    started_ns: int
    completed_ns: int
    raw: dict

    @property
    def bracket(self):
        return self.started_ns, self.completed_ns

    def invalidate_inventory(self):
        for key in ("inventory", "role"):
            if key in self.raw:
                self.raw[key] = dict(error="scope_discontinuity")


def get(sample, name):
    if sample is not None:
        value = sample.raw.get(name)
        if value is not None and not failed(value):
            return value


def marker_changes(rows, earlier, role):
    """Only compare readable labels on compatible births. Keep exits distinct."""
    now = {pid: label for pid, _, label in package_markers(rows)}
    if earlier is None:
        return {"marker_appeared"} if any(not role or pid != role[0] for pid in now) else set()
    before = {pid: label for pid, _, label in package_markers(earlier)}
    changes = set()
    for pid in now.keys() | before.keys():
        if pid not in rows:
            changes.add("marked_process_exit")
        elif pid not in earlier:
            changes.add("marked_process_entry")
        elif failed(rows[pid]) or not isinstance(rows[pid].get("marker"), str):
            continue  # Marker coverage gap, not evidence that the marker went away.
        elif failed(earlier[pid]) or not isinstance(earlier[pid].get("marker"), str):
            changes.add("marker_newly_readable")
        elif rows[pid]["started_ticks"] != earlier[pid]["started_ticks"]:
            continue  # PID reuse has its own trigger.
        elif pid not in before:
            changes.add("marker_appeared")
        elif pid not in now:
            changes.add("marker_disappeared")
        elif before[pid] != now[pid]:
            changes.add("marker_changed")
    return changes


def edges(tier, sample, previous):
    """Level alarms are edge triggered. A changed value is a separate event."""
    alarms, changes = set(), set()
    for key in GROUPS[tier]:
        new, old = get(sample, key), get(previous, key)
        if new is None:
            if key != "role":
                alarms.add(key)
            continue
        if key in ("locks", "database", "units", "visibility") and old is not None and new != old:
            changes.add(key + "_change")
        if key == "locks":
            for name in LOCKS:
                holders = mapping(new.get(name)).get("holders")
                if isinstance(holders, list) and any(map(valid_holder, holders)):
                    alarms.add("held_lock")
        if key == "filesystem" and old and new.get("identity") != old.get("identity"):
            changes.add("filesystem_identity")
        if key == "devices" and old:
            if any(mapping(new.get(k)).get("identity") != mapping(old.get(k)).get("identity")
                   for k in old.keys() | new.keys()):
                changes.add("device_identity")
        if key == "inventory":
            changes.update(marker_changes(new, old, role_key(sample.raw)))
            for pid in new.keys() & (old or {}).keys():
                if (not failed(new[pid]) and not failed(old[pid])
                        and new[pid]["started_ticks"] != old[pid]["started_ticks"]):
                    changes.add("process_identity")
    if tier == "expensive":
        units = get(sample, "units") or {}
        if any(mapping(units.get(k)).get("LoadState") != "loaded" for k in SERVICES + TIMERS):
            alarms.add("unit_visibility")
        for name in SERVICES:
            unit = mapping(units.get(name))
            if unit.get("ActiveState") == "inactive":
                if unit.get("MainPID") != 0 or unit.get("SubState") != "dead":
                    alarms.add("inconsistent:" + name)
            elif name != RESIDENT or not role_key(sample.raw):
                alarms.add("service:" + name)
        if previous and role_key(sample.raw) != role_key(previous.raw):
            changes.add("role_change")
    return alarms, changes


class Model:
    """One window. Call tick for each deadline and view at any intervening virtual time."""

    def __init__(self, origin_ns, reference, source):
        self.origin = self.now = origin_ns
        self.reference, self.source = reference, source
        self.index = 0
        self.stream = None
        self.stopped = False
        self._reset()

    def _reset(self):
        self.pending = {}
        self.invalidated = set()
        self.latest = {}
        self.previous = {}
        self.broken = set()
        self.events = set()
        self.alarms = {name: set() for name in GROUPS}
        self.last_expensive = None
        self.scope_id = None
        self.init_conflict = False
        self.invalid_timers = set()
        self.deltas = {}

    def _break(self, tier):
        self.broken.add(tier)
        if tier in self.pending:
            self.invalidated.add(tier)
        self.previous.pop(tier, None)
        self.latest.pop(tier, None)
        self.deltas.pop(tier, None)
        if tier == "frequent":
            self.scope_id = None
            self._lose_inventory()

    def _lose_inventory(self):
        # A discontinuous proc view invalidates births, including in-flight reads.
        # Keep independent service evidence and its original timestamps.
        for samples in (self.latest, self.pending):
            slow = samples.get("expensive")
            if slow:
                slow.invalidate_inventory()
        if "expensive" in self.latest:
            self.deltas["expensive"] = dict(state=UNKNOWN, reason="scope_discontinuity")

    def _complete(self, tier, sample):
        if tier == "expensive" and self.init_conflict:
            sample.invalidate_inventory()
        if get(sample, "inventory") is not None:
            validate_inventory(sample.raw["inventory"], *sample.bracket)
        previous = self.latest.get(tier)
        if previous and sample.started_ns - previous.started_ns > TTL[tier]:
            previous = None
        alarms, changes = edges(tier, sample, previous)
        if tier == "frequent":
            data = get(sample, "visibility") or {}
            scope = visibility({"visibility": data}, self.reference)
            alarms.update(scope["gaps"].keys() - {"identities", "markers", "pid1", "journal"})
            identity = (data.get("observer_ns"), data.get("nspid"), data.get("mount"))
            if {"observer_ns", "nspid", "mount"} & scope["gaps"].keys():
                identity = None
            # A denial alone leaves local births comparable. After positive
            # contradiction only observed agreement can reopen continuity.
            was_conflicting = self.init_conflict
            if scope["gaps"].get("init_ns") == "contradiction":
                self.init_conflict = True
            elif "init_ns" not in scope["gaps"] and identity is not None:
                self.init_conflict = False
            if (self.init_conflict != was_conflicting
                    or (self.scope_id != identity and "frequent" in self.latest)):
                self._lose_inventory()
            self.scope_id = identity
            for key, names in (("locks", LOCKS), ("database", DATABASE)):
                values = get(sample, key) or {}
                alarms.update(k for k in names if not stamp_ok(values.get(k, {})))
                if key == "locks":
                    alarms.update(k for k in names if not valid_holders(values.get(k)))
            devices = get(sample, "devices")
            fs = get(sample, "filesystem")
            prior_fs = get(previous, "filesystem")
            prior_dev = get(previous, "devices")
            self.deltas[tier] = dict(
                filesystem=filesystem_pair(prior_fs, fs, previous.bracket if previous else None,
                                           sample.bracket),
                devices=device_pair(fs, devices, prior_fs, prior_dev))
        else:
            rows = get(sample, "inventory")
            scope = visibility({"inventory": rows or {}}, self.reference)
            alarms.update(scope["gaps"].keys() & {"identities", "markers", "pid1", "journal"})
            if self.scope_id is None:
                previous = None
            self.deltas[tier] = process_changes(rows, get(previous, "inventory")) if rows else dict(
                state=UNKNOWN, reason="inventory_unavailable")
        self.events.update(changes | (alarms - self.alarms[tier]))
        self.alarms[tier] = alarms
        self.previous[tier], self.latest[tier] = previous, sample
        self.broken.discard(tier)

    def _clock(self, now):
        if self.stopped or not natural(now) or now < self.now:
            self.stopped = True
            self._reset()
            raise ValueError("monotonic regression")
        self.now = now

    def _advance(self, now, epoch):
        self._clock(now)
        if not natural(epoch):
            raise ValueError("invalid epoch")
        for tier, sample in sorted(self.pending.items(), key=lambda pair: pair[1].completed_ns):
            if sample.completed_ns <= now:
                del self.pending[tier]
                if tier in self.invalidated:
                    self.invalidated.remove(tier)
                    continue
                self._complete(tier, sample)
        # A cached schedule can expire between replies. Only a published
        # observation can inform the scheduler, never a pending response.
        slow = self.latest.get("expensive")
        if slow:
            units = get(slow, "units") or {}
            invalid = {name for name in TIMERS if now - slow.started_ns > TTL["expensive"]
                       or not timer_valid(units.get(name), epoch)}
            self.events.update("timer:" + name for name in invalid - self.invalid_timers)
            self.invalid_timers = invalid

    def view(self, now, epoch):
        self._advance(now, epoch)
        raw, prior, states, comparisons = {}, {}, {}, {}
        for tier, names in GROUPS.items():
            sample = self.latest.get(tier)
            age = now - sample.started_ns if sample else None
            for key in names:
                if not sample:
                    state = "missed" if tier in self.broken else "unavailable"
                elif key == "role" and key not in sample.raw:
                    state = "unsampled"
                elif get(sample, key) is None:
                    state = "unavailable"
                elif age > TTL[tier]:
                    state = "stale"
                else:
                    state = "fresh" if now == sample.completed_ns else "cached"
                    raw[key] = get(sample, key)
                    old = get(self.previous[tier], key)
                    if old is not None:
                        prior[key] = old
                    comparisons[tier] = self.deltas[tier]
                states[key] = dict(state=state, age_ns=age,
                                   scheduled_ns=sample.scheduled_ns if sample else None,
                                   started_ns=sample.started_ns if sample else None,
                                   completed_ns=sample.completed_ns if sample else None,
                                   value=sample.raw.get(key) if sample else None)
        scope = visibility(raw, self.reference)
        result = maintenance(raw, prior, scope, epoch)
        for key in ("inventory", "visibility", "database", "locks", "units"):
            field = states[key]
            if field["state"] not in ("fresh", "cached"):
                reason = problem(field["value"], field["state"])
                result["gaps"].append(key + ":" + reason)
        return deepcopy(dict(at_ns=now, components=states, comparisons=comparisons,
                             pending=sorted(self.pending), visibility=scope, maintenance=result))

    def tick(self, now, epoch, stream):
        """Virtual wake. Source(tier, deadline, start) returns (completion, components)."""
        due = self.origin + self.index * SECOND
        if now < due:
            self._clock(now)
            raise ValueError("early tick")
        if not stream:
            raise ValueError("missing stream identity")
        if stream != self.stream:
            self._reset()
            self.stream = stream
            self.events.add("initial")
        self._advance(now, epoch)
        periodic = self.index % 10 == 0
        refresh = self.events and "expensive" not in self.pending and (
            self.last_expensive is None or now - self.last_expensive >= 5 * SECOND)
        self.index += 1
        decisions = {}
        for tier in GROUPS:
            if tier == "expensive" and not (periodic or refresh):
                decisions[tier] = "unsampled"
                continue
            last = self.latest.get(tier)
            if (now >= due + SECOND or tier in self.pending
                    or (last and last.completed_ns > due)):
                decisions[tier] = "missed"
                self._break(tier)
                self.events.add("missed_" + tier)
                continue
            reply = self.source(tier, due, now)
            if not isinstance(reply, (tuple, list)) or len(reply) != 2 or not isinstance(reply[1], dict):
                raise ValueError("invalid source response")
            end, values = reply
            if not natural(end) or end < now:
                self._clock(end)
            if values.keys() - set(GROUPS[tier]):
                raise ValueError("wrong tier")
            if ("role" in values and not isinstance(values["role"], Role)
                    and values["role"] != {"error": "denied"}):
                raise ValueError("unsanitized role evidence")
            values = deepcopy(values)
            for key in values.keys() - {"role"}:
                if not isinstance(values[key], dict):
                    values[key] = dict(error="invalid_component")
            self.pending[tier] = Sample(due, now, end, values)
            decisions[tier] = "started"
            if tier == "expensive":
                self.last_expensive = now
        reasons = sorted(self.events)
        if decisions["expensive"] == "started":
            self.events.clear()
        return dict(scheduled_ns=due, wake_ns=now, decisions=decisions, triggers=reasons,
                    snapshot=self.view(now, epoch))
