"""One window of W3b.4. The model still owns every candidate scheduling decision."""
from copy import deepcopy

from .calibration import validate_record
from .calibration_output import Stop
from .calibration_stats import reduce_record
from .candidate_model import FAST, GROUPS, Model, Sample
from .candidate_policy import visibility
from .candidate_space import natural
from .host_observer import HostObserver
from .host_sources import LinuxSources, read

FULL = "full"
FREQUENT, EXPENSIVE = GROUPS
COMPONENTS = {FULL: ("visibility", "inventory", "locks", "database", "units",
                     "filesystem", "devices"), FREQUENT: FAST, EXPENSIVE: ("inventory", "units")}


def tiers(condition):
    return tuple(GROUPS) if condition in "BD" else (FULL,)


class Collector:
    """Constructed inside a worker. No imported records or alternate host readers."""

    def __init__(self, tier, directory, fixture, reference, synthetic=None):
        self.tier, self.fixture, self.reference = tier, fixture, reference
        outputs = {"fixture": fixture}
        self.live = synthetic is None
        if self.live:
            if tier == FULL:
                self.observer = HostObserver(directory, outputs, host_pid_ns=reference)
            else:
                self.reader = LinuxSources(directory, outputs)
        else:
            self.reader = synthetic(directory, outputs)
            if tier == FULL:
                self.observer = HostObserver.synthetic(self.reader, host_pid_ns=reference)

    def collect(self, walk):
        self.fixture.duration = None
        if self.tier == FULL:
            record = self.observer.sample(walk=walk)
        else:
            src = self.reader
            if self.live and type(src) is not LinuxSources:
                raise Stop("invalid_provenance")
            raw, costs = {}, {}
            record = dict(source="linux" if self.live else "synthetic",
                          observation_only=True, host_pid_ns=self.reference,
                          epoch_ns=src.wall(), raw=raw, costs=costs)
            for name in COMPONENTS[self.tier]:
                args = ((walk,) if name == "filesystem" else
                        (raw["filesystem"],) if name == "devices" else ())
                start = src.mono()
                raw[name] = read(getattr(src, name), *args)
                costs[name] = dict(start_ns=start, end_ns=src.mono())
            # No additional MainPID reads without an independently reviewed binding.
            if self.tier == EXPENSIVE:
                record["role_proof"] = "unavailable_no_binding"
        record["walk_ns"] = self.fixture.duration
        return record


def check_record(record, tier, source, reference, start, end):
    validate_record({"findings": {}} | record, source, reference)
    expected = COMPONENTS[tier]
    if (set(record["raw"]) != set(expected) or set(record["costs"]) != set(expected)
            or not natural(record["epoch_ns"])
            or any(not isinstance(v, dict) for v in record["raw"].values())):
        raise Stop("invalid_component_set")
    cursor = start
    for name in expected:
        cost = record["costs"][name]
        if not cursor <= cost["start_ns"] <= cost["end_ns"] <= end:
            raise Stop("clock_regression")
        cursor = cost["end_ns"]
    if tier == FULL and not start <= record["start_ns"] <= record["end_ns"] <= end:
        raise Stop("clock_regression")


class Adapter:
    """Reserve a model job now. Publish only after a validated transport receipt."""

    def __init__(self, generation, origin, reference):
        self.generation = generation
        self.model = Model(origin, reference, self.reserve)

    @staticmethod
    def reserve(tier, due, now):
        # The inventory placeholder lets Model._lose_inventory mark an in-flight
        # scope break, even if agreement is restored before the reply arrives.
        return 2**63 - 1, {"inventory": {}} if tier == EXPENSIVE else {}

    def tick(self, now, epoch):
        row = self.model.tick(now, epoch, self.generation)
        return dict(row, snapshot=compact(row["snapshot"]), epoch_ns=epoch)

    def publish(self, job, raw, receipt, epoch):
        model = self.model
        tier = job["tier"]
        pending = model.pending.get(tier)
        if (job["generation"] != self.generation or not pending
                or pending.scheduled_ns != job["scheduled_ns"]):
            raise Stop("stale_reply")
        start = job["start_ns"]
        if not pending.started_ns <= start <= receipt:
            raise Stop("clock_regression")
        values = deepcopy(raw)
        if tier == EXPENSIVE:
            model.last_expensive = start
            if pending.raw["inventory"].get("error") == "scope_discontinuity":
                values["inventory"] = dict(error="scope_discontinuity")
        invalid = tier in model.invalidated
        model.pending[tier] = Sample(pending.scheduled_ns, start, receipt, values)
        snapshot = model.view(receipt, epoch)
        if (not invalid and tier == EXPENSIVE and
                model.latest[tier].raw["inventory"].get("error") == "scope_discontinuity"):
            job["inventory_invalidated"] = True
        job["invalidated"] = invalid
        return compact(snapshot)


def compact(view):
    """No inventory, process list or PID-keyed deltas in cached summaries."""
    maintenance = view["maintenance"]
    return dict(at_ns=view["at_ns"], pending=view["pending"], visibility=view["visibility"],
                components={k: {n: v for n, v in field.items() if n != "value"}
                            for k, field in view["components"].items()},
                maintenance={k: sorted(set(v)) if isinstance(v, list) else v
                             for k, v in maintenance.items() if k not in ("markers", "owners")})


def frozen_view(record):
    scope = visibility(record["raw"], record["host_pid_ns"])
    maintenance = record["findings"]["maintenance"]
    current = maintenance["current"]
    return dict(at_ns=record["end_ns"], visibility=scope, reduction=reduce_record(record),
                maintenance=dict(state=current["state"], gaps=current["gaps"],
                                 coverage="UNKNOWN" if current["gaps"] else "observed",
                                 positive=sorted({s.split(":")[-1] for s in current["signals"]}),
                                 changes=maintenance["transitions"]["signals"]))
