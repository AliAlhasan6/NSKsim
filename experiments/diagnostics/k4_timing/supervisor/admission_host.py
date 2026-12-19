"""Pure W3c.1 interpretation of an ordered W3b publication stream."""
from dataclasses import dataclass

from . import storage
from .admission import Binding, PASS, BLOCK, UNKNOWN, QUALIFIED
from .calibration import reference
from .calibration_output import Stop
from .calibration_stats import SECOND
from .candidate_model import GROUPS, TTL, get
from .candidate_policy import Role, maintenance as indicators, mapping, timer_valid
from .candidate_space import directory_id, natural
from .comparison_adapter import Adapter
from .comparison_output import PREFERRED
from .host_sources import TIMERS


@dataclass(frozen=True)
class Wake:
    at_ns: int
    epoch_ns: int | None


@dataclass(frozen=True)
class Reply:
    generation: str
    tier: str
    scheduled_ns: int
    start_ns: int
    at_ns: int  # decoded receipt, never collection end
    epoch_ns: int | None
    raw: dict


@dataclass(frozen=True)
class Window:
    binding: Binding
    origin_ns: int
    events: tuple
    now_ns: int
    epoch_ns: int | None
    entry_boot: str | None
    epoch_reliable: bool = True


@dataclass(frozen=True)
class HelperProof:
    role: Role
    unit_definition: bool
    membership: bool
    script_identity: bool


@dataclass(frozen=True)
class Writer:
    """Independent, birth-bound activity evidence for the assessed interval."""
    pid: int
    started_ticks: int
    kind: str


def valid_boot(value):
    try:
        # Validate just the UUID grammar independently of namespace availability.
        reference(value, 1, value)
        return True
    except ValueError:
        return False


def positive(value):
    return natural(value) and value > 0


def components(event):
    raw = event.raw
    if (event.tier not in GROUPS or type(raw) is not dict
            or raw.keys() - set(GROUPS[event.tier])
            or any(type(v) is not dict for k, v in raw.items() if k != "role")):
        raise ValueError("invalid publication")
    if event.tier == "expensive":
        raw = dict(raw)
        raw.setdefault("inventory", {"error": "missing"})
        proof = raw.pop("role", None)
        if proof is not None:
            if type(proof) is not HelperProof or type(proof.role) is not Role:
                raise ValueError("unsanitized proof")
            if all(x is True for x in (proof.unit_definition, proof.membership,
                                       proof.script_identity)):
                raw["role"] = proof.role
            else:
                raw["role"] = {"error": "denied"}
    return raw


def contradiction(raw, namespace):
    data = mapping(raw.get("visibility"))
    seen = {n for n in (namespace, data.get("observer_ns"), data.get("init_ns")) if positive(n)}
    depth = data.get("nspid")
    return len(seen) > 1 or (type(depth) is list and len(depth) > 1 and all(map(positive, depth)))


class WallClock:
    """Track ordered epochs separately from the model's monotonic clock."""

    def __init__(self, reliable):
        self.previous = None
        self.issues = [] if reliable is True else [("window", "uncertain")]

    def read(self, epoch, location):
        if not natural(epoch):
            self.issues.append((location, "missing" if epoch is None else "invalid"))
            # The frozen model needs a numeric epoch. Keep replay moving for
            # independent observations, but withhold all timer conclusions.
            return self.previous or 0
        if self.previous is not None and epoch < self.previous:
            self.issues.append((location, "regression", self.previous, epoch))
        self.previous = epoch
        return epoch


def invalidated_signals(raw, event, prior):
    """Only independent indicators, never inventory, helper proof or timer clearance."""
    earlier = {}
    if prior and 0 <= event.start_ns - prior.started_ns <= TTL["frequent"]:
        earlier["database"] = get(prior, "database")
    values = {key: mapping(raw.get(key)) for key in ("locks", "database", "units")}
    facts = indicators(values, earlier, {"gaps": []}, 0)
    return sorted({name for name in facts["positive"]
                   if "inconsistent:" + name not in facts["gaps"]})


def next_deadline(origin, event):
    """The next mandatory grid point, including after an off-grid refresh."""
    period = SECOND if event.tier == "frequent" else 10 * SECOND
    return origin + ((event.scheduled_ns - origin) // period + 1) * period


def replay(m, expected, window, known):
    """Use the accepted scheduler and tier baselines. Latch observed hazards until review."""
    if type(window.events) is not tuple or not natural(window.origin_ns):
        raise ValueError("invalid stream")
    ns = expected.namespace if positive(expected.namespace) else None
    adapter = Adapter(expected.generation, window.origin_ns, ns)
    wall = WallClock(window.epoch_reliable)
    prior = None
    invalidated = []
    overdue = None
    signals = set()
    faults = set()
    conflict = False
    breaches = []
    residuals = []
    previous = window.origin_ns
    if previous < expected.begin_ns:
        faults.add("outside_interval")
    for index, event in enumerate(window.events):
        if type(event) not in (Wake, Reply) or not natural(event.at_ns):
            raise ValueError("invalid event")
        if not previous <= event.at_ns <= window.now_ns:
            faults.add("clock_regression")
            break
        previous = event.at_ns
        epoch = wall.read(event.epoch_ns, index)
        try:
            if type(event) is Wake:
                tick = adapter.tick(event.at_ns, epoch)
                if tick["decisions"]["frequent"] == "started":
                    # Preserve the last accepted comparator at dispatch. A
                    # subsequent miss drops it from the ordinary model.
                    prior = adapter.model.latest.get("frequent")
                if "missed" in tick["decisions"].values():
                    faults.add("missed")
                continue
            if (not natural(event.start_ns) or not natural(event.scheduled_ns)
                    or event.start_ns >= event.scheduled_ns + SECOND):
                faults.add("invalid_start")
                break
            if not expected.begin_ns <= event.scheduled_ns <= event.at_ns <= expected.end_ns:
                faults.add("outside_interval")
                continue
            raw = components(event)
            job = dict(generation=event.generation, tier=event.tier, scheduled_ns=event.scheduled_ns,
                       start_ns=event.start_ns)
            # publish checks generation, outstanding token and start/receipt
            # order before any component may contribute an adverse finding.
            view = adapter.publish(job, raw, event.at_ns, epoch)
            mismatch = contradiction(raw, ns)
            conflict |= mismatch
            stop = None
            if event.tier == "frequent":
                fs = mapping(raw.get("filesystem"))
                free = fs.get("available")
                if (natural(free) and storage.decision(free, "active") in ("stop", "breach")
                        and isinstance(fs.get("identity"), dict) and directory_id(fs)):
                    stop = free
                    breaches.append((event.at_ns, free))
            deadline = next_deadline(window.origin_ns, event)
            if job["invalidated"] or event.at_ns > deadline:
                faults.add("invalidated")
                if not job["invalidated"]:
                    # The next wake will break the baseline (completed > due).
                    # Do not expose the transient monitoring view before then.
                    overdue = max(overdue or 0, deadline)
                late_signals = invalidated_signals(raw, event, prior)
                signals.update(late_signals)
                reason = "missed_while_pending" if job["invalidated"] else "past_deadline"
                invalidated.append(dict(tier=event.tier, scheduled_ns=event.scheduled_ns,
                                        start_ns=event.start_ns, receipt_ns=event.at_ns,
                                        epoch_ns=event.epoch_ns, reason=reason,
                                        namespace_conflict=mismatch, stop_bytes=stop,
                                        maintenance=late_signals))
                continue
            signals.update(view["maintenance"]["positive"])
            if event.tier == "frequent":
                pair = adapter.model.deltas["frequent"]["filesystem"]
                if pair.get("unattributed", 0) > 0:
                    residuals.append((event.at_ns, pair["unattributed"]))
            elif view["components"]["inventory"]["state"] == "fresh":
                deltas = adapter.model.deltas["expensive"].get("events", {})
                classify_writes(m, known, raw["inventory"], deltas, event.scheduled_ns)
        except Stop as exc:
            faults.add(str(exc))
            break
        except (KeyError, TypeError, IndexError, AttributeError) as exc:
            raise ValueError("invalid component structure") from exc
    if window.now_ns < previous:
        faults.add("clock_regression")
    next_wake = window.origin_ns + adapter.model.index * SECOND
    if window.now_ns >= next_wake:
        faults.add("missing_wake")
    broken = faults - {"missing_wake", "missed", "outside_interval", "invalidated"}
    m.add("continuity", BLOCK if broken else UNKNOWN if faults else PASS, sorted(faults))
    if invalidated:
        m.add("invalidated", UNKNOWN, invalidated)
    m.add("host.contradiction", BLOCK if conflict else PASS if ns and adapter.model.scope_id
          else UNKNOWN, "namespace conflict" if conflict else "observed comparisons only")
    if signals:
        m.add("maintenance.positive", BLOCK, sorted(signals))
    if breaches:
        m.add("storage.stop_observed", BLOCK, breaches)
    if residuals:
        m.add("storage.unattributed_decline", UNKNOWN, residuals)
        m.pending.add("unattributed decline")
    if broken:
        return None
    epoch = wall.read(window.epoch_ns, "decision")
    view = adapter.model.view(window.now_ns, epoch)
    m.add("wall_clock", UNKNOWN if wall.issues else PASS, wall.issues)
    m.add("pending", UNKNOWN if view["pending"] else PASS, view["pending"])
    return None if overdue is not None and next_wake <= overdue else view


def visibility(m, view):
    scope = view["visibility"]
    gaps = scope["gaps"]
    for key in ("observer_ns", "init_ns", "nspid", "mount", "pid1", "journal",
                "identities", "markers"):
        reason = gaps.get(key)
        state = BLOCK if reason == "contradiction" else UNKNOWN if reason else PASS
        m.add("host." + key, state, reason)
    if gaps.get("init_ns") == "denied":
        m.pending.add("PID 1 denial and negative host scope")
    m.add("host.counter_coverage", PASS if scope["counter_coverage"] == "observed" else UNKNOWN,
          {k: scope[k] for k in ("listed", "identities", "markers", "counters")}, required=False)
    inventory = view["components"]["inventory"]
    rows = mapping(inventory["value"]) if inventory["state"] in ("fresh", "cached") else {}
    counters = {pid: natural(mapping(row).get("write_bytes")) for pid, row in rows.items()}
    m.add("host.counter_reads", UNKNOWN if not counters or not all(counters.values()) else PASS,
          counters, required=False)
    m.add("host.between_polls", UNKNOWN, required=False)
    if scope["counter_coverage"] != "observed":
        m.pending.add("limits of partial process I/O coverage")


# Nominal wait budget only. See W3c1 for unbounded overhead and timer limitations.
TEARDOWN_S = 120 + 2 * 60 + 5 + 4 * (30 + 5)
WAITS_NS = (120 + 60 + 120 + 300 + 1 + TEARDOWN_S) * SECOND + (12300 * SECOND + 8) // 9


def maintenance(m, view, epoch, overhead):
    facts = view["maintenance"]
    reliable = m.rows["wall_clock"]["state"] == PASS
    if not reliable:
        facts = dict(facts, scheduled=[], gaps=[*facts["gaps"], "wall_clock"],
                     coverage=UNKNOWN, state="ACTIVE" if facts["positive"] else UNKNOWN)
    state = facts["state"]
    m.add("maintenance", BLOCK if state == "ACTIVE" else UNKNOWN if state == UNKNOWN else PASS,
          facts)
    m.add("maintenance.coverage", UNKNOWN if facts["gaps"] else PASS, facts["gaps"])
    if "unverified_resident" in facts["gaps"]:
        m.pending.add("resident helper proof binding")
    units = view["components"]["units"]
    values = mapping(units["value"]) if units["state"] in ("fresh", "cached") else {}
    for name in TIMERS:
        timer = mapping(values.get(name))
        due = timer.get("next_epoch_ns")
        valid = reliable and timer_valid(timer, epoch)
        m.add(name, PASS if valid else UNKNOWN, due)
        if reliable and timer_valid(timer, 0) and due <= epoch:
            m.add(name + ".expired", UNKNOWN, dict(due_ns=due, decision_epoch_ns=epoch),
                  required=False)
        clear = valid and natural(overhead) and due - epoch > WAITS_NS + overhead
        m.add(name + ".horizon", PASS if clear else UNKNOWN, due - epoch if valid else None)
        if not clear:
            m.pending.add("timer overlap and bounded overhead")


def writer_evidence(m, snapshot):
    independent = snapshot.writers
    if independent is not None and type(independent) is not tuple:
        raise ValueError("writer evidence shape")
    known = {}
    for i, item in enumerate(independent or ()):
        if (type(item) is not Writer or not positive(item.pid) or not positive(item.started_ticks)
                or item.kind not in ("diagnostic", "observer", "other_owned", "unrelated",
                                     "relevant_external", "unknown")):
            raise ValueError("invalid writer")
        key = item.pid, item.started_ticks
        conflict = known.setdefault(key, item.kind) != item.kind
        state = (BLOCK if conflict or item.kind == "relevant_external"
                 else UNKNOWN if item.kind == "unknown" else PASS)
        m.add(f"writer.{i}", state, item)
    m.add("writers.review", UNKNOWN if independent is None else PASS)
    return known


def classify_writes(m, known, rows, deltas, scheduled):
    for pid, delta in deltas.items():
        if delta["state"] != "ACTIVE":
            continue
        owner = delta["owner"]
        kind = known.get((pid, rows[pid]["started_ticks"]))
        if kind in (None, "unknown"):
            state = PASS if owner == "diagnostic" else UNKNOWN
        elif ((owner == "diagnostic" and kind != "diagnostic")
              or (owner == "external" and kind in ("diagnostic", "observer", "other_owned"))):
            state = BLOCK
        else:
            state = BLOCK if kind == "relevant_external" else PASS
        m.add(f"writer.counter.{pid}.{scheduled}", state,
              dict(delta, started_ticks=rows[pid]["started_ticks"], classification=kind))


def space(m, view):
    field = view["components"]["filesystem"]
    fs = mapping(field["value"]) if field["state"] in ("fresh", "cached") else {}
    free = fs.get("available")
    m.add("storage.identity", PASS if directory_id(fs) else UNKNOWN)
    for phase in ("locked", "prelaunch", "active", "teardown"):
        action = storage.decision(free, phase) if natural(free) else None
        m.add("storage." + phase, UNKNOWN if action is None else
              BLOCK if action in ("breach", "refuse", "stop") else PASS, action)
    m.add("storage.available", UNKNOWN if not natural(free) else
          QUALIFIED if storage.LAUNCH <= free < PREFERRED else PASS, free, required=False)
    frequent = view["comparisons"].get("frequent", {})
    devices = frequent.get("devices", {})
    for layer in ("partition", "disk"):
        row = mapping(devices.get(layer))
        m.add("storage." + layer, PASS if row.get("state") in ("ACTIVE", "CLEAR")
              else UNKNOWN, row, required=False)
    pair = frequent.get("filesystem", {})
    paired = pair.get("state") == "paired"
    m.add("storage.allocations", PASS if paired else UNKNOWN, pair)
    if not paired:
        m.pending.add("incomplete allocation endpoints")


def inspect_window(m, expected, snapshot, window):
    boots = dict(boot_reference=expected.boot, entry_boot=window.entry_boot,
                 observed_boot=snapshot.boot)
    for name, value in boots.items():
        m.add("host." + name, PASS if valid_boot(value) else UNKNOWN)
    observed = [b for b in boots.values() if valid_boot(b)]
    m.add("host.same_boot", BLOCK if len(set(observed)) > 1 else
          PASS if len(observed) == len(boots) else UNKNOWN)
    m.add("host.namespace_reference", PASS if positive(expected.namespace) else UNKNOWN)
    known = writer_evidence(m, snapshot)
    if m.rows["window.binding"]["state"] == PASS:
        view = replay(m, expected, window, known)
    else:
        m.add("continuity", UNKNOWN, ["unbound_stream"])
        view = None
    if any(v["state"] == UNKNOWN and k.startswith("writer.") for k, v in m.rows.items()):
        m.pending.add("unresolved writer ownership or relevance")
    if view is None:
        m.add("observations", UNKNOWN)
        return
    for name, field in view["components"].items():
        if name != "role":
            m.add("fresh." + name, PASS if field["state"] in ("fresh", "cached") else UNKNOWN,
                  {k: v for k, v in field.items() if k != "value"}, required=name != "devices")
    visibility(m, view)
    maintenance(m, view, window.epoch_ns, snapshot.overhead_bound_ns)
    counters = view["comparisons"].get("expensive", {})
    m.add("writers.process", PASS if "events" in counters else UNKNOWN, counters, required=False)
    space(m, view)
