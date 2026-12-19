"""Pure W3c.1 interpretation of an ordered W3b publication stream."""
from dataclasses import dataclass

from . import storage
from .admission import Binding, PASS, BLOCK, UNKNOWN, QUALIFIED
from .calibration import reference
from .calibration_output import Stop
from .calibration_stats import SECOND
from .candidate_model import GROUPS
from .candidate_policy import Role, mapping, timer_valid
from .candidate_space import directory_id, natural
from .comparison_adapter import Adapter
from .comparison_output import PREFERRED
from .host_sources import TIMERS


@dataclass(frozen=True)
class Wake:
    at_ns: int
    epoch_ns: int


@dataclass(frozen=True)
class Reply:
    generation: str
    tier: str
    scheduled_ns: int
    start_ns: int
    at_ns: int  # decoded receipt, never collection end
    epoch_ns: int
    raw: dict


@dataclass(frozen=True)
class Window:
    binding: Binding
    origin_ns: int
    events: tuple
    now_ns: int
    epoch_ns: int
    entry_boot: str | None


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


def replay(m, expected, window, known):
    """Use the accepted scheduler and tier baselines. Latch observed hazards until review."""
    if type(window.events) is not tuple or not natural(window.origin_ns):
        raise ValueError("invalid stream")
    ns = expected.namespace if positive(expected.namespace) else None
    adapter = Adapter(expected.generation, window.origin_ns, ns)
    signals = set()
    faults = set()
    conflict = False
    breaches = []
    residuals = []
    previous = window.origin_ns
    if previous < expected.begin_ns:
        faults.add("outside_interval")
    for event in window.events:
        if type(event) not in (Wake, Reply) or not all(map(natural, (event.at_ns, event.epoch_ns))):
            raise ValueError("invalid event")
        if not previous <= event.at_ns <= window.now_ns:
            faults.add("clock_regression")
            break
        previous = event.at_ns
        try:
            if type(event) is Wake:
                tick = adapter.tick(event.at_ns, event.epoch_ns)
                if "missed" in tick["decisions"].values():
                    faults.add("missed")
                continue
            if (not natural(event.start_ns) or not natural(event.scheduled_ns)
                    or event.start_ns >= event.scheduled_ns + SECOND):
                faults.add("invalid_start")
                break
            raw = components(event)
            job = dict(generation=event.generation, tier=event.tier, scheduled_ns=event.scheduled_ns,
                       start_ns=event.start_ns)
            view = adapter.publish(job, raw, event.at_ns, event.epoch_ns)
            if job["invalidated"]:
                faults.add("invalidated")
                continue
            conflict |= contradiction(raw, ns)
            signals.update(view["maintenance"]["positive"])
            if event.tier == "frequent":
                free = mapping(raw.get("filesystem")).get("available")
                if natural(free) and storage.decision(free, "active") in ("stop", "breach"):
                    breaches.append((event.at_ns, free))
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
    if window.now_ns >= window.origin_ns + adapter.model.index * SECOND:
        faults.add("missing_wake")
    broken = faults - {"missing_wake", "missed", "outside_interval", "invalidated"}
    m.add("continuity", BLOCK if broken else UNKNOWN if faults else PASS, sorted(faults))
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
    return adapter.model.view(window.now_ns, window.epoch_ns)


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
        valid = timer_valid(timer, epoch)
        m.add(name, PASS if valid else UNKNOWN, due)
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
    view = replay(m, expected, window, known)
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
