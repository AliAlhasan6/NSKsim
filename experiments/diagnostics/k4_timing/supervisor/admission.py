"""W3c.1. In-memory review of one offline scenario. No production source or action."""
from dataclasses import dataclass, fields
from pathlib import PurePosixPath
import re

from . import review_plan as w2
from .candidate_space import natural
from .static_inputs import PACKAGES, decode, sha

VERSION = "nsk.k4.admission.offline.v1"
PASS, BLOCK, UNKNOWN, QUALIFIED = "PASS", "BLOCK", "UNKNOWN", "QUALIFIED"
ROOTS = ("bag", "trace", "report", "evidence", "scratch")


@dataclass(frozen=True)
class Binding:
    revision: str | None
    run: str | None
    destinations: tuple  # W2 order ROOTS
    review_sha256: str | None
    manifest_sha256: str | None
    boot: str | None
    namespace: int | None
    begin_ns: int
    end_ns: int
    generation: str
    provenance: str
    policy: str = VERSION


@dataclass(frozen=True)
class Review:
    """Independent retained review and output of a fresh W2 construction."""
    retained: bytes | None
    reconstructed: bytes | None


@dataclass(frozen=True)
class Snapshot:
    """Sanitized, independently established findings within this binding's interval."""
    binding: Binding
    at_ns: int
    boot: str | None
    revision: str | None = None
    branch: str | None = None
    tracked_clean: bool | None = None
    index_clean: bool | None = None
    inputs_match_head: bool | None = None
    install_matches: bool | None = None
    versions: bytes | None = None
    holds: tuple | None = None
    runtime_compatible: bool | None = None
    overlay_root: str | None = None
    overlay_library: str | None = None
    overlay_sha256: str | None = None
    sourced_ld: str | None = None
    jazzy_root_install: bool | None = None
    controls_clean: bool | None = None
    discovery_matches: bool | None = None
    runtime_unused: bool | None = None
    conflicts_absent: bool | None = None
    batch_free: bool | None = None
    runner_free: bool | None = None
    parents_safe: bool | None = None
    absent: tuple | None = None  # one tri-state per ROOTS
    marker_unused: bool | None = None
    writers: tuple | None = None  # independent classifications, see W3c1
    overhead_bound_ns: int | None = None


@dataclass(frozen=True)
class MockOperation:
    binding: Binding
    independent: bool
    unused: bool


class Matrix:
    def __init__(self):
        self.rows = {}
        self.pending = set()

    def add(self, name, state, detail=None, *, required=True):
        if name in self.rows or state not in (PASS, BLOCK, UNKNOWN, QUALIFIED):
            raise ValueError("invalid assessment row")
        self.rows[name] = dict(state=state, required=required, detail=detail)

    def check(self, name, observed, expected=True):
        if observed is None or expected is None:
            state = UNKNOWN
        elif type(observed) is type(expected) and observed == expected:
            state = PASS
        else:
            state = BLOCK
        self.add(name, state)

    def result(self, binding, operation):
        blockers = [k for k, v in self.rows.items() if v["state"] == BLOCK]
        missing = [k for k, v in self.rows.items() if v["required"] and v["state"] == UNKNOWN]
        qualified = any(v["state"] == QUALIFIED for v in self.rows.values())
        technical = (BLOCK if blockers else UNKNOWN if missing else QUALIFIED if qualified else PASS)
        return dict(policy=VERSION, provenance=binding.provenance, binding=binding, rows=self.rows,
                    technical=technical, blockers=blockers, missing=missing,
                    pending_work=sorted(self.pending), operation_binding=operation,
                    authorization=BLOCK, launch_eligible=False, execution="NOT_STARTED")


def same_binding(a, b):
    # Dataclass equality alone would accept True as namespace 1.
    return type(a) is Binding and all(
        type(getattr(a, f.name)) is type(getattr(b, f.name))
        and getattr(a, f.name) == getattr(b, f.name) for f in fields(Binding))


def digest(value):
    return type(value) is str and re.fullmatch("[0-9a-f]{64}", value) is not None


def inspect_review(m, expected, review):
    """W2 owns full reconstruction. Inspect only the cross-contract bindings here."""
    raw, rebuilt = review.retained, review.reconstructed
    if any(v is not None and type(v) is not bytes for v in (raw, rebuilt)):
        raise ValueError("review bytes required")
    m.check("review.reconstruction", raw, rebuilt)
    m.check("review.digest", sha(raw) if raw is not None else None, expected.review_sha256)
    plan, manifest = {}, {}
    if raw is None:
        m.add("review.canonical", UNKNOWN)
    else:
        try:
            doc = decode(raw)
            valid = (type(doc) is dict and doc.keys() == {"plan", "manifest"}
                     and type(doc["plan"]) is dict and type(doc["manifest"]) is dict
                     and w2.canonical(doc) == raw)
        except (ValueError, TypeError, AttributeError, RecursionError):
            valid = False
        m.check("review.canonical", valid)
        if valid:
            plan, manifest = doc["plan"], doc["manifest"]
    for key, value in dict(schema=w2.SCHEMA, review_only=True, scope="room74-k4-timing",
                           branch="main", revision=expected.revision, run=expected.run,
                           manifest_sha256=expected.manifest_sha256).items():
        m.check("review." + key, plan.get(key), value)
    m.check("review.no_attempt", plan.get("attempt", False) is None if plan else None)
    if manifest:
        m.check("manifest.inputs", len(manifest) == 68 and all(
            path and digest(value) for path, value in manifest.items()))
        m.check("manifest.digest", sha(w2.canonical(manifest)), expected.manifest_sha256)
        m.check("manifest.packages", manifest.get(str(PACKAGES)), plan.get("package_sha256"))
    else:
        m.add("manifest.inputs", UNKNOWN)
        m.add("manifest.digest", UNKNOWN)
        m.add("manifest.packages", UNKNOWN)
    for name, path in zip(ROOTS, expected.destinations, strict=True):
        m.check("review." + name, plan.get(name), path)
    return plan


def package_evidence(m, snapshot, plan):
    data = snapshot.versions
    m.check("packages.installed", sha(data) if type(data) is bytes else None,
            plan.get("package_sha256"))
    names = None
    if data is None:
        m.add("packages.inventory", UNKNOWN)
    else:
        try:
            rows = data.decode("utf-8").splitlines()
            names = tuple(name.removesuffix(":amd64") for name, version in
                          (line.split("\t") for line in rows) if name and version)
            m.check("packages.inventory", len(set(names)) == len(names) == len(rows) == 523
                    and rows == sorted(rows))
        except (AttributeError, ValueError):
            m.add("packages.inventory", BLOCK)
    holds = snapshot.holds
    if holds is None or names is None:
        m.add("packages.holds", UNKNOWN)
    else:
        m.check("packages.holds", type(holds) is tuple and all(type(h) is str for h in holds)
                and sorted(h.removesuffix(":amd64") for h in holds) == sorted(names))


def inspect_snapshot(m, expected, s, plan):
    m.check("snapshot.binding", same_binding(s.binding, expected))
    m.check("repository.branch", s.branch, "main")
    m.check("repository.revision", s.revision, expected.revision)
    for key in ("tracked_clean", "index_clean", "inputs_match_head", "install_matches",
                "runtime_compatible", "jazzy_root_install", "controls_clean", "discovery_matches",
                "runtime_unused", "conflicts_absent", "batch_free", "runner_free", "parents_safe",
                "marker_unused"):
        m.check(key, getattr(s, key))
    package_evidence(m, s, plan)
    library = plan.get("overlay_library")
    library = library if type(library) is dict else {}
    m.check("overlay.root", s.overlay_root, plan.get("overlay_check"))
    m.check("overlay.library", s.overlay_library, library.get("path"))
    m.check("overlay.digest", s.overlay_sha256, library.get("sha256"))
    m.check("environment.ld", s.sourced_ld, plan.get("sourced_ld_library_path"))
    absent = s.absent if s.absent is not None else (None,) * len(ROOTS)
    if type(absent) is not tuple or len(absent) != len(ROOTS):
        raise ValueError("destination evidence shape")
    for name, value in zip(ROOTS, absent):
        m.check("absent." + name, value)


def assess(expected, review, snapshot, window, operation=None):
    """Evaluate offline evidence. Invalid transport/schema raises, never authorizes."""
    from .admission_host import Window, inspect_window

    if (type(expected) is not Binding or type(snapshot) is not Snapshot
            or type(review) is not Review or type(window) is not Window
            or expected.provenance not in ("synthetic", "historical")
            or type(expected.generation) is not str or not expected.generation
            or type(expected.destinations) is not tuple or len(expected.destinations) != len(ROOTS)
            or not all(p is None or (type(p) is str and p and "\0" not in p
                       and str(PurePosixPath(p)) == p and ".." not in PurePosixPath(p).parts)
                       for p in expected.destinations)
            or not all(map(natural, (expected.begin_ns, expected.end_ns, snapshot.at_ns,
                                     window.now_ns, window.epoch_ns)))):
        raise ValueError("invalid offline envelope")
    m = Matrix()
    m.check("policy", expected.policy, VERSION)
    revision = expected.revision
    m.check("revision.format", None if revision is None else
            type(revision) is str and bool(re.fullmatch("[0-9a-f]{40}", revision)))
    run = expected.run
    m.check("diagnostic", None if run is None else type(run) is str and
            run.startswith("b3test_room74_k4_timing_") and
            run.removeprefix("b3test_room74_k4_timing_") not in ("", "01", "02", "03", "04"))
    for key in ("review_sha256", "manifest_sha256"):
        pin = getattr(expected, key)
        m.check(key, None if pin is None else digest(pin))
    m.check("destinations.distinct", None if None in expected.destinations else
            len(set(expected.destinations)) == len(ROOTS))
    m.check("window.binding", same_binding(window.binding, expected))
    if expected.begin_ns >= expected.end_ns or snapshot.at_ns > window.now_ns:
        m.add("interval", BLOCK)
    else:
        m.add("interval", PASS if expected.begin_ns <= snapshot.at_ns
              and window.now_ns <= expected.end_ns else UNKNOWN)
    plan = inspect_review(m, expected, review)
    inspect_snapshot(m, expected, snapshot, plan)
    inspect_window(m, expected, snapshot, window)
    if operation is None:
        status = UNKNOWN
    elif (type(operation) is not MockOperation or not same_binding(operation.binding, expected)
          or operation.independent is not True or operation.unused is not True):
        status = BLOCK
    elif any(m.rows[k]["state"] == BLOCK for k in ("policy", "diagnostic", "revision.format",
             "review_sha256", "manifest_sha256", "interval", "destinations.distinct")):
        status = BLOCK
    elif (None in expected.destinations or any(getattr(expected, f.name) is None
                                              for f in fields(Binding))
          or any(m.rows[k]["state"] == UNKNOWN for k in
                 ("interval", "host.boot_reference", "host.namespace_reference"))):
        status = UNKNOWN
    else:
        status = PASS
    return m.result(expected, status)
