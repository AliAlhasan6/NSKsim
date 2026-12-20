"""W3c.2 rehearsal only. No CLI, host source, command, launch plan or live authority."""
from copy import deepcopy
from dataclasses import asdict, dataclass, field, replace

from . import admission as a
from .admission_host import Reply, Window
from .candidate_space import directory_id
from .reservation_fs import Arena, DESTINATIONS, LOCKS, OWNED, RUN, _Lease, require

PURPOSE = "nsk.k4.synthetic-reservation-only.v1"
# Fictional device, directory inode and fsid of the admission test stream.
FILESYSTEM = (8, 2, 11, 9)


@dataclass(frozen=True)
class SyntheticGrant:
    purpose: str
    operation: str
    binding: a.Binding
    independent: bool
    unused: bool


@dataclass(frozen=True)
class Findings:
    grant: SyntheticGrant
    review: a.Review
    snapshot: a.Snapshot
    window: Window
    single_mount: bool


@dataclass(frozen=True)
class Failure:
    phase: str
    check: str
    error: str


@dataclass
class Record:
    phases: list = field(default_factory=list)
    assessments: list = field(default_factory=list)
    primary: Failure | None = None
    secondary: list = field(default_factory=list)
    acquired: list = field(default_factory=list)
    locks: list = field(default_factory=list)
    marker: str = "unknown"
    marker_check: str = "unexamined"
    pending_release: dict = field(default_factory=dict)
    paths: list = field(default_factory=list)
    continuity: str = "unchecked"
    release: list = field(default_factory=list)

    def fail(self, check, exc):
        try:
            message = str(exc)
        except BaseException as error:
            message = "detail unavailable"
            self.secondary.append(Failure(self.phases[-1], "report", type(error).__name__))
        item = Failure(self.phases[-1], check, type(exc).__name__ + ": " + message)
        if self.primary is None:
            self.primary = item
        else:
            self.secondary.append(item)


def validate(expected, operation, finding, entry, phase, record):
    """Refresh admission while checking phase-dependent claims separately."""
    grant, snapshot, window = finding.grant, finding.snapshot, finding.window
    locked = phase != "initial"
    prepared = phase in ("prepared", "continuity")
    consumed = prepared or phase == "consumed"
    absent = (True, not prepared, True, not prepared, not prepared)
    names = ("batch_free", "runner_free", "marker_unused", *("absent." + k for k in a.ROOTS))
    current = (not locked, not locked, not consumed, *absent)
    observed = (snapshot.batch_free, snapshot.runner_free, snapshot.marker_unused,
                *(snapshot.absent if type(snapshot.absent) is tuple else ()))
    # These W3c.1a rows describe entry conditions. Freeze only the rows
    # already proven at entry. Compare every replacement claim below.
    source = snapshot
    if entry:
        source = replace(snapshot, batch_free=entry.batch_free, runner_free=entry.runner_free,
                         marker_unused=entry.marker_unused, absent=entry.absent)
    result = a.assess(expected, finding.review, source, window)
    record.assessments.append(dict(phase=phase, current=dict(zip(names, observed)), result=result))
    for key in result["blockers"] + result["missing"]:
        record.fail(key, ValueError(result["rows"][key]["state"]))
    if result["technical"] not in (a.PASS, a.QUALIFIED) and not record.primary:
        record.fail("admission", ValueError("no technical clearance"))
    if not (type(grant) is SyntheticGrant and type(grant.purpose) is str and grant.purpose == PURPOSE
            and type(grant.operation) is str and grant.operation == operation
            and a.same_binding(grant.binding, expected)
            and grant.independent is True and grant.unused is (not consumed)):
        record.fail("grant", ValueError("unbound synthetic operation"))
        if locked:
            record.continuity = "lost"
    if (type(expected.provenance) is not str or expected.provenance != "synthetic"
            or expected.run != RUN or expected.destinations != DESTINATIONS):
        record.fail("scope", ValueError("fixture only"))
    if len(observed) != len(current):
        record.fail("current", ValueError("incomplete or excess destination evidence"))
    for name, actual, required in zip(names, observed, current):
        if actual is not required:
            record.fail("current." + name, ValueError("unknown or conflicting state"))
    if finding.single_mount is not True:
        record.fail("mount", ValueError("unverified fixture mount"))
    for event in window.events:
        if type(event) is Reply and event.tier == "frequent":
            fs = event.raw.get("filesystem", {})
            directory = directory_id(fs)
            if not directory or (*directory, fs["identity"]["fsid"]) != FILESYSTEM:
                record.fail("filesystem", ValueError("wrong synthetic filesystem"))
                break
    if snapshot.at_ns != window.now_ns:
        record.fail("freshness", ValueError("snapshot must match decision time"))


class SyntheticFixture:
    """One private temporary tree and one independently named test operation."""

    def __init__(self, expected):
        self._expected = expected
        self._arena = Arena()
        self._active = None
        self._closed = False

    @property
    def root(self):
        return self._arena.root

    @property
    def operation(self):
        return "synthetic-only/" + self.root.name

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self._closed = True
        self.release()
        require(self._active is None, "unresolved fixture descriptors")
        self._arena.cleanup()

    def release(self):
        """Also allow pending cleanup after reserve returned a failure."""
        if self._active:
            return self._active.release()

    def reserve(self, findings, checkpoint=lambda phase: None):
        """Return a retained simulation or a released failure record."""
        if self._closed or self._active:
            record = Record(phases=["initial"], marker=self._arena.marker)
            record.fail("fixture", ValueError("closed or already active"))
            return record
        session = _Reservation(self, findings, checkpoint)
        self._active = session
        return session.start()


class _Reservation:
    def __init__(self, fixture, findings, checkpoint):
        self.record = Record(marker=fixture._arena.marker)
        self._fixture = fixture
        self._lease = _Lease(fixture._arena, self.record)
        self._expected = deepcopy(fixture._expected)
        self._operation = fixture.operation
        self._findings = findings
        self._checkpoint = checkpoint
        self._entry = self._last = None
        self._released = False

    def _phase(self, name):
        self.record.phases.append(name)
        self._checkpoint(name)

    def _refresh(self, phase):
        self._phase(phase)
        finding = deepcopy(self._findings(phase))
        require(type(finding) is Findings, "synthetic findings required")
        validate(self._expected, self._operation, finding, self._entry, phase, self.record)
        window = finding.window
        if self._last:
            old = self._last
            new = window.events[len(old.events):]
            if (window.origin_ns != old.origin_ns or window.events[:len(old.events)] != old.events
                    or not new or window.now_ns <= old.now_ns or new[0].at_ns <= old.now_ns
                    or not any(type(e) is Reply and e.tier == "frequent"
                               and e.start_ns > old.now_ns for e in new)
                    or window.epoch_ns is None or window.epoch_ns < old.epoch_ns
                    or new[0].epoch_ns is None or new[0].epoch_ns < old.epoch_ns):
                self.record.fail("stream", ValueError("discontinuous evidence"))
        else:
            self._entry = finding.snapshot
        self._last = window

    def _audit(self):
        errors = self._lease.audit()
        if errors:
            self.record.continuity = "lost"
        elif self.record.continuity != "lost":
            self.record.continuity = "verified" if len(self._lease.held) == 2 else "anchored"
        for key, exc in errors:
            self.record.fail(key, exc)
        return self.record.primary is None

    def _consumption(self):
        return a.w2.canonical(dict(purpose=PURPOSE, operation=self._operation,
                                   binding=asdict(self._expected), filesystem=FILESYSTEM,
                                   state="consumed"))

    def start(self):
        lease = self._lease
        try:
            self._refresh("initial")
            if self.record.primary:
                return self.release()
            self._phase("parents")
            lease.anchor()
            if not self._audit():
                return self.release()
            for key in LOCKS:
                self._phase(key)
                lease.acquire(key)
            self._refresh("locked")
            if not self._audit():
                return self.release()
            self._phase("consume")
            if not self._audit():
                return self.release()
            lease.consume(self._consumption(), self._phase)
            self._refresh("consumed")
            if not self._audit():
                return self.release()
            for key in OWNED:
                self._phase(key)
                if not self._audit():
                    return self.release()
                lease.prepare(key)
            self._refresh("prepared")
            if not self._audit():
                return self.release()
            self._phase("retained")
            return self if self._audit() else self.release()
        except BaseException as exc:
            self.record.fail("reserve", exc)
            return self.release()

    def revalidate(self):
        return self if self._recheck() else self.release()

    def _recheck(self):
        """Refresh under both locks without deciding when the wrapper releases."""
        require(not self._released, "released reservation")
        try:
            self._refresh("continuity")
            return self._audit()
        except BaseException as exc:
            self.record.fail("continuity", exc)
            return False

    @property
    def handoff(self):
        """Borrowed descriptor numbers for order tests only. Never transfer ownership."""
        require(not self._released, "released reservation")
        return tuple(self._lease.fds[key] for key in reversed(LOCKS))

    def release(self):
        if not self._released:
            self._released = True
            try:
                self._phase("release")
            except BaseException as exc:
                self.record.fail("release", exc)
            try:
                if self._lease.held:
                    self._audit()
            except BaseException as exc:
                self.record.continuity = "unknown"
                self.record.fail("final audit", exc)
        if self._fixture._active is self:
            self._lease.release()
            if not self._lease.fds:
                self._fixture._active = None
        return self.record
