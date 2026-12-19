"""W4a synthetic persistence under an existing reservation. No path or launch input."""
from dataclasses import dataclass, field
import os

from . import admission, reservation, storage
from .candidate_space import natural
from .reservation_fs import CREATE, DESTINATIONS, LOCKS, RUN, require
from .review_plan import canonical
from .static_inputs import decode, sha
from .writer_evidence import (MAX_SNAPSHOTS, check_source, check_teardown_source,
                              collect_teardown, translate, writer_issues)

SCHEMA = "nsk.k4.evidence.synthetic.v1"
SPENT = "launch-spent"
WRITERS = tuple(f"writers-{i:02}.json" for i in range(1, MAX_SNAPSHOTS + 1))
PROCESSES = "processes.json"
TEARDOWN = "teardown.json"
FINAL = "final.json"
NAMES = (SPENT, *WRITERS, PROCESSES, TEARDOWN, FINAL)
MAX_BYTES = 1 << 20


def _reference(marker):
    obj = decode(marker)
    b = obj["binding"]
    require(obj.keys() == {"purpose", "operation", "binding", "filesystem", "state"}
            and b.keys() == admission.Binding.__dataclass_fields__.keys()
            and obj["filesystem"] == list(reservation.FILESYSTEM)
            and canonical(obj) == marker and obj["purpose"] == reservation.PURPOSE
            and obj["operation"].startswith("synthetic-only/") and obj["state"] == "consumed"
            and b["run"] == RUN and b["provenance"] == "synthetic"
            and b["policy"] == admission.VERSION and b["destinations"] == list(DESTINATIONS),
            "synthetic marker required")
    return dict(schema=SCHEMA, source="synthetic", consumption=obj, marker_sha256=sha(marker),
                authorization=admission.BLOCK, launch_eligible=False, execution="NOT_STARTED")


def _member(reference, name, data):
    return dict(schema=SCHEMA, launch_sha256=reference, name=name, data=data)


def _summary(reference, hashes, issues):
    return _member(reference, FINAL, dict(members=hashes, issues=issues,
                                          state="incomplete" if issues else "recorded"))


def verify(files, marker, digest):
    """Pure check against independently held consumption bytes and detached final SHA."""
    require(type(files) is dict and {SPENT, TEARDOWN, FINAL} <= files.keys() <= set(NAMES)
            and all(type(raw) is bytes and 0 < len(raw) <= MAX_BYTES for raw in files.values()),
            "invalid member set")
    launch = _reference(marker)
    require(files[SPENT] == canonical(launch) and sha(files[FINAL]) == digest, "evidence binding")
    ref = sha(files[SPENT])
    hashes = {SPENT: ref}

    def member(name):
        raw = files[name]
        data = decode(raw)["data"]
        require(raw == canonical(_member(ref, name, data)), "member binding " + name)
        hashes[name] = sha(raw)
        return data

    previous = projection = None
    for name in WRITERS:
        if name not in files:
            break
        snapshot = member(name)
        projection = translate(snapshot, launch["consumption"]["binding"], previous)
        previous = snapshot
    if projection and (projection["roles"] or projection["processes"]):
        expected = dict(projection, schema=SCHEMA, launch_sha256=ref)
        require(files[PROCESSES] == canonical(expected), "process translation")
        hashes[PROCESSES] = sha(files[PROCESSES])
    issues = writer_issues(previous)
    teardown = member(TEARDOWN)
    check_teardown_source(teardown, launch["consumption"]["operation"])
    collect_teardown(previous, teardown, issues)
    summary = _summary(ref, hashes, issues)
    require(files.keys() == hashes.keys() | {FINAL} and files[FINAL] == canonical(summary),
            "inconsistent final evidence")
    return summary["data"]


class _Files:
    """Only acknowledged members of the current attempt may satisfy reservation audits."""

    def __init__(self):
        self.members = {}

    def read(self, lease):
        parent = lease.fds["evidence"]
        require(set(os.listdir(parent)) == self.members.keys(), "unexpected evidence contents")
        files = {}
        for name, digest in self.members.items():
            require(name in NAMES and digest is not None, "unfinished evidence member")
            before = lease.verify(name)
            require(before.st_ctime_ns == lease.pins[name].st_ctime_ns
                    and 0 < before.st_size <= MAX_BYTES, "changed evidence metadata")
            raw = os.pread(lease.fds[name], before.st_size + 1, 0)
            require(len(raw) == before.st_size and sha(raw) == digest
                    and lease.verify(name).st_ctime_ns == before.st_ctime_ns,
                    "changed evidence bytes")
            files[name] = raw
        return files

    def write(self, lease, name, raw):
        require(name in NAMES and name not in self.members and len(raw) <= MAX_BYTES,
                "invalid evidence member")
        self.members[name] = None
        fd = lease.retain(name, CREATE)
        lease.record.paths.append(DESTINATIONS[3] + "/" + name)
        require(os.write(fd, raw) == len(raw), "short evidence write")
        os.fsync(fd)
        os.fsync(lease.fds["evidence"])
        if name == SPENT:
            # The evidence directory itself was created after marker sync.
            os.fsync(lease.fds["."])
        pin = lease.verify(name)
        require(os.pread(fd, len(raw) + 1, 0) == raw and pin.st_size == len(raw)
                and lease.verify(name).st_ctime_ns == pin.st_ctime_ns, "evidence readback")
        lease.pins[name] = pin
        self.members[name] = sha(raw)


@dataclass
class Outcome:
    reservation: reservation.Record
    issues: list = field(default_factory=list)
    persistence: list = field(default_factory=list)
    readings: list = field(default_factory=list)
    durable: dict = field(default_factory=dict)
    digest: str | None = None

    @property
    def complete(self):
        return (self.digest is not None and not self.issues and not self.persistence
                and self.reservation.primary is None and not self.reservation.pending_release)


def persist(handle, snapshots, teardown, free):
    """Consume one retained fixture handle. Always release, including on interruption."""
    require(type(handle) is reservation._Reservation and not handle._released
            and handle._fixture._active is handle, "active synthetic reservation required")
    lease = handle._lease
    result = Outcome(handle.record)
    stage = "transition"

    def guard(phase):
        value = free(phase)
        action = storage.decision(value, phase) if natural(value) else "unknown"
        result.readings.append((phase, value, action))
        require(action in ("launch", "continue", "monitor"), "storage " + action)
        require(not handle._released and tuple(lease.held) == LOCKS
                and handle._audit(), "reservation continuity")

    def save(name, value, phase):
        nonlocal stage
        stage = name
        raw = canonical(value)
        guard(phase)
        files.write(lease, name, raw)
        result.durable[name] = sha(raw)
        guard(phase)

    try:
        require(handle.revalidate() is handle and lease.evidence is None
                and lease.arena.marker == handle.record.marker == "durable"
                and handle.record.marker_check == "verified"
                and lease.payload == handle._consumption(), "verified prior consumption required")
        require(type(snapshots) is tuple and len(snapshots) <= MAX_SNAPSHOTS, "snapshot bound")
        marker = lease.payload
        launch = _reference(marker)
        # Validate a contiguous prefix. Check provenance even beyond the first
        # bad generation, before allowing any transition to evidence custody.
        updates = {}
        previous = projection = None
        for name, observed in zip(WRITERS, snapshots):
            stage = name
            check_source(observed)
            if result.persistence:
                continue
            try:
                snapshot = decode(canonical(observed))
                projection = translate(snapshot, launch["consumption"]["binding"], previous)
            except (ValueError, TypeError, KeyError, AttributeError, RecursionError) as exc:
                result.persistence.append((stage, type(exc).__name__, str(exc)))
                continue
            previous = snapshot
            updates[name] = snapshot
            result.issues.extend(writer_issues(snapshot))

        # Operation binding is mandatory even for a prefix. Collect independent
        # errors before freezing the teardown or attempting the first write.
        stage = TEARDOWN
        check_teardown_source(teardown, handle._operation)
        try:
            collect_teardown(previous, teardown, result.issues)
            observed = decode(canonical(teardown))
        except (ValueError, TypeError, RecursionError) as exc:
            result.persistence.append((stage, type(exc).__name__, str(exc)))
        if result.persistence and not updates:
            return result
        lease.evidence = files = _Files()
        save(SPENT, launch, "prelaunch")
        ref = result.durable[SPENT]
        for name, snapshot in updates.items():
            save(name, _member(ref, name, snapshot), "active")
        if result.persistence:
            stage = "prefix"
            require(handle.revalidate() is handle, "prefix reservation continuity")
            return result
        if projection and (projection["roles"] or projection["processes"]):
            save(PROCESSES, dict(projection, schema=SCHEMA, launch_sha256=ref), "teardown")
        save(TEARDOWN, _member(ref, TEARDOWN, observed), "teardown")
        save(FINAL, _summary(ref, dict(result.durable), result.issues), "teardown")
        stage = "verify"
        require(handle.revalidate() is handle, "final reservation continuity")
        verify(files.read(lease), marker, result.durable[FINAL])
        result.digest = result.durable[FINAL]
    except BaseException as exc:
        try:
            detail = str(exc)
        except BaseException:
            detail = "detail unavailable"
        result.persistence.append((stage, type(exc).__name__, detail))
    finally:
        handle.release()
    return result
