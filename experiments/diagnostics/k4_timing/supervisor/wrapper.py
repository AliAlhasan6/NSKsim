"""W4b test fixture only. No CLI, host source, caller paths or dispatch adapters."""
from dataclasses import dataclass, field, replace
from pathlib import Path
import re

from .. import shutdown
from . import admission, evidence as e, reservation, storage, writer_evidence as we
from .admission_host import PREFERRED, SECOND
from .candidate_space import natural
from .reservation_fs import RUN, require
from .review_plan import canonical
from .static_inputs import decode, sha
from .test_admission import evidence
from .test_reservation import Scenario
from .wrapper_files import (ACQ, BINDINGS, CAPACITY, JOURNAL, MCAP, META, NATIVE,
                            SPACE, Custody)
from .wrapper_runtime import ORDER, Runtime, supervise, w1

SCHEMA = "nsk.k4.wrapper.synthetic.v2"


@dataclass
class Result:
    reservation: reservation.Record
    phases: list = field(default_factory=list)
    failures: list = field(default_factory=list)
    record: dict = field(default_factory=dict)
    space: list = field(default_factory=list)
    guards: list = field(default_factory=list)
    stops: list = field(default_factory=list)
    after_stop: dict = field(default_factory=dict)
    writer: dict | None = None
    shutdown: dict = field(default_factory=dict)
    teardown: dict = field(default_factory=dict)
    durable: dict = field(default_factory=dict)
    digest: str | None = None
    authorization: str = admission.BLOCK
    launch_eligible: bool = False
    execution: str = "NOT_STARTED"
    source: str = "synthetic"
    diagnostic: dict | None = None

    def enter(self, phase):
        if not self.phases or self.phases[-1] != phase:
            self.phases.append(phase)

    def fail(self, phase, check, error):
        detail = str(error)
        if isinstance(error, BaseException):
            detail = type(error).__name__ + ": " + detail
        self.failures.append(reservation.Failure(phase, check, detail))

    @property
    def primary(self):
        return self.failures[0] if self.failures else None

    @property
    def secondary(self):
        return self.failures[1:]

    @property
    def complete(self):
        return (self.digest is not None and not self.failures and not self.reservation.primary
                and not self.reservation.pending_release and self.phases[-1] == "released")


def envelope(ref, name, data):
    return canonical(dict(schema=SCHEMA, launch_sha256=ref, name=name, data=data))


def recover(marker, acknowledged, members):
    """Pure recovery of acknowledged writer bytes. Never adopt an unacknowledged tail."""
    launch = e._reference(marker)
    ref = sha(canonical(launch))
    require(acknowledged.keys() <= set(JOURNAL) | {e.SPENT, e.PROCESSES, "shutdown.json",
                                                  e.TEARDOWN, e.FINAL}, "unexpected receipt")
    require(acknowledged[e.SPENT] == ref and members[e.SPENT] == canonical(launch), "launch binding")
    previous = projection = None
    for i, name in enumerate(JOURNAL):
        if name not in acknowledged:
            require(not acknowledged.keys() & set(JOURNAL[i:]), "journal gap")
            break
        raw = members[name]
        require(0 < len(raw) <= e.MAX_BYTES and sha(raw) == acknowledged[name], "journal digest")
        snapshot = decode(raw)["data"]
        require(raw == envelope(ref, name, snapshot) and len(snapshot["samples"]) == i + 1,
                "journal sequence")
        projection = we._translate(snapshot, launch["consumption"]["binding"], previous, CAPACITY)
        previous = snapshot
    return previous, projection


class Journal:
    def __init__(self, files, result, faults):
        self.files, self.result, self.faults = files, result, faults
        self.marker = files.lease.payload
        self.launch = e._reference(self.marker)
        self.ref = sha(canonical(self.launch))
        self.previous = None
        self.audit = None

    def guard(self, phase):
        value = PREFERRED
        if phase == "teardown" and "final_floor" in self.faults:
            value = storage.FLOOR - 1
        action = storage.decision(value, phase) if natural(value) else "unknown"
        self.result.guards.append((phase, value, action))
        require(action in ("launch", "continue", "monitor"), "storage " + action)
        self.files.check()

    def save(self, name, raw, phase="teardown"):
        producer = {"prelaunch": "reference", "active": "writer", "teardown": "finalize"}[phase]
        self.guard(phase)
        self.files.create(producer, name, raw)
        self.result.durable[name] = self.files.hashes[name]
        self.guard(phase)

    def identify(self):
        return self._observe(self.audit.identify)

    def continuity(self):
        tree = self.audit.source
        if len(self.previous["samples"]) == 3:
            if "continuity" in self.faults:
                (tree.pose / "stat").write_text(w1.stat_line(12, ticks=200))
            line = self.files.read(BINDINGS).splitlines(keepends=True)[0]
            self.files.append("binding", BINDINGS, line.replace(b"zmq_ctx_new", b"zmq_close"))
        self._observe(self.audit.continuity)

    def _observe(self, sample):
        try:
            value = sample()
        except BaseException as exc:
            self.result.fail("activity", "W1", exc)
            try:
                self._checkpoint()
            except BaseException as persistence:
                self.result.fail("activity", "writer persistence", persistence)
            raise
        try:
            self._checkpoint()
        except BaseException as exc:
            self.result.fail("activity", "writer persistence", exc)
            raise
        return value

    def _checkpoint(self):
        snapshot = self.result.writer = self.audit.evidence
        index = len(snapshot["samples"]) - 1
        require(0 <= index < CAPACITY, "writer capacity exhausted")
        require(index == len((self.previous or {}).get("samples", [])), "writer sequence")
        we._translate(snapshot, self.launch["consumption"]["binding"], self.previous, CAPACITY)
        name = JOURNAL[index]
        raw = envelope(self.ref, name, snapshot)
        with self.files.checkpoint(index, raw):
            self.save(name, raw, "active")
        self.previous = snapshot

    def prefix(self):
        members = {k: self.files.read(k) for k in self.result.durable if k in JOURNAL or k == e.SPENT}
        return recover(self.marker, self.result.durable, members)

    def check_bundle(self, index):
        """Final bundles require an exact inventory, unlike prefix recovery."""
        live = self.audit.evidence
        count = len(live["samples"])
        expected = set(JOURNAL[:count])
        require(count <= CAPACITY and type(index["samples"]) is int and index["samples"] == count
                and (not count or canonical(live) == canonical(self.result.writer)),
                "journal observation count")
        require(self.files.journal_names() == expected, "journal membership")
        for inventory in (self.result.durable, self.files.hashes, index["members"]):
            require({k for k in inventory if k.startswith("observation-")} == expected
                    and all(inventory[k] == self.result.durable[k] for k in expected),
                    "journal receipt disagreement")


def native_log(faults):
    """Independent simulated launch events. No dependence on leader poll or W1 data."""
    lines = []
    for role, pid in w1.PIDS.items():
        lines.append(f"1 [INFO] [{role}]: process started with pid [{pid}]")
        if role == "pose_bridge":
            if "missing" in faults:
                continue
            if "ambiguous" in faults:
                lines.append(lines[-1])
            if "unknown" in faults:
                lines.append(f"2 [INFO] [{role}]: wait unavailable")
                continue
            if faults & {"conflicting", "child_error"}:
                lines.append(f"2 [ERROR] [{role}]: process has died [pid {pid}, exit code 3, fixture]")
                if "child_error" in faults:
                    continue
        lines.append(f"2 [INFO] [{role}]: process has finished cleanly [pid {pid}]")
    return ("\n".join(lines) + "\n").encode()


def recorder(record, files):
    started = "record" in record["leader_exit"]
    raw = files.read("record.log") if started else b""
    evidence = dict(log=b"Recording stopped" in raw, metadata=META in files.hashes)
    exempt = (started and record["leader_exit"]["record"] == 1
              and not record.get("open_mcap") and "bag" not in files.directories
              and sha(raw) == supervise.ABORT_SHA256)
    expected = "not applicable" if exempt else all(evidence.values())
    consistent = (not started or (record.get("flush_evidence") == evidence
                                  and record.get("recorder_flush") == expected))
    return dict(consistent=consistent, started=started, **evidence, prebag=exempt,
                flush=record.get("recorder_flush"), open_mcap=record.get("open_mcap"))


def diagnostic_waits(snapshot, record, raw, verifier):
    """Read only the fixture log grammar against the verified W1 projection."""
    issues = ["shutdown verifier " + verifier]
    children = {}
    lines = raw.decode("utf-8", errors="replace").splitlines()
    leader = snapshot.get("leader", {}).get("pid")
    for role, birth in snapshot.get("births", {}).items():
        pid = birth["pid"]
        if leader != record.get("leaders", {}).get("sim") or birth["ppid"] != leader:
            issues.append(f"{role}: unbound native parent")
            continue
        start = f"1 [INFO] [{role}]: process started with pid [{pid}]"
        events = [line for line in lines if f"[{role}]:" in line or f"pid [{pid}]" in line
                  or re.search(rf"\[pid {pid}[,\]]", line)]
        code = None
        if len(events) == 2 and events[0] == start:
            if events[1] == f"2 [INFO] [{role}]: process has finished cleanly [pid {pid}]":
                code = 0
            elif match := re.fullmatch(
                    rf"2 \[ERROR\] \[{role}\]: process has died \[pid {pid}, exit code (-?\d+), fixture\]",
                    events[1]):
                code = int(match[1])
        children[role] = dict(pid=pid, ppid=leader, returncode=code)
        if code != 0:
            issues.append(f"{role}: PID {pid} exit {code if code is not None else 'unknown'}")
    return dict(diagnostic_only=True, verifier=verifier, children=children, issues=issues)


def observations(rt, report, snapshot):
    r = rt.result
    record = r.record
    waits = {}
    for role, row in report.get("children", {}).items():
        birth = (snapshot or {}).get("births", {}).get(role)
        if birth and birth["pid"] == row["pid"] and birth["ppid"] == row["ppid"]:
            waits[role] = dict(pid=row["pid"], started_ticks=birth["started_ticks"],
                               returncode=row["returncode"])
    return dict(source="synthetic", run=RUN, operation=rt.plan["operation"],
                acquisition_error=record.get("acquisition_error"),
                teardown_errors=record.get("teardown_errors", []),
                leader_exit=record.get("leader_exit", {}), native=waits)


def capture(rt):
    r = rt.result
    record = r.record
    phase = "activity" if rt.children else "before_dispatch"
    if "acquisition_error" in record:
        r.fail(phase, "acquisition", record["acquisition_error"])
    for error in record.get("teardown_errors", []):
        r.fail("teardown", "supervisor", error)
    for event in r.after_stop.get("stop_errors", []):
        if event["detail"] not in record.get("teardown_errors", []):
            r.fail("teardown", event["role"] + " stop", event["kind"] + ": " + event["detail"])
    for role, code in r.after_stop.get("leader_exit", {}).items():
        if code != 0 or record.get("leader_exit", {}).get(role) != code:
            saved = record.get("leader_exit", {}).get(role)
            r.fail("teardown", role + " leader", f"supervisor exit {saved}, final poll {code}")
    for role in r.after_stop.get("unresolved", []):
        r.fail("teardown", "unresolved " + role, r.after_stop["remaining"][role])
    for role, outcome in r.after_stop.get("fallback", {}).items():
        if outcome not in ("already exited", "stop completed"):
            r.fail("teardown", "fallback " + role, outcome)
    for error in r.after_stop.get("monitor_errors", []):
        if error not in record.get("teardown_errors", []):
            r.fail("teardown", "fallback monitor", error)
    if rt.children and r.stops != [role for role in ORDER if role in rt.children]:
        r.fail("teardown", "missing stop", r.stops)
    if record and record.get("status") != "complete" and not r.failures:
        r.fail(phase, "supervisor", record.get("error", "incomplete"))


def finalize(rt, journal):
    r, files = rt.result, rt.files
    record = r.record
    r.enter("finalize")
    rt.validate(rt.plan)
    journal.guard("teardown")
    try:
        acquisition_ok = (canonical(decode(files.read(ACQ))) == canonical(record)
                          and record.get("trace") == rt.plan["trace"]
                          and record.get("status") in ("complete", "failed"))
    except (KeyError, OSError, ValueError) as exc:
        r.fail("finalize", ACQ, exc)
        acquisition_ok = False
    if not acquisition_ok:
        r.fail("finalize", ACQ, "acquisition disagreement")

    # Freeze independent observations before a later evidence write can fail.
    flush = recorder(record, files)
    last, projection = journal.prefix()
    native = None
    if "sim" in r.after_stop["terminated"]:
        try:
            files.create("native", NATIVE, native_log(rt.faults))
            native = files.read(NATIVE)
        except (OSError, ValueError) as exc:
            r.fail("finalize", NATIVE, exc)
        try:
            files.finish_traces()
        except (OSError, ValueError) as exc:
            r.fail("finalize", "trace names", exc)
    processes_ok = False
    if projection and (projection["processes"] or projection["roles"]):
        raw = canonical(dict(projection, schema=SCHEMA, launch_sha256=journal.ref))
        try:
            journal.save(e.PROCESSES, raw)
            require(files.read(e.PROCESSES) == raw, "process projection mismatch")
            processes_ok = True
        except (OSError, ValueError) as exc:
            r.fail("finalize", e.PROCESSES, exc)

    verifier = "unavailable"
    if acquisition_ok and processes_ok and native is not None:
        try:
            files.check()
            r.shutdown = shutdown.audit(Path(rt.plan["evidence"]))
            verifier = "failed" if r.shutdown["issues"] else "passed"
        except (KeyError, OSError, ValueError) as exc:
            r.fail("teardown", "shutdown verifier", exc)
            verifier = "failed"
    if not r.shutdown and last and native is not None:
        r.shutdown = diagnostic_waits(last, record, native, verifier)
    for issue in r.shutdown.get("issues", ["shutdown verifier unavailable"]):
        r.fail("teardown", "shutdown", issue)
    observed = observations(rt, r.shutdown, last)
    we.check_teardown_source(observed, rt.plan["operation"])
    issues = we.writer_issues(r.writer)
    we.collect_teardown(r.writer, observed, issues)
    for issue in issues:
        if not any(item.error == issue for item in r.failures):
            r.fail("teardown", "observation", issue)
    complete_history = canonical(last) == canonical(r.writer)
    if not complete_history:
        r.fail("finalize", "journal", "incomplete writer persistence")
    r.teardown = dict(observed, recorder=flush, remaining=record.get("remaining"),
                      acquisition_agrees=acquisition_ok, shutdown_verifier=verifier,
                      after_stop=r.after_stop, writer_complete=complete_history,
                      persisted_samples=len((last or {}).get("samples", [])),
                      observed_samples=len((r.writer or {}).get("samples", [])),
                      conflicts=record.get("conflicts"), signals=record.get("signals"),
                      observed_nonleaders=record.get("observed_nonleaders", {}), issues=issues)
    if not r.teardown["recorder"]["consistent"]:
        r.fail("teardown", "recorder", "inconsistent or incomplete flush evidence")
    if r.shutdown:
        journal.save("shutdown.json", canonical(r.shutdown))
    journal.save(e.TEARDOWN, envelope(journal.ref, e.TEARDOWN, r.teardown))
    if (not complete_history or not acquisition_ok or r.shutdown.get("diagnostic_only")
            or (rt.children and not r.shutdown)):
        return
    if "interrupt_final" in rt.faults:
        raise KeyboardInterrupt("synthetic final persistence interruption")
    index = dict(members=dict(files.hashes), samples=len((r.writer or {}).get("samples", [])),
                 state="incomplete" if r.failures else "recorded",
                 failures=[vars(item) for item in r.failures])
    journal.check_bundle(index)
    journal.save(e.FINAL, envelope(journal.ref, e.FINAL, index))


def verify(rt, journal):
    r, files = rt.result, rt.files
    rt.validate(rt.plan)
    require(files.read(e.SPENT) == canonical(e._reference(files.handle._consumption())),
            "consumption mismatch")
    raw = files.read(e.FINAL)
    journal.check_bundle(decode(raw)["data"])
    last, projection = journal.prefix()
    require(canonical(last) == canonical(r.writer), "terminal writer mismatch")
    if e.PROCESSES in files.hashes:
        require(files.read(e.PROCESSES) == canonical(dict(projection, schema=SCHEMA,
                                                         launch_sha256=journal.ref)), "processes")
    if r.shutdown:
        require(decode(files.read("shutdown.json")) == r.shutdown ==
                shutdown.audit(Path(rt.plan["evidence"])), "shutdown mismatch")
    record = decode(files.read(ACQ))
    require(canonical(record) == canonical(r.record) and r.teardown["acquisition_agrees"]
            and not r.shutdown.get("diagnostic_only")
            and r.teardown["recorder"] == recorder(record, files)
            and files.read(e.TEARDOWN) == envelope(journal.ref, e.TEARDOWN, r.teardown),
            "teardown disagreement")
    rows = [decode(line) for line in files.read(SPACE).splitlines()]
    require(rows == r.space and rows and rows[0]["phase"] == "locked"
            and all(row["action"] == storage.decision(row["free"], row["phase"]) for row in rows)
            and min(row["free"] for row in rows) == record["minimum_free"], "monitor mismatch")
    if not r.failures:
        require(r.after_stop["leader_exit"] == record["leader_exit"]
                and r.after_stop["signals"] == record["signals"]
                and r.after_stop["remaining"] == record["remaining"]
                and not r.after_stop["conflicts"] and not r.after_stop["monitor_errors"],
                "inconsistent terminal observations")
        require(record["status"] == "complete" and record["exit_code"] == 0
                and record["leader_exit"] == dict.fromkeys(ORDER, 0)
                and record["remaining"] == {role: [] for role in ORDER} and not record["conflicts"]
                and record["pids"] == w1.PIDS and r.shutdown and not r.shutdown["issues"]
                and not r.teardown["issues"] and record["recorder_flush"] is True
                and record["open_mcap"] == [str(Path(rt.plan["bag"]) / Path(MCAP).name)]
                and rows[-1]["phase"] == "teardown" and len(rt.finished) == 3,
                "incomplete synthetic teardown")
    hashes = {k: files.digest(k) for k in files.hashes if k != e.FINAL}
    index = dict(members=hashes, samples=len((r.writer or {}).get("samples", [])),
                 state="incomplete" if r.failures else "recorded",
                 failures=[vars(item) for item in r.failures])
    require(raw == envelope(journal.ref, e.FINAL, index) and sha(raw) == r.durable[e.FINAL],
            "final evidence disagreement")
    r.digest = sha(raw)


def exercise(rt, journal):
    r = rt.result
    journal.audit = w1._Audit(rt, rt.plan, rt.tree, rt.monotonic_ns)
    r.enter("before_dispatch")
    try:
        rt.invoke(journal)
    except BaseException as exc:
        capture(rt)
        r.fail(r.phases[-1], "supervise", exc)
    else:
        capture(rt)
    if r.record:
        finalize(rt, journal)
        if e.FINAL in r.durable:
            r.enter("verification")
            verify(rt, journal)


class Fixture(Scenario):
    """Use only with unittest's disposable fixture context. No caller-supplied plan."""
    def __init__(self, case):
        super().__init__(case, replace(evidence()[0], end_ns=3600 * SECOND))

    def rehearse(self, *faults, streams=None):
        if streams is not None:
            require(type(streams) is str and streams in ("ordinary", "crossing", "placeholder"),
                    "synthetic streams only")
            from . import w4c
        allowed = {"interrupt_prepare", "interrupt_activity", "interrupt_teardown", "interrupt_final",
                   "refuse", "stop", "decline", "monitor_error", "final_floor", "validation",
                   "publishers", "topics", "closed", "abort", "bad_abort", "abort_bag", "no_metadata",
                   "identify", "continuity", "capacity", "missing", "ambiguous", "conflicting",
                   "unknown", "child_error", "leader_error", "stop_error", "remaining", "conflict",
                   "save_error"}
        require(all(type(f) is str and f in allowed for f in faults), "fixture cases only")
        require(type(self) is Fixture and type(self.fixture) is reservation.SyntheticFixture
                and admission.same_binding(self.fixture._expected,
                                           replace(evidence()[0], end_ns=3600 * SECOND)),
                "independently bound fixture required")
        handle = self.reserve()
        if type(handle) is reservation.Record:
            result = Result(handle, ["reservation"])
            result.fail("reservation", "refused", handle.primary)
            if streams:
                result.diagnostic = w4c.finish(result, {})
            return result
        r = Result(handle.record, ["reservation"])
        try:
            r.enter("reference")
            files = Custody(handle)
            if streams in ("ordinary", "crossing"):
                files.streams = streams
            journal = Journal(files, r, frozenset(faults))
            journal.save(e.SPENT, canonical(journal.launch), "prelaunch")
            r.enter("prepare")
            files.prepare()
            if "interrupt_prepare" in faults:
                raise KeyboardInterrupt("synthetic preparation interruption")
            files.check()
            with Runtime(files, r, journal.faults).session() as rt:
                try:
                    exercise(rt, journal)
                finally:
                    if streams:
                        r.diagnostic = w4c.inspect(rt, journal)
        except BaseException as exc:
            r.fail(r.phases[-1], "lifecycle", exc)
        finally:
            r.enter("ownership")
            try:
                handle._audit()
            except BaseException as exc:
                r.fail("ownership", "audit", exc)
            r.enter("release")
            handle.release()
            for item in [handle.record.primary, *handle.record.secondary]:
                if item:
                    r.fail("release" if item.phase == "release" else "ownership", item.check, item.error)
            r.enter("pending_release" if handle.record.pending_release else "released")
        if streams:
            r.diagnostic = w4c.finish(r, r.diagnostic or {})
        return r
