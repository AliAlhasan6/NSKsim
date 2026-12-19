"""Isolated ordinary-file and synthetic admission exercises. No host provider."""
from dataclasses import asdict, replace
import errno
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments.diagnostics.k4_timing.supervisor import admission as a, reservation as r, storage
from experiments.diagnostics.k4_timing.supervisor.admission_host import PREFERRED, SECOND
from experiments.diagnostics.k4_timing.supervisor.reservation_fs import (
    DESTINATIONS, EXCLUSIVE, LOCKS, MARKER, OWNED)
from experiments.diagnostics.k4_timing.supervisor.test_admission import evidence, stream


class Scenario:
    def __init__(self, case, binding=None):
        b, self.snapshot, self.review = evidence()
        self.binding = binding or b
        self.fixture = case.enterContext(r.SyntheticFixture(self.binding))
        self.root = self.fixture.root
        self.marker = self.root / MARKER
        self.paths = dict(zip(a.ROOTS, (self.root / p for p in DESTINATIONS)))
        self.batch, self.runner = (self.root / "locks" / name for name in LOCKS)
        self.length = 1
        self.modify = lambda phase, sample: sample
        self.edit = lambda i, fast, slow: None

    def findings(self, phase):
        self.length += 1
        window = stream(self.binding, self.edit, length=self.length)
        unused = phase in ("initial", "locked")
        free = phase == "initial"
        absent = (True,)*5 if phase not in ("prepared", "continuity") else (
            True, False, True, False, False)
        s = replace(self.snapshot, binding=self.binding, at_ns=window.now_ns, absent=absent,
                    marker_unused=unused, batch_free=free, runner_free=free)
        grant = r.SyntheticGrant(r.PURPOSE, self.fixture.operation, self.binding, True, unused)
        return self.modify(phase, r.Findings(grant, self.review, s, window, True))

    def reserve(self, *args):
        return self.fixture.reserve(self.findings, *args)

    def lockable(self):
        for path in self.batch, self.runner:
            with path.open("r+") as handle:
                fcntl.flock(handle, EXCLUSIVE)


class Reservation(unittest.TestCase):
    def setUp(self):
        self.s = Scenario(self)

    def failed(self, result, phase=None):
        self.assertIsInstance(result, r.Record)
        self.assertIsNotNone(result.primary)
        if phase:
            self.assertEqual(result.primary.phase, phase)
        self.assertEqual(result.phases[-1], "release")
        return [f.check for f in [result.primary, *result.secondary]]

    def test_retained(self):
        s = self.s
        handle = s.reserve()
        self.assertNotIsInstance(handle, r.Record, handle)
        record = handle.record
        self.assertEqual(record.locks, list(LOCKS))
        self.assertEqual(record.marker, "durable")
        payload = a.decode(s.marker.read_bytes())
        self.assertEqual(payload["operation"], s.fixture.operation)
        self.assertEqual(payload["state"], "consumed")
        self.assertEqual(a.w2.canonical(payload["binding"]), a.w2.canonical(asdict(s.binding)))
        self.assertEqual(s.marker.stat().st_mode & 0o7777, 0o600)
        for fd, path in zip(handle.handoff, (s.runner, s.batch)):
            self.assertFalse(os.get_inheritable(fd))
            self.assertTrue(os.path.samefile(fd, path))
            with path.open("r+") as contender, self.assertRaises(BlockingIOError):
                fcntl.flock(contender, EXCLUSIVE)
        for name in OWNED:
            path = s.paths[name]
            self.assertEqual(path.stat().st_mode & 0o7777, 0o700)
            self.assertEqual(list(path.iterdir()), [])
        for name in ("bag", "report"):
            self.assertFalse(os.path.lexists(s.paths[name]))
        self.assertIs(handle.revalidate(), handle)
        for entry in record.assessments:
            result = entry["result"]
            self.assertEqual(result["technical"], a.PASS)
            self.assertFalse(result["launch_eligible"])
            self.assertEqual(result["authorization"], a.BLOCK)
            self.assertEqual(result["execution"], "NOT_STARTED")
            self.assertEqual(result["rows"]["host.between_polls"]["state"], a.UNKNOWN)
        self.assertIs(handle.release(), handle.release())
        self.assertIsNone(record.primary)
        self.assertTrue(all(ok for _, _, ok in record.release))
        self.assertEqual([k for k, op, _ in record.release if op == "unlock"], list(LOCKS[::-1]))
        self.assertEqual([k for k, op, _ in record.release if op == "close"], record.acquired[::-1])
        with self.assertRaises(ValueError):
            handle.revalidate()
        s.lockable()

    def test_duplicate_while_active_and_released(self):
        h = self.s.reserve()
        before = self.s.marker.read_bytes()
        duplicate = self.s.reserve()
        self.assertEqual(duplicate.primary.check, "fixture")
        self.assertIs(h.revalidate(), h)
        h.release()
        self.assertIn(MARKER, self.failed(self.s.reserve(), "parents"))
        self.assertEqual(self.s.marker.read_bytes(), before)

    def test_owner_change(self):
        h = self.s.reserve()
        # Substitute only metadata, never change the user or group.
        with patch.object(os, "geteuid", return_value=os.geteuid()+1):
            result = h.revalidate()
        checks = self.failed(result, "continuity")
        self.assertTrue(set((*LOCKS, MARKER, *OWNED)) <= set(checks))
        self.s.lockable()

    def test_root_replaced(self):
        s = self.s
        h = s.reserve()
        alternate = self.enterContext(TemporaryDirectory(dir="/tmp"))
        moved = s.root.rename(Path(alternate) / "moved")
        try:
            s.root.mkdir(mode=0o700)
            self.assertIn(".", self.failed(h.revalidate(), "continuity"))
            self.assertEqual(list(s.root.iterdir()), [])
        finally:
            moved.rename(s.root)

    def test_recycled_descriptor(self):
        h = self.s.reserve()
        fd = h.handoff[0]
        with (self.s.root / "other").open("x") as other:
            os.dup2(other.fileno(), fd, inheritable=False)
            try:
                self.failed(h.revalidate(), "continuity")
                self.assertTrue(os.path.samefile(fd, other.fileno()))
            finally:
                os.close(fd)
        self.s.lockable()

    def test_close_error_keeps_primary(self):
        h = self.s.reserve()
        runner, batch = h.handoff
        self.s.paths["bag"].touch()
        close = os.close
        def close_error(fd):
            close(fd)
            if fd == runner:
                raise OSError("close failed")
        with patch.object(os, "close", side_effect=close_error):
            record = h.revalidate()
        checks = self.failed(record, "continuity")
        self.assertEqual(record.primary.check, "bag")
        self.assertIn("close .runner.lock", checks)
        self.assertIn((LOCKS[0], "close", True), record.release)
        with self.assertRaises(OSError):
            os.fstat(batch)
        self.s.lockable()

    def test_batch_conflict(self):
        with self.s.batch.open("r+") as f:
            fcntl.flock(f, EXCLUSIVE)
            result = self.s.reserve()
            self.failed(result, LOCKS[0])
            self.assertFalse(result.locks)
            self.assertFalse(self.s.marker.exists())

    def test_runner_conflict(self):
        with self.s.runner.open("r+") as f:
            fcntl.flock(f, EXCLUSIVE)
            result = self.s.reserve()
            self.failed(result, LOCKS[1])
            self.assertEqual(result.locks, [LOCKS[0]])
            self.assertIn((LOCKS[0], "unlock", True), result.release)
            with self.s.batch.open("r+") as batch:
                fcntl.flock(batch, EXCLUSIVE)

    def test_process_contention(self):
        handle = self.s.reserve()
        code = """
import fcntl
for name in ('.batch.lock', '.runner.lock'):
    with open(name, 'r+') as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('busy')
        else:
            print('free')
"""
        def probe():
            return subprocess.run([sys.executable, "-IBS", "-c", code], check=True,
                                  cwd=self.s.root / "locks", capture_output=True,
                                  timeout=5, text=True).stdout.splitlines()
        self.assertEqual(probe(), ["busy", "busy"])
        handle.release()
        self.assertEqual(probe(), ["free", "free"])

    def test_killed_after_consumption(self):
        # Fork a copy of the isolated fixture. The parent has no reservation
        # descriptors or spent flag. Only the durable marker can stop replay.
        pid = os.fork()
        if pid == 0:
            try:
                signal.alarm(4)
                def terminate(phase):
                    if phase == "trace":
                        os.kill(os.getpid(), signal.SIGKILL)
                self.s.reserve(terminate)
            finally:
                os._exit(99)
        _, status = os.waitpid(pid, 0)
        self.assertEqual(os.waitstatus_to_exitcode(status), -signal.SIGKILL)
        self.s.lockable()
        self.assertTrue(self.s.paths["evidence"].is_dir())
        self.assertFalse(self.s.paths["trace"].exists())
        before = self.s.marker.read_bytes()
        self.assertIn(MARKER, self.failed(self.s.reserve(), "parents"))
        self.assertEqual(before, self.s.marker.read_bytes())

    def test_missing_lock(self):
        self.s.runner.unlink()
        self.failed(self.s.reserve(), "parents")
        self.assertFalse(self.s.runner.exists())

    def test_invalid_lock_targets(self):
        for target in ("link", "fifo", "mode", "alias", "replacement"):
            with self.subTest(target=target):
                s = Scenario(self)
                s.batch.unlink()
                if target == "fifo":
                    os.mkfifo(s.batch)
                elif target == "link":
                    s.batch.symlink_to(s.runner)
                elif target == "alias":
                    s.batch.hardlink_to(s.runner)
                else:
                    s.batch.touch(mode=0o600 if target == "replacement" else 0o644)
                with patch.object(fcntl, "flock", side_effect=AssertionError) as flock:
                    self.failed(s.reserve(), "parents")
                    flock.assert_not_called()

    def test_lock_replaced_during_acquisition(self):
        def replace_batch(phase):
            if phase == LOCKS[1]:
                self.s.batch.rename(self.s.root / "moved")
                self.s.batch.touch(mode=0o600)
        result = self.s.reserve(replace_batch)
        self.assertIn(LOCKS[0], self.failed(result, "locked"))
        self.assertEqual(result.continuity, "lost")
        self.assertFalse(self.s.marker.exists())

    def test_unverified_flock(self):
        with patch.object(fcntl, "flock", return_value=None):
            self.failed(self.s.reserve(), LOCKS[0])

    def test_closed_descriptor(self):
        h = self.s.reserve()
        os.close(h.handoff[0])
        result = h.revalidate()
        self.failed(result, "continuity")
        self.assertIn((LOCKS[1], "close", False), result.release)
        self.assertIn((LOCKS[0], "unlock", True), result.release)
        self.s.lockable()

    def test_unlocked_descriptor(self):
        h = self.s.reserve()
        fcntl.flock(h.handoff[1], fcntl.LOCK_UN)
        self.failed(h.revalidate(), "continuity")

    def test_unsafe_parent(self):
        (self.s.root / "traces").chmod(0o770)
        self.failed(self.s.reserve(), "parents")

    def test_parent_substitution(self):
        for name in ("locks", "traces"):
            with self.subTest(name=name):
                s = Scenario(self)
                h = s.reserve()
                folder = s.root / name
                moved = folder.rename(s.root / "old")
                if name == "locks":
                    folder.symlink_to(moved)
                else:
                    folder.mkdir(mode=0o700)
                self.assertIn(name, self.failed(h.revalidate(), "continuity"))

    def test_occupied_outputs(self):
        for name in a.ROOTS:
            with self.subTest(name=name):
                s = Scenario(self)
                path = s.paths[name]
                path.symlink_to("missing")
                self.assertIn(name, self.failed(s.reserve(), "parents"))
                self.assertTrue(path.is_symlink())
                self.assertFalse(s.marker.exists())

    def test_under_lock_collision(self):
        def collide(phase):
            if phase == "locked":
                self.s.paths["bag"].write_bytes(b"keep")
        self.failed(self.s.reserve(collide), "locked")
        self.assertEqual(self.s.paths["bag"].read_bytes(), b"keep")
        self.assertFalse(self.s.marker.exists())

    def test_owned_replacement(self):
        for key in OWNED:
            with self.subTest(key=key):
                s = Scenario(self)
                h = s.reserve()
                path = s.paths[key]
                path.rename(s.root / "old")
                path.mkdir(mode=0o700)
                self.assertIn(key, self.failed(h.revalidate(), "continuity"))

    def test_producer_intrusion(self):
        h = self.s.reserve()
        for path in (self.s.paths["evidence"] / "acquisition.json",
                     self.s.paths["bag"], self.s.paths["report"]):
            path.touch()
        checks = self.failed(h.revalidate(), "continuity")
        self.assertTrue({"evidence", "bag", "report"} <= set(checks))

    def test_production_and_traversal(self):
        for path in ("experiments/logs/b3/.batch.lock", "../.runner.lock",
                     "/tmp/elsewhere", "./traces/run", DESTINATIONS[1], DESTINATIONS[3]+"/child"):
            with self.subTest(path=path):
                s = Scenario(self, replace(self.s.binding, destinations=(path, *DESTINATIONS[1:])))
                self.failed(s.reserve(), "initial")
                self.assertFalse(s.marker.exists())
        with self.assertRaises(TypeError):
            r.SyntheticFixture(self.s.binding, root=Path("experiments/logs/b3"))

    def test_alias_parent(self):
        folder = self.s.root / "locks"
        moved = folder.rename(self.s.root / "saved")
        folder.symlink_to(moved)
        with patch.object(fcntl, "flock") as flock:
            self.failed(self.s.reserve(), "parents")
            flock.assert_not_called()

    def test_grant_substitution(self):
        for key, value in dict(revision="c"*40, policy="v1", generation="another",
                               run="different", review_sha256="b"*64, manifest_sha256="c"*64,
                               boot="old", namespace=True, end_ns=1, begin_ns=False,
                               provenance="historical", destinations=DESTINATIONS[::-1]).items():
            with self.subTest(key=key):
                def change(phase, f):
                    binding = replace(f.grant.binding, **{key: value})
                    return replace(f, grant=replace(f.grant, binding=binding))
                self.s.modify = change
                self.assertIn("grant", self.failed(self.s.reserve(), "initial"))

    def test_no_generic_authority(self):
        s = self.s
        for wrong in (None, "PASS", s.review, a.MockOperation(s.binding, True, True),
                      r.SyntheticGrant("live", s.fixture.operation, s.binding, True, True),
                      r.SyntheticGrant(r.PURPOSE, "other", s.binding, True, True),
                      r.SyntheticGrant(r.PURPOSE, s.fixture.operation, s.binding, 1, True),
                      r.SyntheticGrant(r.PURPOSE, s.fixture.operation, s.binding, True, False)):
            s.modify = lambda phase, f: replace(f, grant=wrong)
            self.assertIn("grant", self.failed(s.reserve(), "initial"))

    def test_wrong_policy_and_provenance(self):
        for change in (dict(policy="nsk.k4.admission.offline.v1"), dict(provenance="historical"),
                       dict(provenance="linux"), dict(provenance="synthetic-live")):
            s = Scenario(self, replace(self.s.binding, **change))
            self.failed(s.reserve(), "initial")

    def test_review_only_reseal(self):
        doc = a.decode(self.s.review.retained)
        doc["plan"]["review_only"] = False
        raw = a.w2.canonical(doc)
        s = Scenario(self, replace(self.s.binding, review_sha256=a.sha(raw)))
        s.review = a.Review(raw, raw)
        self.assertIn("review.review_only", self.failed(s.reserve(), "initial"))

    def test_changed_review_under_locks(self):
        def modify(phase, f):
            if phase == "locked":
                return replace(f, review=replace(f.review, reconstructed=b"other"))
            return f
        self.s.modify = modify
        self.assertIn("review.reconstruction", self.failed(self.s.reserve(), "locked"))
        self.assertFalse(self.s.marker.exists())

    def test_expired_after_locking(self):
        s = Scenario(self, replace(self.s.binding, end_ns=SECOND))
        self.assertIn("interval", self.failed(s.reserve(), "locked"))
        s.lockable()

    def test_multiple_failures(self):
        def modify(phase, f):
            if phase == "locked":
                return replace(f, snapshot=replace(f.snapshot, revision="b"*40,
                               runtime_compatible=None, discovery_matches=False),
                               window=replace(f.window, epoch_reliable=False,
                                              events=f.window.events[:-1]))
            return f
        self.s.modify = modify
        checks = self.failed(self.s.reserve(), "locked")
        self.assertTrue({"repository.revision", "runtime_compatible", "discovery_matches",
                         "wall_clock", "pending"} <= set(checks))

    def test_pending_alone(self):
        self.s.modify = lambda phase, f: replace(f, window=replace(
            f.window, events=f.window.events[:-1]))
        record = self.s.reserve()
        self.assertIn("pending", self.failed(record, "initial"))
        self.assertEqual(record.assessments[0]["result"]["technical"], a.UNKNOWN)

    def test_unknown(self):
        self.s.snapshot = replace(self.s.snapshot, runtime_compatible=None)
        self.assertIn("runtime_compatible", self.failed(self.s.reserve(), "initial"))

    def test_late_adverse_evidence(self):
        def late(phase, f):
            w = stream(self.s.binding, length=3)
            e = list(w.events)
            last = replace(e[4], at_ns=2*SECOND, epoch_ns=2*SECOND)
            last.raw["filesystem"]["available"] = storage.STOP
            last.raw["visibility"]["init_ns"] = 999
            return replace(f, snapshot=replace(f.snapshot, at_ns=w.now_ns),
                           window=replace(w, events=tuple(e[:4] + [e[5], last])))
        self.s.modify = late
        checks = self.failed(self.s.reserve(), "initial")
        self.assertTrue({"storage.stop_observed", "host.contradiction", "continuity"} <= set(checks))

    def test_changed_operation_in_retention(self):
        h = self.s.reserve()
        self.s.modify = lambda phase, f: replace(f, grant=replace(f.grant, operation="other"))
        self.assertIn("grant", self.failed(h.revalidate(), "continuity"))
        self.s.lockable()

    def test_unspent_claim_after_consumption(self):
        self.s.modify = lambda phase, f: replace(f, grant=replace(f.grant, unused=True))
        self.assertIn("grant", self.failed(self.s.reserve(), "consumed"))

    def test_contradictory_ownership(self):
        h = self.s.reserve()
        self.s.modify = lambda phase, f: replace(f, snapshot=replace(
            f.snapshot, marker_unused=True, absent=(True,)*5))
        self.assertIn("current.marker_unused", self.failed(h.revalidate(), "continuity"))

    def test_replayed_finding(self):
        def replay(phase, f):
            w = stream(self.s.binding)
            return replace(f, snapshot=replace(f.snapshot, at_ns=w.now_ns), window=w)
        self.s.modify = replay
        self.assertIn("stream", self.failed(self.s.reserve(), "locked"))

    def test_filesystem_identity(self):
        self.s.edit = lambda i, fast, slow: fast["filesystem"]["identity"].update(fsid=10)
        self.assertIn("filesystem", self.failed(self.s.reserve(), "initial"))

    def test_nested_mount(self):
        self.s.modify = lambda phase, f: replace(f, single_mount=phase == "initial")
        self.assertIn("mount", self.failed(self.s.reserve(), "locked"))

    def test_storage_limits(self):
        for free in (storage.FLOOR-1, storage.FLOOR, storage.STOP, storage.STOP+1,
                     storage.LAUNCH-1, storage.LAUNCH, PREFERRED-1, PREFERRED):
            with self.subTest(free=free):
                s = Scenario(self)
                s.edit = lambda i, fast, slow: fast["filesystem"].update(available=free)
                result = s.reserve()
                if free < storage.LAUNCH:
                    self.failed(result, "initial")
                    self.assertFalse(s.marker.exists())
                    assessment = result.assessments[0]["result"]
                    self.assertEqual(assessment["rows"]["storage.active"]["detail"],
                                     storage.decision(free, "active"))
                    self.assertEqual("storage.stop_observed" in assessment["blockers"],
                                     free <= storage.STOP)
                else:
                    record = result.release()
                    self.assertIsNone(record.primary)
                    for item in record.assessments:
                        self.assertEqual(item["result"]["technical"],
                                         a.QUALIFIED if free < PREFERRED else a.PASS)

    def test_storage_later_phases(self):
        for i, stage in enumerate(("locked", "consumed", "prepared", "continuity"), 2):
            with self.subTest(stage=stage):
                s = Scenario(self)
                def decline(index, fast, slow):
                    if index == i:
                        fast["filesystem"]["available"] = storage.LAUNCH-1
                s.edit = decline
                result = s.reserve()
                if stage == "continuity":
                    result = result.revalidate()
                self.assertIn("storage.prelaunch", self.failed(result, stage))
                self.assertEqual(s.marker.exists(), stage != "locked")
                self.assertEqual(result.assessments[-1]["result"]["rows"]
                                 ["storage.available"]["detail"], storage.LAUNCH-1)
                s.lockable()

    def test_interruption_every_phase(self):
        phases = ("initial", "parents", *LOCKS, "locked", "consume", "entry", "persist",
                  "consumed", *OWNED, "prepared", "retained", "continuity", "release")
        for index, phase in enumerate(phases):
            with self.subTest(phase=phase):
                s = Scenario(self)
                def interrupt(step):
                    if step == phase:
                        raise KeyboardInterrupt
                result = s.reserve(interrupt)
                if phase == "continuity":
                    result = result.revalidate()
                if phase == "release":
                    result = result.release()
                self.failed(result, phase)
                self.assertIn("KeyboardInterrupt", result.primary.error)
                s.lockable()
                self.assertEqual(s.marker.exists(), index >= phases.index("entry"))
                if s.marker.exists():
                    before = s.marker.read_bytes()
                    self.failed(s.reserve(), "parents")
                    self.assertEqual(s.marker.read_bytes(), before)
                if phase == "trace":
                    self.assertTrue(s.paths["evidence"].is_dir())
                    self.assertFalse(s.paths["trace"].exists())
                    self.assertIn(DESTINATIONS[3], result.paths)

    def test_fsync_failure(self):
        for n in range(3):
            s = Scenario(self)
            with patch.object(os, "fsync", side_effect=[None]*n + [OSError("sync")]):
                result = s.reserve()
            self.failed(result)
            self.assertEqual(result.marker, "created")
            self.assertEqual(result.paths, [MARKER])
            self.failed(s.reserve(), "parents")
            s.lockable()

    def test_short_write(self):
        write = os.write
        with patch.object(os, "write", side_effect=lambda fd, data: write(fd, data[:7])):
            record = self.s.reserve()
        self.failed(record, "entry")
        self.assertEqual(self.s.marker.stat().st_size, 7)
        self.failed(self.s.reserve(), "parents")
        self.assertEqual(self.s.marker.stat().st_size, 7)

    def test_marker_collision(self):
        self.s.marker.touch()
        self.assertIn(MARKER, self.failed(self.s.reserve(), "parents"))
        self.assertEqual(self.s.marker.read_bytes(), b"")

    def test_marker_tampering(self):
        for change in ("replace", "modify", "mode", "link", "remove"):
            with self.subTest(change=change):
                s = Scenario(self)
                handle = s.reserve()
                if change == "modify":
                    s.marker.write_bytes(b"corrupt")
                elif change == "mode":
                    s.marker.chmod(0o644)
                else:
                    old = s.marker.rename(s.root / "old")
                    if change == "link":
                        s.marker.symlink_to(old)
                    elif change == "replace":
                        s.marker.touch(mode=0o600)
                        s.marker.write_bytes(old.read_bytes())
                self.assertIn(MARKER, self.failed(handle.revalidate(), "continuity"))
                self.failed(s.reserve(), "parents")

    def test_spent_marker_alone(self):
        s = self.s
        def fail(phase):
            if phase == "consumed":
                raise OSError("no preparation")
        self.failed(s.reserve(fail), "consumed")
        s.marker.rename(s.root / "moved")
        self.failed(s.reserve(), "parents")
        self.assertFalse(s.marker.exists())

    def test_release_and_report_failure(self):
        class Broken(Exception):
            def __str__(self):
                raise ValueError("report unavailable")

        def fail(phase):
            if phase == "scratch":
                raise Broken()

        flock = fcntl.flock
        def unlock_error(fd, flags):
            if flags == fcntl.LOCK_UN:
                raise OSError("unlock")
            return flock(fd, flags)

        with patch.object(fcntl, "flock", side_effect=unlock_error):
            record = self.s.reserve(fail)
        self.failed(record, "scratch")
        self.assertIn("Broken", record.primary.error)
        self.assertEqual([x.check for x in record.secondary],
                         ["report", "unlock .runner.lock", "unlock .batch.lock"])
        self.assertEqual([k for k, op, ok in record.release if op == "close" and ok],
                         record.acquired[::-1])
        self.s.lockable()


class OwnershipCorrections(unittest.TestCase):
    def assert_busy(self, path):
        with path.open("r+") as probe, self.assertRaises(BlockingIOError):
            fcntl.flock(probe, EXCLUSIVE)

    def test_same_inode_independent_open(self):
        for index, key in enumerate(reversed(LOCKS)):
            with self.subTest(key=key):
                s = Scenario(self)
                h = s.reserve()
                fd = h.handoff[index]
                path = (s.runner, s.batch)[index]
                with path.open("r+") as other:
                    os.dup2(other.fileno(), fd, inheritable=False)
                    try:
                        # The private original still owns the flock.
                        with self.assertRaises(BlockingIOError):
                            fcntl.flock(other, EXCLUSIVE)
                        result = h.revalidate()
                        self.assertIs(result, h.release())
                        self.assertEqual(result.primary.check, key)
                        self.assertIn((key, "foreign", False), result.release)
                        self.assertTrue(os.path.samefile(fd, path))
                        s.lockable()
                    finally:
                        os.close(fd)

    def test_foreign_exclusive_survives(self):
        for index, key in enumerate(reversed(LOCKS)):
            for same in (True, False):
                with self.subTest(key=key, same=same):
                    s = Scenario(self)
                    h = s.reserve()
                    fd = h.handoff[index]
                    path = (s.runner, s.batch)[index] if same else s.root / "other"
                    with path.open("r+" if same else "x+") as other:
                        if same:
                            # Explicitly lose the original lock before substitution.
                            fcntl.flock(fd, fcntl.LOCK_UN)
                        os.dup2(other.fileno(), fd, inheritable=False)
                        try:
                            fcntl.flock(other, EXCLUSIVE)
                            self.assert_busy(path)
                            result = h.revalidate()
                            self.assertIs(result, h.release())
                            self.assertIn((key, "foreign", False), result.release)
                            self.assertTrue(os.path.samefile(fd, path))
                            self.assert_busy(path)
                        finally:
                            os.close(fd)
                    s.lockable()

    def test_duplicate_and_loss(self):
        for index, key in enumerate(reversed(LOCKS)):
            with self.subTest(key=key):
                s = Scenario(self)
                h = s.reserve()
                fd = h.handoff[index]
                authority = h._lease._owners[key]
                self.assertNotEqual(fd, authority)
                self.assertFalse(os.get_inheritable(authority))
                self.assertFalse(os.get_inheritable(fd))
                self.assertIs(h.revalidate(), h)
                os.close(fd)
                self.assert_busy((s.runner, s.batch)[index])
                result = h.revalidate()
                self.assertIn((key, "missing", False), result.release)
                self.assertIn((key, "unlock", True), result.release)
                s.lockable()

    def test_no_identity_primitive(self):
        for error in (OSError(errno.EINVAL, "unsupported"), AttributeError("F_OFD_GETLK")):
            s = Scenario(self)
            with patch.object(fcntl, "fcntl", side_effect=error):
                result = s.reserve()
            self.assertEqual(result.primary.phase, LOCKS[0])
            self.assertEqual(result.locks, [])
            self.assertFalse(s.marker.exists())
            s.lockable()

    def test_inconclusive_query_leaves_replacement_untouched(self):
        s = Scenario(self)
        h = s.reserve()
        fd = h.handoff[0]
        with s.runner.open("r+") as other:
            fcntl.flock(fd, fcntl.LOCK_UN)
            os.dup2(other.fileno(), fd, inheritable=False)
            try:
                fcntl.flock(other, EXCLUSIVE)
                query = fcntl.fcntl

                def uncertain(n, cmd, arg):
                    if n == fd:
                        raise OSError(errno.EBADF, "query unavailable")
                    return query(n, cmd, arg)

                with patch.object(fcntl, "fcntl", side_effect=uncertain):
                    record = h.revalidate()
                self.assertIn(LOCKS[1], record.pending_release)
                self.assert_busy(s.runner)
                self.assertIs(h.release(), record)
                self.assertFalse(record.pending_release)
                self.assertIn((LOCKS[1], "foreign", False), record.release)
                self.assertTrue(os.path.samefile(fd, other.fileno()))
                self.assert_busy(s.runner)
            finally:
                os.close(fd)
        s.lockable()

    def interrupt_identity(self, h, target, count):
        original = os.fstat
        calls = []

        def interrupt(fd):
            if fd == target and (MARKER, "close", True) in h.record.release:
                calls.append(fd)
                if len(calls) <= count:
                    raise InterruptedError("release verification")
            return original(fd)

        with patch.object(os, "fstat", side_effect=interrupt):
            result = h.release()
        self.assertEqual(len(calls), 2)
        return result

    def test_interrupted_once(self):
        for index, key in enumerate(reversed(LOCKS)):
            for private in (True, False):
                with self.subTest(key=key, private=private):
                    s = Scenario(self)
                    h = s.reserve()
                    fd = h._lease._owners[key] if private else h.handoff[index]
                    label = "private " + key if private else key
                    record = self.interrupt_identity(h, fd, 1)
                    self.assertEqual(record.primary.check, "identity " + label)
                    self.assertIn("InterruptedError", record.primary.error)
                    self.assertIn((label, "identity", False), record.release)
                    self.assertIn((label, "recovered", True), record.release)
                    self.assertFalse(record.pending_release)
                    self.assertEqual([k for k, op, ok in record.release if op == "unlock" and ok],
                                     list(reversed(LOCKS)))
                    with self.assertRaises(OSError):
                        os.fstat(fd)
                    history = list(record.release)
                    self.assertEqual(h.release().release, history)
                    s.lockable()

    def test_persistent_interruption(self):
        for index, key in enumerate(reversed(LOCKS)):
            for private in (True, False):
                with self.subTest(key=key, private=private):
                    s = Scenario(self)
                    h = s.reserve()
                    fd = h._lease._owners[key] if private else h.handoff[index]
                    record = self.interrupt_identity(h, fd, 10)
                    first = record.primary
                    self.assertEqual(set(record.pending_release), {key})
                    self.assertEqual(len(record.secondary), 1)
                    self.assertTrue(os.path.samefile(fd, (s.runner, s.batch)[index]))
                    self.assertEqual(s.reserve().primary.check, "fixture")
                    with (s.batch, s.runner)[index].open("r+") as probe:
                        fcntl.flock(probe, EXCLUSIVE)
                    if private:
                        self.assert_busy((s.runner, s.batch)[index])
                    else:
                        s.lockable()
                    self.assertIs(s.fixture.release(), record)
                    self.assertFalse(record.pending_release)
                    self.assertIs(record.primary, first)
                    self.assertEqual(record.release.count((key, "unlock", True)), 1)
                    with self.assertRaises(OSError):
                        os.fstat(fd)
                    s.lockable()

    def test_recovery_with_secondary_failure(self):
        s = Scenario(self)
        h = s.reserve()
        s.paths["report"].touch()
        runner, batch = h.handoff
        close = os.close
        attempts = []

        def ambiguous(fd):
            close(fd)
            if fd == batch:
                attempts.append(fd)
                raise InterruptedError("ambiguous close")

        with patch.object(os, "close", side_effect=ambiguous):
            result = self.interrupt_identity(h, runner, 1)
            h.release()
        self.assertEqual(result.primary.check, "report")
        self.assertEqual([f.check for f in result.secondary],
                         ["identity .runner.lock", "close .batch.lock"])
        self.assertEqual(attempts, [batch])
        self.assertIn((LOCKS[0], "close", False), result.release)
        s.lockable()

    def reject_early(self, s):
        s.modify = lambda phase, f: replace(f, single_mount=False)
        with patch.object(os, "stat") as stat, patch.object(os, "open") as opened:
            result = s.reserve()
            stat.assert_not_called()
            opened.assert_not_called()
        self.assertEqual(result.primary.check, "mount")
        self.assertEqual(result.marker_check, "unexamined")
        return result.marker

    def test_prior_durable_marker(self):
        s = Scenario(self)
        self.assertEqual(s.reserve().release().marker_check, "verified")
        before = s.marker.read_bytes()
        self.assertEqual(self.reject_early(s), "durable")
        self.assertEqual(s.marker.read_bytes(), before)
        s.modify = lambda phase, f: f
        again = s.reserve()
        self.assertEqual((again.marker, again.marker_check), ("durable", "occupied"))
        self.assertIsNotNone(again.primary)

    def test_unexamined_and_absent(self):
        s = Scenario(self)
        self.assertEqual(self.reject_early(s), "unknown")
        s.modify = lambda phase, f: f
        with s.batch.open("r+") as lock:
            fcntl.flock(lock, EXCLUSIVE)
            result = s.reserve()
        self.assertEqual((result.marker, result.marker_check), ("unspent", "absent"))
        self.assertEqual(self.reject_early(s), "unknown")

    def test_prior_partial_and_occupied(self):
        s = Scenario(self)
        with patch.object(os, "fsync", side_effect=OSError("interrupted")):
            result = s.reserve()
        self.assertEqual(result.marker, "created")
        self.assertEqual(self.reject_early(s), "created")
        self.assertEqual(s.marker.read_bytes(), b"")
        s = Scenario(self)
        s.marker.write_bytes(b"occupied")
        self.assertEqual(s.reserve().marker, "occupied")
        self.assertEqual(self.reject_early(s), "occupied")
        self.assertEqual(s.marker.read_bytes(), b"occupied")

    def test_ambiguous_open(self):
        s = Scenario(self)
        original = os.open

        def uncertain(name, *args, **kwargs):
            if name == MARKER:
                raise OSError("uncertain creation")
            return original(name, *args, **kwargs)

        with patch.object(os, "open", side_effect=uncertain):
            result = s.reserve()
        self.assertEqual((result.marker, result.marker_check), ("uncertain", "absent"))
        self.assertEqual(self.reject_early(s), "uncertain")
        s.modify = lambda phase, f: f
        self.assertIsNotNone(s.reserve().primary)
        self.assertFalse(s.marker.exists())


if __name__ == "__main__":
    unittest.main()
