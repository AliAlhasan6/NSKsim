"""W4a synthetic fixtures only. W1 reads a separate disposable fake proc tree."""
from copy import deepcopy
from dataclasses import replace
import fcntl
from itertools import count
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments.diagnostics.k4_timing.supervisor import evidence as e, storage
from experiments.diagnostics.k4_timing.supervisor.admission_host import PREFERRED
from experiments.diagnostics.k4_timing.supervisor.reservation_fs import EXCLUSIVE, LOCKS, RUN
from experiments.diagnostics.k4_timing.supervisor.test_reservation import Scenario

# The existing standalone W1 fixtures use sibling imports.
sys.path.insert(0, str(Path(__file__).parent))
from experiments.diagnostics.k4_timing.supervisor import test_writers as w1


def observations(case, fault=None):
    root = Path(case.enterContext(TemporaryDirectory()))
    plan = w1.fixture(root)
    # Use the reservation's run name from the start in the W1 fixture.
    old = plan["run"]
    for key in ("trace", "evidence"):
        path = Path(plan[key])
        path.rename(path.with_name(path.name.replace(old, RUN)))
    plan = json.loads(json.dumps(plan).replace(old, RUN))
    tree = w1.Tree(root, plan)
    rt = w1.Offline(root)
    audit = w1._Audit(rt, plan, tree, count(1).__next__)
    rt.children[w1.SIM] = rt.handle(plan["commands"][w1.SIM])
    if fault == "identify":
        tree.partial.unlink()
        with case.assertRaises(ValueError):
            audit.identify()
        return (audit.evidence,)
    if fault == "discovery":
        tree.child_list.write_text("11 12")
        with case.assertRaises(ValueError):
            audit.identify()
        return (audit.evidence,)
    audit.identify()
    first = audit.evidence
    if fault == "continuity":
        (tree.pose / "stat").write_text(w1.stat_line(12, ticks=200))
        with case.assertRaises(ValueError):
            audit.continuity()
    else:
        audit.continuity()
    return first, audit.evidence


class Evidence(unittest.TestCase):
    def setUp(self):
        self.s = Scenario(self)
        self.directory = self.s.paths["evidence"]
        self.snapshots = observations(self)
        self.teardown = dict(source="synthetic", operation=self.s.fixture.operation, run=RUN,
                             acquisition_error=None, teardown_errors=[], leader_exit={"sim": 0},
                             native={role: dict(pid=pid, started_ticks=100, returncode=0)
                                     for role, pid in w1.PIDS.items()})

    def persist(self, free=lambda phase: PREFERRED):
        return e.persist(self.s.reserve(), self.snapshots, self.teardown, free)

    def files(self):
        return {p.name: p.read_bytes() for p in self.directory.iterdir()}

    def verify(self, outcome):
        return e.verify(self.files(), self.s.marker.read_bytes(), outcome.digest)

    def test_complete(self):
        result = self.persist()
        self.assertTrue(result.complete, result)
        self.assertEqual(self.verify(result)["state"], "recorded")
        files = self.files()
        self.assertEqual(set(files), {e.SPENT, *e.WRITERS[:2], e.PROCESSES, e.TEARDOWN, e.FINAL})
        for name, raw in files.items():
            self.assertEqual((self.directory / name).stat().st_mode & 0o7777, 0o600)
            self.assertEqual(e.sha(raw), result.durable[name])
            self.assertNotIn(w1.SECRET.encode(), raw)
        launch = e.decode(files[e.SPENT])
        self.assertEqual(launch["consumption"], e.decode(self.s.marker.read_bytes()))
        self.assertEqual(launch["authorization"], "BLOCK")
        self.assertFalse(launch["launch_eligible"])
        self.assertEqual(launch["execution"], "NOT_STARTED")
        for i, original in enumerate(self.snapshots):
            self.assertEqual(e.canonical(e.decode(files[e.WRITERS[i]])["data"]),
                             e.canonical(original))
        projection = e.decode(files[e.PROCESSES])
        self.assertEqual(projection["roles"], {k: [v] for k, v in w1.PIDS.items()})
        self.assertEqual([p["ppid"] for p in projection["processes"]], [1, 10, 10, 10])
        self.assertEqual(e.decode(files[e.TEARDOWN])["data"], self.teardown)
        self.assertEqual(result.reservation.marker_check, "verified")
        self.assertIsNone(result.reservation.primary)
        self.assertFalse(result.reservation.pending_release)
        self.s.lockable()
        self.assertIsNotNone(self.s.reserve().primary)
        self.assertEqual(self.files(), files)

    def test_ownership_transitions(self):
        handle = self.s.reserve()
        seen = []

        def observe(phase):
            seen.append(set(self.files()))
            for path in (self.s.batch, self.s.runner):
                with path.open("r+") as other, self.assertRaises(BlockingIOError):
                    fcntl.flock(other, EXCLUSIVE)
            for key in ("bag", "report"):
                self.assertFalse(os.path.lexists(self.s.paths[key]))
            for key in ("trace", "scratch"):
                self.assertEqual(list(self.s.paths[key].iterdir()), [])
            return storage.LAUNCH

        result = e.persist(handle, self.snapshots, self.teardown, observe)
        self.assertTrue(result.complete)
        names = [e.SPENT, *e.WRITERS[:2], e.PROCESSES, e.TEARDOWN, e.FINAL]
        self.assertEqual(seen, [set(names[:i+j]) for i in range(len(names)) for j in (0, 1)])
        self.assertEqual([k for k, op, ok in result.reservation.release if op == "unlock" and ok],
                         list(reversed(LOCKS)))
        with self.assertRaises(ValueError):
            e.persist(handle, self.snapshots, self.teardown, observe)

    def test_transition_requires_empty(self):
        h = self.s.reserve()
        (self.directory / e.SPENT).write_bytes(b"occupied")
        result = e.persist(h, self.snapshots, self.teardown, lambda phase: PREFERRED)
        self.assertFalse(result.complete)
        self.assertEqual(self.files(), {e.SPENT: b"occupied"})

    def disturb(self, callback):
        h = self.s.reserve()
        done = False

        def inject(phase):
            nonlocal done
            if not done and (self.directory / e.SPENT).exists():
                done = True
                callback(h)
            return PREFERRED

        result = e.persist(h, self.snapshots, self.teardown, inject)
        self.assertTrue(done)
        self.assertFalse(result.complete)
        self.assertIsNotNone(result.reservation.primary)
        self.s.lockable()
        return result

    def test_unexpected_child(self):
        self.disturb(lambda h: (self.directory / "another").mkdir())

    def test_producer_collision(self):
        path = self.directory / "acquisition.json"
        self.disturb(lambda h: path.write_bytes(b"producer"))
        self.assertEqual(path.read_bytes(), b"producer")

    def test_future_member_collision(self):
        path = self.directory / e.WRITERS[0]
        self.disturb(lambda h: path.write_bytes(b"collision"))
        self.assertEqual(path.read_bytes(), b"collision")

    def test_symlink(self):
        def replace_member(h):
            p = self.directory / e.SPENT
            p.symlink_to(p.rename(self.s.root / "other"))
        self.disturb(replace_member)

    def test_hardlink_alias(self):
        self.disturb(lambda h: (self.s.root / "alias").hardlink_to(self.directory / e.SPENT))

    def test_same_bytes_replacement(self):
        def replace_member(h):
            p = self.directory / e.SPENT
            backup = p.rename(self.s.root / "original")
            p.touch(mode=0o600)
            p.write_bytes(backup.read_bytes())
        self.disturb(replace_member)

    def test_changed_mode(self):
        self.disturb(lambda h: (self.directory / e.SPENT).chmod(0o644))

    def test_directory_substitution(self):
        def substitute(h):
            self.directory.rename(self.s.root / "old")
            self.directory.mkdir(mode=0o700)
        self.disturb(substitute)
        self.assertEqual(self.files(), {})

    def test_descriptor_substitution(self):
        with (self.s.root / "foreign").open("x+") as other:
            def substitute(h):
                self.fd = h._lease.fds[e.SPENT]
                os.dup2(other.fileno(), self.fd, inheritable=False)
            try:
                self.disturb(substitute)
                self.assertTrue(os.path.samefile(self.fd, other.fileno()))
            finally:
                os.close(self.fd)

    def test_lost_lock(self):
        self.disturb(lambda h: os.close(h.handoff[0]))

    def test_consumption_required(self):
        for fault in ("missing", "corrupt", "uncertain", "substitution"):
            with self.subTest(fault=fault):
                s = Scenario(self)
                h = s.reserve()
                if fault == "missing":
                    s.marker.unlink()
                elif fault == "corrupt":
                    s.marker.write_bytes(b"corrupt")
                elif fault == "uncertain":
                    h.record.marker = "uncertain"
                else:
                    h._operation = "synthetic-only/other"
                teardown = dict(self.teardown, operation=s.fixture.operation)
                result = e.persist(h, self.snapshots, teardown, lambda phase: PREFERRED)
                self.assertFalse(result.complete)
                self.assertEqual(list(s.paths["evidence"].iterdir()), [])
                s.lockable()

    def test_partial_launch_record(self):
        h = self.s.reserve()
        write = os.write
        with patch.object(os, "write", side_effect=lambda fd, data: write(fd, data[:7])):
            result = e.persist(h, self.snapshots, self.teardown, lambda phase: PREFERRED)
        self.assertFalse(result.complete)
        self.assertEqual(result.reservation.marker, "durable")
        self.assertFalse(result.durable)
        before = self.files()
        self.assertEqual(len(before[e.SPENT]), 7)
        self.assertIsNotNone(self.s.reserve().primary)
        self.assertEqual(before, self.files())
        self.s.lockable()

    def test_interrupted_and_failed_sync(self):
        for n in (1, 2, 3):
            for error in (KeyboardInterrupt(), OSError("sync")):
                with self.subTest(call=n, error=error):
                    s = Scenario(self)
                    h = s.reserve()
                    with patch.object(os, "fsync", side_effect=[None]*(n-1)+[error]):
                        teardown = dict(self.teardown, operation=s.fixture.operation)
                        result = e.persist(h, self.snapshots, teardown, lambda phase: PREFERRED)
                    self.assertFalse(result.complete)
                    self.assertFalse(result.durable)
                    self.assertTrue((s.paths["evidence"] / e.SPENT).exists())
                    self.assertIsNotNone(s.reserve().primary)
                    s.lockable()

    def test_later_write_failure(self):
        h = self.s.reserve()
        write = os.write
        def fail(fd, data):
            if (self.directory / e.WRITERS[1]).exists():
                raise OSError("write failed")
            return write(fd, data)
        with patch.object(os, "write", side_effect=fail):
            result = e.persist(h, self.snapshots, self.teardown, lambda phase: PREFERRED)
        self.assertFalse(result.complete)
        self.assertEqual(set(result.durable), {e.SPENT, e.WRITERS[0]})
        for name, digest in result.durable.items():
            self.assertEqual(e.sha(self.files()[name]), digest)
        self.assertEqual(self.files()[e.WRITERS[1]], b"")
        self.assertNotIn(e.FINAL, self.files())
        self.s.lockable()

    def test_corruption(self):
        result = self.persist()
        original = self.files()
        for key in original:
            for bad in (original[key][:-1], b"{}", original[key] + b"\n"):
                with self.subTest(key=key), self.assertRaises((ValueError, KeyError)):
                    e.verify(dict(original, **{key: bad}), self.s.marker.read_bytes(), result.digest)
        with self.assertRaises(ValueError):
            e.verify(original, self.s.marker.read_bytes(), "0"*64)
        with self.assertRaises(ValueError):
            e.verify(original, self.s.marker.read_bytes().replace(b"consumed", b"conflict"),
                     result.digest)

    def test_resealed_parent_mismatch(self):
        self.persist()
        files = self.files()
        projection = e.decode(files[e.PROCESSES])
        projection["processes"][-1]["ppid"] = 42
        files[e.PROCESSES] = e.canonical(projection)
        final = e.decode(files[e.FINAL])
        final["data"]["members"][e.PROCESSES] = e.sha(files[e.PROCESSES])
        files[e.FINAL] = e.canonical(final)
        with self.assertRaisesRegex(ValueError, "translation"):
            e.verify(files, self.s.marker.read_bytes(), e.sha(files[e.FINAL]))

    def test_incomplete_identification(self):
        self.snapshots = observations(self, "identify")
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertEqual(self.verify(result)["state"], "incomplete")
        self.assertIn("W1 receiver partial", result.issues)
        self.assertNotIn(w1.POSE, self.snapshots[0]["roles"])

    def test_partial_discovery(self):
        self.snapshots = observations(self, "discovery")
        self.teardown["native"] = {}
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertEqual(self.verify(result)["state"], "incomplete")
        processes = e.decode(self.files()[e.PROCESSES])
        self.assertEqual([r["pid"] for r in processes["processes"]], [w1.LEADER])
        self.assertIn(13, processes["roles"][w1.CLOCK])

    def test_no_observation(self):
        self.snapshots = ()
        self.teardown.update(native={}, leader_exit={}, acquisition_error="early failure")
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertEqual(self.verify(result)["state"], "incomplete")
        self.assertNotIn(e.PROCESSES, self.files())
        self.assertNotIn(e.WRITERS[0], self.files())

    def test_continuity_failure(self):
        self.snapshots = observations(self, "continuity")
        self.teardown.update(teardown_errors=["stop failed", "missing flush"])
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertEqual(self.verify(result)["issues"], ["W1 writer identity", "stop failed",
                                                        "missing flush"])

    def test_native_unknown(self):
        self.teardown["native"][w1.SIM]["returncode"] = None
        del self.teardown["native"][w1.POSE]
        self.teardown["native"][w1.CLOCK]["returncode"] = -15
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertEqual(len(self.verify(result)["issues"]), 3)
        self.assertEqual(e.decode(self.files()[e.TEARDOWN])["data"], self.teardown)

    def test_wait_mismatch(self):
        self.teardown["native"][w1.SIM]["started_ticks"] += 1
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertIn("unbound native wait", result.persistence[0])

    def test_multiple_failures(self):
        self.snapshots = observations(self, "continuity")
        self.teardown.update(teardown_errors=["secondary teardown"])
        h = self.s.reserve()
        original, flock = os.write, fcntl.flock
        def fail(fd, data):
            if (self.directory / e.TEARDOWN).exists():
                raise OSError("secondary persistence")
            return original(fd, data)
        def unlock(fd, flags):
            if flags == fcntl.LOCK_UN:
                raise OSError("secondary release")
            return flock(fd, flags)
        with patch.object(os, "write", side_effect=fail), patch.object(fcntl, "flock", side_effect=unlock):
            result = e.persist(h, self.snapshots, self.teardown, lambda phase: PREFERRED)
        self.assertFalse(result.complete)
        self.assertEqual(result.issues, ["W1 writer identity", "secondary teardown"])
        self.assertIn("secondary persistence", result.persistence[0])
        self.assertTrue(any("secondary release" in fault.error for fault in result.reservation.secondary))
        self.s.lockable()

    def test_storage(self):
        for phase, values in (("prelaunch", [storage.LAUNCH-1, storage.LAUNCH, PREFERRED-1, PREFERRED]),
                              ("active", [storage.STOP, storage.STOP+1]),
                              ("teardown", [storage.FLOOR-1, storage.FLOOR])):
            for value in values:
                with self.subTest(phase=phase, value=value):
                    s = Scenario(self)
                    teardown = dict(self.teardown, operation=s.fixture.operation)
                    result = e.persist(s.reserve(), self.snapshots, teardown,
                                       lambda p: value if p == phase else PREFERRED)
                    refused = storage.decision(value, phase) in ("breach", "refuse", "stop")
                    self.assertEqual(result.complete, not refused)
                    self.assertIn((phase, value, storage.decision(value, phase)), result.readings)
                    s.lockable()

    def test_unauthorized(self):
        for source in ("linux", "historical"):
            s = Scenario(self)
            bad = dict(self.snapshots[0], source=source)
            result = e.persist(s.reserve(), (bad,), self.teardown, lambda phase: PREFERRED)
            self.assertFalse(result.complete)
            self.assertFalse(result.durable)
            self.assertIn("W1 source/run", result.persistence[0])
        self.s.modify = lambda phase, f: replace(f, grant=None)
        with self.assertRaises(ValueError):
            e.persist(self.s.reserve(), (), {}, lambda phase: PREFERRED)

    def test_early_persistence_fault(self):
        self.snapshots = observations(self, "identify")
        self.teardown.update(acquisition_error="record gate", teardown_errors=["secondary"])
        h = self.s.reserve()
        with patch.object(os, "write", side_effect=OSError("full")):
            result = e.persist(h, self.snapshots, self.teardown, lambda phase: PREFERRED)
        self.assertFalse(result.complete)
        self.assertEqual(result.issues, ["W1 receiver partial", "record gate", "secondary"])
        self.assertEqual(result.persistence[0], (e.SPENT, "OSError", "full"))
        self.s.lockable()

    def test_final_sync_failure(self):
        h = self.s.reserve()
        sync = os.fsync

        def fail(fd):
            if (self.directory / e.FINAL).exists():
                raise OSError("no final sync")
            sync(fd)

        with patch.object(os, "fsync", side_effect=fail):
            result = e.persist(h, self.snapshots, self.teardown, lambda phase: PREFERRED)
        self.assertFalse(result.complete)
        self.assertIsNone(result.digest)
        self.assertNotIn(e.FINAL, result.durable)
        self.assertIn(e.TEARDOWN, result.durable)
        self.s.lockable()

    def test_lost_release_authority(self):
        h = self.s.reserve()
        authority = h._lease._owners[LOCKS[1]]
        stat = os.fstat

        def interrupt(fd):
            if fd == authority and (e.SPENT, "close", True) in h.record.release:
                raise InterruptedError()
            return stat(fd)

        with patch.object(os, "fstat", side_effect=interrupt):
            result = e.persist(h, self.snapshots, self.teardown, lambda phase: PREFERRED)
        self.assertFalse(result.complete)
        self.assertIn(LOCKS[1], result.reservation.pending_release)
        self.assertIs(h.release(), result.reservation)
        self.assertFalse(result.reservation.pending_release)
        self.assertFalse(result.complete)
        self.s.lockable()

    def test_out_of_interval(self):
        self.snapshots[-1]["samples"][-1]["end_ns"] = self.s.binding.end_ns + 1
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertIn("W1 sample order", result.persistence[0])

    def test_oversized_update(self):
        self.teardown["teardown_errors"] = ["x" * e.MAX_BYTES]
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertIn(e.WRITERS[1], result.durable)
        self.assertNotIn(e.TEARDOWN, self.files())

    def test_no_continuity(self):
        self.snapshots = self.snapshots[:1]
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertEqual(self.verify(result)["issues"], ["no W1 continuity"])

    def test_incomplete_role(self):
        changed = deepcopy(self.snapshots[-1])
        del changed["roles"][w1.SIM]["pipes"]
        self.snapshots = (changed,)
        result = self.persist()
        self.assertFalse(result.complete)
        self.assertIn("incomplete W1 role", result.persistence[0])

    def test_snapshot_bound_and_history(self):
        for rows in ((self.snapshots[0],)*9, self.snapshots[::-1]):
            s = Scenario(self)
            result = e.persist(s.reserve(), rows, self.teardown, lambda phase: PREFERRED)
            self.assertFalse(result.complete)
            self.assertTrue(result.persistence)


if __name__ == "__main__":
    unittest.main()
