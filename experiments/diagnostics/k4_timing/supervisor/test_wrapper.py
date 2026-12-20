"""Serialized W4b integrations. All role handles and directories are disposable."""
from dataclasses import replace
import fcntl
import os
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

# The frozen supervisor imports siblings by their standalone module names.
sys.path.insert(0, str(Path(__file__).parent))
from experiments.diagnostics.k4_timing.supervisor import (
    admission, evidence as e, reservation_fs as fs, storage,
    wrapper as w, wrapper_files as wf, wrapper_runtime as runtime)
from experiments.diagnostics.k4_timing.supervisor.static_inputs import decode, sha


class Integration(unittest.TestCase):
    def setUp(self):
        self.s = w.Fixture(self)
        self.folder = self.s.paths["evidence"]

    def failed(self, *faults):
        r = self.s.rehearse(*faults)
        self.assertFalse(r.complete)
        self.assertIsNotNone(r.primary)
        self.assertEqual((r.authorization, r.launch_eligible, r.execution),
                         ("BLOCK", False, "NOT_STARTED"))
        self.s.lockable()
        return r

    def prefix(self, r):
        members = {k: (self.folder/k).read_bytes() for k in r.durable}
        return w.recover(self.s.marker.read_bytes(), r.durable, members)[0]

    def test_complete(self):
        r = self.s.rehearse()
        self.assertTrue(r.complete, r.failures)
        self.assertEqual(r.execution, "NOT_STARTED")
        self.assertFalse(r.launch_eligible)
        self.assertEqual(r.authorization, "BLOCK")
        self.assertEqual(r.reservation.marker, "durable")
        self.assertEqual(r.reservation.continuity, "verified")
        self.assertEqual([x["phase"] for x in r.reservation.assessments],
                         ["initial", "locked", "consumed", "prepared", "continuity"])
        for entry in r.reservation.assessments:
            result = entry["result"]
            self.assertEqual(result["policy"], "nsk.k4.admission.offline.v1a")
            self.assertFalse(result["launch_eligible"])
            self.assertEqual(result["authorization"], "BLOCK")
        launch = decode((self.folder/e.SPENT).read_bytes())
        self.assertEqual(launch["consumption"], decode(self.s.marker.read_bytes()))
        self.assertEqual(launch["marker_sha256"], sha(self.s.marker.read_bytes()))
        record = r.record
        self.assertEqual(record["subscriptions_before_explore"], 26)
        self.assertEqual(record["publisher_polls"][0]["counts"],
                         dict.fromkeys(runtime.publishers.REQUIRED, 1))
        self.assertEqual(record["stop_epoch"], record["goal1_epoch"] + 1230/.90)
        self.assertEqual(record["stages"]["stop"]["wall_s"], round(1230/.90, 3))
        self.assertEqual(r.stops, list(runtime.ORDER))
        self.assertEqual(len(r.shutdown["files"]), 6)
        self.assertEqual(r.shutdown["issues"], [])
        self.assertTrue(r.teardown["recorder"]["consistent"])
        self.assertIs(r.teardown["recorder"]["flush"], True)
        self.assertEqual(r.teardown["native"]["sim"], dict(pid=11, started_ticks=100, returncode=0))
        self.assertEqual(r.shutdown["children"]["pose_bridge"]["ppid"], record["leaders"]["sim"])
        self.assertGreater(len(r.writer["samples"]), 9)
        self.assertEqual(self.prefix(r), r.writer)
        self.assertEqual([x["sample"] for x in r.writer["binding_history"]], [0, 3])
        self.assertEqual(r.digest, sha((self.folder/e.FINAL).read_bytes()))
        self.assertEqual(r.space[-1]["phase"], "teardown")
        base = r.space[0]
        for row in r.space:
            self.assertEqual(row["unattributed"], base["free"] - row["free"]
                             + sum(base["allocated"].values()) - sum(row["allocated"].values()))
        self.assertTrue(all(ok for _, _, ok in r.reservation.release))
        self.s.lockable()

    def test_retained_through_release_and_no_helper_inheritance(self):
        seen = set()
        original = w.Result.enter
        dispatch = runtime.Runtime.dispatch
        probe = """
import fcntl, os, sys
for number in sys.argv[1:]:
    try:
        os.fstat(int(number))
    except OSError:
        continue
    raise AssertionError("inherited fixture descriptor")
for name in (".batch.lock", ".runner.lock"):
    with open("locks/" + name, "r+") as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            continue
        raise AssertionError("lock available")
"""
        def enter(result, phase):
            if phase != "released":
                handle = self.s.fixture._active
                self.assertEqual(handle._lease.held, list(fs.LOCKS))
                for path, number in zip((self.s.runner, self.s.batch), handle.handoff):
                    self.assertTrue(os.path.samefile(number, path))
                    with path.open("r+") as fd, self.assertRaises(BlockingIOError):
                        fcntl.flock(fd, fs.EXCLUSIVE)
                seen.add(phase)
            original(result, phase)

        def checked(rt, *args):
            leader = dispatch(rt, *args)
            if args[0] == "sim":
                handle = rt.files.handle
                numbers = (*handle.handoff, *handle._lease._owners.values())
                self.assertFalse(any(map(os.get_inheritable, numbers)))
                subprocess.run([sys.executable, "-I", "-S", "-B", "-c", probe, *map(str, numbers)],
                               check=True, timeout=5, close_fds=True, start_new_session=True,
                               stdin=subprocess.DEVNULL, env={})
            return leader

        with patch.object(w.Result, "enter", enter), patch.object(runtime.Runtime, "dispatch", checked):
            r = self.s.rehearse()
        self.assertTrue(r.complete, r.failures)
        self.assertEqual(seen, {"reference", "prepare", "before_dispatch", "activity", "teardown",
                                "finalize", "verification", "ownership", "release"})
        self.assertEqual([k for k, op, _ in r.reservation.release if op == "unlock"],
                         list(reversed(fs.LOCKS)))
        self.s.lockable()

    def test_same_inode_foreign_handoff_during_activity(self):
        original = runtime.Runtime.dispatch
        replaced = []

        def swap(rt, *args):
            leader = original(rt, *args)
            fd = rt.files.handle.handoff[0]
            with self.s.runner.open("r+") as other:
                os.dup2(other.fileno(), fd, inheritable=False)
            replaced.append(fd)
            return leader

        with patch.object(runtime.Runtime, "dispatch", swap):
            r = self.failed()
        try:
            self.assertEqual(r.reservation.continuity, "lost")
            self.assertIn((".runner.lock", "foreign", False), r.reservation.release)
            self.assertTrue(os.path.samefile(replaced[0], self.s.runner))
            self.assertEqual(r.stops, ["sim"])
        finally:
            os.close(replaced[0])

    def test_duplicate_and_spent(self):
        original = wf.Custody.prepare

        def attempt(files):
            self.assertEqual(self.s.rehearse().reservation.primary.check, "fixture")
            original(files)

        with patch.object(wf.Custody, "prepare", attempt):
            r = self.failed("interrupt_prepare")
        self.assertEqual(r.primary.phase, "prepare")
        marker = self.s.marker.read_bytes()
        self.assertEqual(self.failed().reservation.primary.check, fs.MARKER)
        self.assertEqual(self.s.marker.read_bytes(), marker)

    def test_untrusted_inputs(self):
        for fault in ("live", Path("."), {"technical": "PASS"}, self.s.review):
            with self.subTest(fault=type(fault)), self.assertRaises(ValueError):
                self.s.rehearse(fault)
        for edit in (
            lambda f: replace(f, grant={"technical": "PASS"}),
            lambda f: replace(f, grant=replace(f.grant, operation="another")),
            lambda f: replace(f, grant=replace(f.grant, binding=replace(self.s.binding,
                                                                        provenance="historical"))),
            lambda f: replace(f, review=admission.Review(b"{}", b"{}")),
            lambda f: replace(f, snapshot=replace(f.snapshot, writers=None)),
        ):
            self.s.modify = lambda phase, finding: edit(finding)
            self.assertEqual(self.failed().primary.phase, "reservation")
            self.assertFalse(self.s.marker.exists())

    def test_locked_refresh_rejects_without_early_release(self):
        self.s.modify = lambda phase, f: replace(f, single_mount=False) if phase == "continuity" else f
        r = self.failed()
        self.assertEqual(r.reservation.primary.check, "mount")
        self.assertEqual(r.reservation.phases.count("release"), 1)
        self.assertFalse(r.durable)

    def test_premature_producers(self):
        for name in (wf.ACQ, wf.TEMP, wf.SPACE, "native/launch.log", "foreign"):
            with self.subTest(name=name):
                scenario = w.Fixture(self)
                target = scenario.paths["evidence"]/name
                original = wf.Custody.prepare

                def collide(files):
                    original(files)
                    target.write_bytes(b"untouched")

                with patch.object(wf.Custody, "prepare", collide):
                    r = scenario.rehearse()
                self.assertFalse(r.complete)
                self.assertEqual(r.reservation.continuity, "lost")
                self.assertEqual(target.read_bytes(), b"untouched")
                self.assertFalse(r.record)

    def test_acquisition_substitution(self):
        original = runtime.Runtime.dispatch

        def tamper(rt, *args):
            leader = original(rt, *args)
            path = self.folder/wf.ACQ
            raw = path.read_bytes()
            path.unlink()
            path.write_bytes(raw)
            return leader

        with patch.object(runtime.Runtime, "dispatch", tamper):
            r = self.failed()
        self.assertEqual(r.reservation.continuity, "lost")
        self.assertEqual(r.stops, ["sim"])

    def test_alias_and_unexpected_bag_member(self):
        original = runtime.Runtime._record

        def tamper(rt, child):
            original(rt, child)
            os.link(self.folder/"record.log", self.s.paths["bag"]/"other")

        with patch.object(runtime.Runtime, "_record", tamper):
            r = self.failed()
        self.assertEqual(r.reservation.continuity, "lost")
        self.assertEqual(r.stops, ["record", "sim"])

    def test_validation(self):
        r = self.failed("validation")
        self.assertEqual(r.primary.phase, "before_dispatch")
        self.assertIn("fixture contract", r.primary.error)
        self.assertEqual(set(r.durable), {e.SPENT})

    def test_publisher_gid_timeout(self):
        r = self.failed("publishers")
        self.assertEqual(r.record["acquisition_error"], "publisher timeout")
        self.assertEqual(len(r.record["publisher_polls"]), 60)
        self.assertTrue(all(p["counts"]["/tf"] == 0 for p in r.record["publisher_polls"]))
        self.assertEqual(r.stops, ["sim"])
        self.assertEqual(self.prefix(r), r.writer)

    def test_26_wrong_topics(self):
        r = self.failed("topics")
        self.assertEqual(r.record["subscriptions_before_explore"], 26)
        self.assertEqual(r.record["acquisition_error"], "recorder subscriptions or start evidence")
        self.assertNotIn("explore", r.record["leaders"])

    def test_closed_mcap(self):
        r = self.failed("closed")
        self.assertEqual(r.record["acquisition_error"], "expected live MCAP writer")
        self.assertNotIn("explore", r.record["leaders"])

    def test_exact_prebag_exception(self):
        r = self.failed("abort")
        self.assertEqual(r.record["leader_exit"]["record"], 1)
        self.assertTrue(r.teardown["recorder"]["prebag"])
        self.assertEqual(r.record["recorder_flush"], "not applicable")
        self.assertFalse(r.record["teardown_errors"])
        self.assertFalse(self.s.paths["bag"].exists())

    def test_wrong_abort_digest(self):
        r = self.failed("bad_abort")
        self.assertFalse(r.teardown["recorder"]["prebag"])
        self.assertIn("missing flush", r.record["teardown_errors"])

    def test_abort_with_directory(self):
        r = self.failed("abort_bag")
        self.assertFalse(r.teardown["recorder"]["prebag"])
        self.assertIs(r.record["recorder_flush"], False)

    def test_identification_failure(self):
        r = self.failed("identify")
        self.assertEqual(r.primary.check, "W1")
        self.assertEqual(self.prefix(r)["failure"]["phase"], "identify")
        self.assertEqual(r.stops, ["sim"])

    def test_continuity_failure(self):
        r = self.failed("continuity")
        self.assertEqual(r.primary.check, "W1")
        self.assertEqual(self.prefix(r)["failure"]["field"], "writer identity")
        self.assertIn("writer identity", r.record["acquisition_error"])
        self.assertIsNotNone(r.digest)

    def test_prelaunch_refusal(self):
        r = self.failed("refuse")
        self.assertFalse(r.stops)
        self.assertEqual(r.space[-1]["free"], 13_683_266_303)
        self.assertEqual(r.primary.phase, "before_dispatch")

    def test_inclusive_active_stop(self):
        r = self.failed("stop")
        stop = next(i for i, row in enumerate(r.space) if row["action"] == "stop")
        self.assertEqual(r.space[stop]["free"], 11_931_423_488)
        self.assertTrue(all(row["phase"] == "teardown" for row in r.space[stop+1:]))
        self.assertEqual(r.stops, list(runtime.ORDER))

    def test_teardown_decline(self):
        r = self.failed("decline")
        self.assertEqual(r.record["minimum_free"], storage.FLOOR - 1)
        self.assertEqual(r.primary.phase, "teardown")
        self.assertIn("SSD floor breached", r.record["teardown_errors"])
        self.assertEqual(r.space[-1]["action"], "monitor")

    def test_monitor_fault(self):
        r = self.failed("monitor_error")
        self.assertIn("synthetic measurement unavailable", r.record["teardown_errors"])
        self.assertEqual(r.stops, list(runtime.ORDER))

    def test_writer_checkpoint_failure(self):
        original = wf.Custody.create

        def fail(files, producer, name, raw=None):
            if name == wf.JOURNAL[8]:
                raise OSError("checkpoint")
            original(files, producer, name, raw)

        with patch.object(wf.Custody, "create", fail):
            r = self.failed()
        self.assertEqual(r.primary.check, "writer persistence")
        self.assertEqual(len(self.prefix(r)["samples"]), 8)
        self.assertEqual(len(r.writer["samples"]), 9)
        self.assertEqual(r.stops, list(runtime.ORDER))
        self.assertFalse(r.teardown["writer_complete"])
        self.assertTrue(r.teardown["native"])
        self.assertNotIn(e.FINAL, r.durable)

    def test_short_write_does_not_veto_stop(self):
        write = os.write

        def short(fd, raw):
            if b'"name":"observation-009.json"' in raw:
                return write(fd, raw[:32])
            return write(fd, raw)

        with patch.object(os, "write", short):
            r = self.failed()
        self.assertEqual(r.primary.check, "writer persistence")
        self.assertIn("short producer write", r.primary.error)
        self.assertEqual(r.stops, list(runtime.ORDER))
        self.assertEqual(len(self.prefix(r)["samples"]), 8)
        self.assertNotIn(wf.JOURNAL[8], r.durable)
        self.assertEqual((self.folder/wf.JOURNAL[8]).stat().st_size, 32)
        self.assertFalse(r.digest)

    def test_w1_failure_survives_checkpoint_failure(self):
        original = w.Journal.save

        def fail(journal, name, *args):
            if name == wf.JOURNAL[3]:
                raise OSError("writer sync")
            original(journal, name, *args)

        with patch.object(w.Journal, "save", fail):
            r = self.failed("continuity", "stop_error")
        self.assertEqual(r.primary.check, "W1")
        self.assertIn("writer persistence", [item.check for item in r.secondary])
        self.assertIn("writer identity", r.record["acquisition_error"])
        self.assertIn("sim: synthetic stop failure", r.record["teardown_errors"])
        self.assertEqual(r.writer["failure"]["field"], "writer identity")
        self.assertEqual(len(self.prefix(r)["samples"]), 3)
        self.assertFalse(r.digest)

    def test_final_floor(self):
        r = self.failed("final_floor")
        self.assertEqual(r.primary.phase, "finalize")
        self.assertEqual(r.guards[-1], ("teardown", storage.FLOOR - 1, "breach"))
        self.assertEqual(self.prefix(r), r.writer)
        self.assertFalse(r.digest)

    def test_capacity(self):
        r = self.failed("capacity")
        self.assertIn("capacity exhausted", r.primary.error)
        self.assertEqual(len(self.prefix(r)["samples"]), wf.CAPACITY)
        self.assertEqual(len(r.writer["samples"]), wf.CAPACITY + 1)
        self.assertFalse(r.digest)
        self.assertEqual(r.stops, list(runtime.ORDER))
        self.assertEqual(r.teardown["persisted_samples"], wf.CAPACITY)

    def test_recovery_rejects_rewritten_history_and_gap(self):
        r = self.failed("continuity")
        files = {k: (self.folder/k).read_bytes() for k in r.durable}
        marker = self.s.marker.read_bytes()
        name = wf.JOURNAL[1]
        hashes = dict(r.durable)
        del hashes[name]
        with self.assertRaisesRegex(ValueError, "gap"):
            w.recover(marker, hashes, files)
        data = decode(files[name])
        data["data"]["samples"][0]["start_ns"] -= 1
        files[name] = w.canonical(data)
        hashes[name] = sha(files[name])
        with self.assertRaisesRegex(ValueError, "rewritten"):
            w.recover(marker, hashes, files)

    def test_interrupted_preparation(self):
        r = self.failed("interrupt_prepare")
        self.assertEqual(r.primary.phase, "prepare")
        self.assertEqual(set(r.durable), {e.SPENT})
        self.assertFalse((self.folder/wf.ACQ).exists())
        self.assertFalse(self.s.paths["bag"].exists())

    def test_interrupted_activity(self):
        r = self.failed("interrupt_activity")
        self.assertEqual(r.record["stages"]["stop"]["status"], "interrupted")
        self.assertEqual(r.stops, list(runtime.ORDER))
        self.assertEqual(self.prefix(r), r.writer)

    def test_interrupted_teardown(self):
        r = self.failed("interrupt_teardown")
        self.assertIn("synthetic teardown interruption", r.record["teardown_errors"])
        self.assertEqual(r.stops, list(runtime.ORDER))
        self.assertIsNone(r.record["leader_exit"]["sim"])
        self.assertEqual(r.after_stop["leader_exit"]["sim"], 0)
        self.assertEqual(len(r.record["signals"]), 1)
        self.assertEqual(len(r.after_stop["signals"]), 3)
        self.assertIsNone(r.teardown["recorder"]["flush"])
        self.assertFalse(r.teardown["recorder"]["consistent"])

    def test_interrupted_final(self):
        r = self.failed("interrupt_final")
        self.assertEqual(r.primary.phase, "finalize")
        self.assertIn(e.TEARDOWN, r.durable)
        self.assertNotIn(e.FINAL, r.durable)
        self.assertEqual(self.prefix(r), r.writer)

    def test_unknown_and_conflicting_waits(self):
        for fault in ("missing", "ambiguous", "conflicting", "unknown", "child_error"):
            with self.subTest(fault=fault):
                r = w.Fixture(self).rehearse(fault)
                self.assertFalse(r.complete)
                self.assertEqual(r.record["leader_exit"]["sim"], 0)
                self.assertEqual(r.teardown["native"]["pose_bridge"]["returncode"],
                                 3 if fault == "child_error" else None)
                self.assertTrue(r.shutdown["issues"])

    def test_combined_failures(self):
        r = self.failed("topics", "no_metadata", "stop_error", "leader_error", "conflict",
                        "remaining", "missing", "decline")
        self.assertEqual(r.primary.check, "acquisition")
        self.assertEqual(r.record["leader_exit"]["sim"], 2)
        self.assertTrue(r.record["conflicts"])
        self.assertTrue(r.record["remaining"]["sim"])
        self.assertIn("missing flush", r.record["teardown_errors"])
        self.assertIn("sim: synthetic stop failure", r.record["teardown_errors"])
        self.assertIn("SSD floor breached", r.record["teardown_errors"])
        self.assertIsNone(r.teardown["native"]["pose_bridge"]["returncode"])
        self.assertTrue(r.secondary)

    def test_supervisor_save_error(self):
        r = self.failed("save_error")
        self.assertIn("terminal save", r.primary.error)
        self.assertEqual(r.stops, list(runtime.ORDER))
        self.assertFalse(r.digest)

    def test_final_verification_failure(self):
        verify = w.verify

        def corrupt(rt, journal):
            (self.folder/e.FINAL).write_bytes(b"{}")
            verify(rt, journal)

        with patch.object(w, "verify", corrupt):
            r = self.failed()
        self.assertEqual(r.primary.phase, "verification")
        self.assertEqual(r.reservation.continuity, "lost")
        self.assertIsNone(r.digest)

    def test_release_failure(self):
        flock = fcntl.flock
        def fail(fd, flags):
            if flags == fcntl.LOCK_UN and os.path.samefile(fd, self.s.runner):
                raise OSError("unlock runner")
            flock(fd, flags)

        with patch.object(fcntl, "flock", fail):
            r = self.failed()
        self.assertEqual(r.primary.phase, "release")
        self.assertIn((".runner.lock", "unlock", False), r.reservation.release)
        self.assertIn((".batch.lock", "unlock", True), r.reservation.release)
        self.assertIsNotNone(r.digest)

    def test_pending_release_recovery(self):
        identity = fs._Lease.identity
        def fail(lease, key, fd):
            if lease.record.phases[-1] == "release" and key == fs.LOCKS[1]:
                raise OSError("unknown identity")
            identity(lease, key, fd)

        with patch.object(fs._Lease, "identity", fail):
            r = self.s.rehearse("identify")
        self.assertFalse(r.complete)
        self.assertEqual(r.primary.check, "W1")
        self.assertIn(".runner.lock", r.reservation.pending_release)
        self.assertEqual(r.phases[-1], "pending_release")
        self.assertIs(self.s.fixture.release(), r.reservation)
        self.assertFalse(r.reservation.pending_release)
        self.s.lockable()


if __name__ == "__main__":
    unittest.main()
