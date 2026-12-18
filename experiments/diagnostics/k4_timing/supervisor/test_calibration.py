"""W3b.1 only. No live readers, subprocesses, host timing or long waits."""
import hashlib
import json
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments.diagnostics.k4_timing.supervisor import (
    calibration as cal, calibration_host, calibration_output as output, host_sources, storage)
from experiments.diagnostics.k4_timing.supervisor.calibration_stats import SECOND, distribution

BOOT = "01234567-abcd-efab-cdef-0123456789ab"


class Runtime:
    interrupt = None
    t = 0
    space = 16 << 30
    calls = 0
    ns = 42
    init = 42
    depth = [9]
    sectors = 5
    io = 0
    status = 0
    timeout = False
    boot = staticmethod(lambda: BOOT)
    owned = staticmethod(lambda: ())

    def __init__(self):
        self.counters = [0]*4
        self.walks = []
        self.before = lambda: None

    def mono(self):
        return self.t

    def sleep(self, ns):
        self.t += ns

    def cpu(self):
        return tuple(self.counters)

    def free(self, path):
        return self.space

    def factory(self, directory, outputs):
        return Source(self, directory, outputs)


class Source:
    def __init__(self, rt, directory, outputs):
        self.rt, self.directory, self.outputs = rt, directory, outputs
        self.mono = self.wall = rt.mono

    def visibility(self):
        rt = self.rt
        rt.calls += 1
        rt.before()
        return dict(observer_ns=rt.ns, init_ns=rt.init, nspid=rt.depth,
                    mount=dict(root=True, procfs=True, limits=[]))

    def inventory(self):
        start = self.mono()
        self.rt.t += 10
        self.rt.counters = [n+i for i, n in enumerate(self.rt.counters, 1)]
        return {pid: dict(started_ticks=pid, marker=name, write_bytes=self.rt.io,
                          start_ns=start, end_ns=self.mono())
                for pid, name in enumerate(("systemd", "systemd-journal"), 1)}

    def locks(self):
        return {name: dict(holders=[]) for name in host_sources.LOCKS}

    def database(self):
        return {name: dict(size=self.rt.status) for name in host_sources.DATABASE}

    def units(self):
        if self.rt.timeout:
            self.rt.t += 3*SECOND
            raise subprocess.TimeoutExpired("private", 3)
        return {name: dict(LoadState="loaded", ActiveState="inactive", SubState="dead")
                for name in host_sources.SERVICES + host_sources.TIMERS}

    def filesystem(self, walk):
        allocation = dict(error="not_sampled")
        if walk:
            self.rt.walks.append(self.outputs["fixture"].path)
            allocation = storage.allocations(self.outputs, self.directory.stat().st_dev)
        return dict(identity=1, allocated=allocation, available=self.rt.space)

    def devices(self, fs):
        return {name: dict(identity=name, sectors_written=self.rt.sectors)
                for name in ("disk", "partition")}


def check_manifest(test, directory):
    paths = {str(p.relative_to(directory)) for p in directory.rglob("*") if p.is_file()}
    paths.remove("SHA256SUMS")
    for line in (directory / "SHA256SUMS").read_text().splitlines():
        digest, name = line.split("  ")
        paths.remove(name)
        test.assertEqual(hashlib.sha256((directory / name).read_bytes()).hexdigest(), digest)
    test.assertFalse(paths)


class Case(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.parent = Path(tmp.name)
        self.directory = self.parent / "w3b-calibration-test"
        self.rt = Runtime()
        guard = patch.object(host_sources.LinuxSources, "__init__", side_effect=AssertionError)
        self.addCleanup(guard.stop)
        self.live = guard.start()

    def tearDown(self):
        self.live.assert_not_called()

    def run_job(self, name="test"):
        return cal.synthetic(self.parent, name, BOOT, 42, self.rt, self.rt.factory)

    def until(self, count, action=None):
        def event():
            if action:
                action()
            if self.rt.calls == count:
                self.rt.interrupt = "SIGINT"
        self.rt.before = event
        return self.run_job()


class Schedule(Case):
    def test_balanced_design(self):
        result = self.run_job()
        self.assertEqual(result["termination"], "complete")
        windows = result["windows"]
        self.assertEqual("".join(w["condition"] for w in windows), "ABDCBCADCDBADACB")
        self.assertEqual(sum(w["usage"]["elapsed_ns"] for w in windows), 480*SECOND)
        self.assertEqual(self.rt.calls, 361)  # includes the separate warmup
        self.assertEqual(self.rt.t, 480*SECOND+10)
        self.assertEqual(len(self.rt.walks), 120)
        self.assertEqual(set(self.rt.walks), {self.directory / "fixture"})
        self.assertEqual(len(list((self.directory/"fixture").rglob("*.bin"))), 64)
        self.assertEqual(len(list(self.directory.glob("?-?-??.json"))), 240)
        for w in windows:
            c = w["condition"]
            self.assertEqual(len(w["slots"]), 0 if c == "A" else 30)
            for i, slot in enumerate(w["slots"]):
                self.assertEqual(slot["scheduled_ns"], w["start_ns"] + i*SECOND)
                self.assertEqual(slot["status"], "completed")
                self.assertEqual(slot["walk_ns"], 0 if c == "D" else None)
                self.assertEqual("file" in slot, c in "CD")
                self.assertFalse(slot["incomplete"])
                if c in "CD":
                    raw = json.loads((self.directory/slot["file"]).read_text())["observation"]
                    self.assertEqual(raw["source"], "synthetic")
                    if c == "D":
                        self.assertGreater(raw["raw"]["filesystem"]["allocated"]["fixture"], 0)
        self.assertEqual(result["pooled"]["B"]["bytes"], 0)
        self.assertEqual(result["pooled"]["D"]["completed"], 120)
        self.assertEqual(result["pooled"]["A"]["usage"]["total_cpu_ns"], 0)
        self.assertEqual(result["pooled"]["C"]["usage"]["child_system_ns"], 480)
        self.assertEqual(result["pooled"]["C"]["usage"]["one_core_pct"], 1000/SECOND)
        for rep in result["repetitions"]:
            pairs = rep["paired"]
            self.assertEqual(pairs["B-A"]["cpu_ns"], 300)
            self.assertIsNone(pairs["B-A"]["mean_latency_ns"])
            self.assertGreater(pairs["C-B"]["bytes"], 0)
            self.assertEqual(pairs["D-C"]["mean_latency_ns"], 0)
        self.assertEqual(json.loads((self.directory/"summary.json").read_text()), result)
        check_manifest(self, self.directory)

    def test_no_sample_writes_in_b(self):
        result = self.until(20)
        self.assertEqual(result["termination"], "SIGINT")
        self.assertEqual(result["pooled"]["B"]["cancelled"], 11)
        self.assertFalse(list(self.directory.glob("?-?-??.json")))
        self.assertIn("incomplete_pair", str(result["repetitions"][0]["paired"]))

    def test_slow_skip_and_overrun(self):
        def slow():
            if self.rt.calls == 2:
                self.rt.t += 2*SECOND
            if self.rt.calls == 29:
                self.rt.t += 3*SECOND
        result = self.until(30, slow)
        w = result["windows"][1]
        self.assertEqual(result["pooled"]["B"]["missed"], 2)
        self.assertEqual(w["slots"][3]["interval_ns"], 3*SECOND)
        self.assertEqual(w["slots"][3]["gap_ns"], SECOND-10)
        self.assertEqual(w["overrun_ns"], 2*SECOND+10)
        self.assertEqual(w["slots"][-1]["index"], 29)

    def test_oversleep(self):
        def sleep(ns):
            self.rt.t += ns + (2*SECOND if self.rt.calls == 2 else 0)
        self.rt.sleep = sleep
        result = self.until(3)
        slots = result["windows"][1]["slots"]
        self.assertEqual([s["status"] for s in slots[:4]],
                         ["completed", "missed", "missed", "completed"])

    def test_timeout(self):
        self.rt.timeout = True
        result = self.until(3)
        row = result["pooled"]["B"]
        self.assertEqual(row["errors"]["units.timeout"], 2)
        self.assertEqual(row["missed"], 3)
        self.assertEqual(row["incomplete_sources"], 2)

    def test_clock_regression(self):
        result = self.until(10, lambda: setattr(self.rt, "t", self.rt.t-100)
                            if self.rt.calls == 3 else None)
        self.assertEqual(result["termination"], "clock_regression")
        self.assertFalse(result["clock_consistent"])
        self.assertEqual(result["pooled"]["B"]["dropped"], 1)
        check_manifest(self, self.directory)

    def test_deadline_reserves_finalization(self):
        def stall():
            self.rt.t = 881*SECOND
        result = self.until(10, stall)
        self.assertEqual(result["termination"], "elapsed_budget")
        self.assertEqual(self.rt.calls, 1)
        self.assertLess(self.rt.t, 900*SECOND)
        check_manifest(self, self.directory)

    def test_hard_deadline(self):
        def jump():
            self.rt.t = 900*SECOND
        with self.assertRaisesRegex(cal.Stop, "elapsed_budget"):
            self.until(10, jump)
        self.assertEqual(self.rt.calls, 1)
        self.assertFalse((self.directory/"summary.json").exists())

    def test_cost_brackets(self):
        encode, write = cal.encode, output.Evidence.write

        def serialize(*args):
            self.rt.t += 7
            return encode(*args)

        def persist(out, name, data):
            self.rt.t += 11
            write(out, name, data)

        with patch.object(cal, "encode", serialize), patch.object(output.Evidence, "write", persist):
            result = self.until(34)
        first = result["windows"][2]["slots"][0]
        self.assertEqual(first["serialization_ns"], 7)
        self.assertEqual(first["write_ns"], 11)
        self.assertEqual(first["collection_ns"], 10)
        receipt = json.loads((self.directory/"receipt.json").read_text())
        self.assertEqual(receipt["finalization"]["elapsed_ns"], 29)

    def test_interrupted_persistence(self):
        result = self.until(36)
        self.assertEqual(result["termination"], "SIGINT")
        self.assertEqual(len(list(self.directory.glob("1-D-*.json"))), 4)
        self.assertFalse(result["windows"][-1]["finished"])
        check_manifest(self, self.directory)

    def test_sigterm_during_baseline(self):
        def wake(ns):
            self.rt.t += ns
            calibration_host._Host.stop(self.rt, signal.SIGTERM, None)
        self.rt.sleep = wake
        result = self.run_job()
        self.assertEqual(result["termination"], "SIGTERM")
        self.assertEqual(self.rt.calls, 1)
        self.assertEqual(result["windows"][0]["usage"]["elapsed_ns"], SECOND)

    def test_quantiles(self):
        self.assertEqual(distribution(range(100, 0, -1)),
                         dict(n=100, mean=50.5, median=50.5, p95=95, p99=99, maximum=100))
        self.assertEqual(distribution([4, 1, 3])["p95"], 4)
        self.assertEqual(distribution([None])["reason"], "insufficient_observations")
        self.assertEqual(distribution([7])["median"], 7)


class Visibility(Case):
    def test_namespace_mismatch(self):
        self.rt.init = self.rt.ns = 43
        result = self.run_job()
        self.assertEqual(result["termination"], "isolated_namespace")
        self.assertFalse(result["windows"])
        self.assertEqual(result["warmup"]["visibility"]["observer_ns"], 43)

    def test_nested(self):
        self.rt.depth = [5, 9]
        self.assertEqual(self.run_job()["visibility"], "isolated")

    def test_missing_and_stale_reference(self):
        for boot, ns in ((None, 42), ("", 42), (BOOT[::-1], 42), (BOOT, None), (BOOT, True)):
            with self.assertRaises(ValueError):
                cal.synthetic(self.parent, "test", boot, ns, self.rt, self.rt.factory)
        self.assertFalse(self.directory.exists())
        self.assertEqual(self.rt.calls, 0)

    def test_denied_init(self):
        self.rt.init = dict(error="denied")
        result = self.until(3)
        self.assertEqual(result["visibility"], "partial")
        row = result["pooled"]["B"]
        self.assertEqual(row["coverage"]["visibility.UNKNOWN"], 2)
        self.assertEqual(row["errors"]["visibility.init_ns.denied"], 2)

    def test_missing_counters(self):
        self.rt.io = dict(error="denied")
        result = self.until(3)
        self.assertEqual(result["visibility"], "partial")
        row = result["pooled"]["B"]
        self.assertEqual(row["coverage"]["identities"], 4)
        self.assertEqual(row["coverage"]["counters"], 0)
        self.assertEqual(row["errors"]["process.counter_unavailable"], 2)
        self.assertNotIn("writes_bytes.UNKNOWN", row["coverage"])

    def test_maintenance_and_unknown_activity(self):
        def activity():
            self.rt.status += 1
            self.rt.io += 10
            self.rt.space -= 100
        result = self.until(4, activity)
        row = result["pooled"]["B"]
        self.assertEqual(row["coverage"]["transitions.ACTIVE"], 2)
        self.assertEqual(row["coverage"]["writes_bytes.UNKNOWN"], 40)
        self.assertEqual(row["coverage"]["available_loss_bytes"], 200)
        self.assertIn("maintenance_indicator", row["annotations"])
        self.assertIn("review_UNKNOWN_writes", row["annotations"])
        self.assertEqual(row["completed"], 3)

    def test_reset(self):
        result = self.until(4, lambda: setattr(self.rt, "sectors", self.rt.sectors-1))
        row = result["pooled"]["B"]
        self.assertEqual(row["errors"]["disk.counter_reset"], 2)
        self.assertNotIn("disk_bytes", row["coverage"])

    def test_partition_separate(self):
        result = self.until(4, lambda: setattr(self.rt, "sectors", self.rt.sectors+1))
        counts = result["pooled"]["B"]["coverage"]
        self.assertEqual(counts["disk_bytes"], 1024)
        self.assertEqual(counts["partition_bytes"], 1024)

    def test_self_and_unverified(self):
        self.rt.owned = lambda: ((1, 1),)
        result = self.until(4, lambda: setattr(self.rt, "io", self.rt.io+3))
        counts = result["pooled"]["B"]["coverage"]
        self.assertEqual(counts["writes_bytes.diagnostic"], 6)
        self.assertEqual(counts["writes_bytes.UNKNOWN"], 6)
        self.assertNotIn("writes_bytes.external", counts)

    def test_synthetic_rejected(self):
        record = dict(source="synthetic", observation_only=True, host_pid_ns=42)
        with self.assertRaisesRegex(cal.Stop, "invalid_provenance"):
            cal.validate_record(record, "linux", 42)
        with self.assertRaises(ValueError):
            cal.synthetic(self.parent, "test", BOOT, 42, self.rt, None)


class Resources(Case):
    def test_entry_boundary(self):
        self.rt.space = storage.LAUNCH-1
        with self.assertRaisesRegex(cal.Stop, "entry_space"):
            self.run_job()
        self.assertFalse(self.directory.exists())
        self.rt.space += 1
        self.assertEqual(self.until(2)["entry_free"], storage.LAUNCH)

    def test_inclusive_stop(self):
        def low():
            self.rt.space = storage.STOP + 3 - self.rt.calls
        result = self.until(10, low)
        self.assertEqual(self.rt.calls, 3)
        self.assertEqual(result["termination"], "active_space")
        check_manifest(self, self.directory)

    def test_hard_floor(self):
        def low():
            self.rt.space = storage.FLOOR
        with self.assertRaisesRegex(cal.Stop, "unsafe_to_finalize"):
            self.until(10, low)
        self.assertEqual(self.rt.calls, 1)
        self.assertEqual(len(list(self.directory.rglob("*.bin"))), 64)
        self.assertFalse((self.directory/"summary.json").exists())

    def test_collision(self):
        self.until(3)
        with self.assertRaises(FileExistsError):
            output.Evidence(self.parent, "test", self.rt.free)
        check_manifest(self, self.directory)

    def test_symlinks_and_traversal(self):
        for name in ("..", "../outside", "a/b", "/absolute", "a\n", "a"*49):
            with self.assertRaises(ValueError):
                self.run_job(name)
        link = self.parent/"link"
        link.symlink_to(self.parent)
        with self.assertRaises(ValueError):
            output.Evidence(link, "test", self.rt.free)
        self.directory.symlink_to(self.parent)
        with self.assertRaises(FileExistsError):
            self.run_job()
        self.assertEqual(self.rt.calls, 0)

    def test_no_overwrites(self):
        out = output.Evidence(self.parent, "test", self.rt.free)
        out.write("ok", b"first")
        with self.assertRaises(FileExistsError):
            out.write("ok", b"second")
        self.assertEqual((out.path/"ok").read_bytes(), b"first")
        with self.assertRaises(ValueError):
            out.write("../escape", b"unsafe")

    def test_timed_fixture_does_not_follow_links(self):
        root = self.parent/"fixture"
        root.mkdir()
        (root/"outside").symlink_to(self.parent)
        ticks = iter([100, 147])
        timed = output.TimedRoot(root, lambda: next(ticks))
        with patch.object(Path, "iterdir", autospec=True, wraps=Path.iterdir,
                          side_effect=Path.iterdir) as visits:
            storage.allocations({"fixture": timed}, root.stat().st_dev)
        visits.assert_called_once_with(root)
        self.assertEqual(timed.duration, 47)

    def test_changed_fixture_refused(self):
        root = self.parent/"fixture"
        root.mkdir()
        timed = output.TimedRoot(root, self.rt.mono)
        root.rename(self.parent/"old")
        root.symlink_to(self.parent)
        with self.assertRaises(ValueError):
            storage.allocations({"fixture": timed}, self.parent.stat().st_dev)

    def test_limit_with_reserve(self):
        out = output.Evidence(self.parent, "test", self.rt.free)
        self.assertEqual(output.LIMIT, 134217728)
        out.used = output.LIMIT - output.MARGIN - output.RESERVE - 1
        out.write("last", b"1")
        with self.assertRaisesRegex(cal.Stop, "evidence_budget"):
            out.write("extra", b"2")
        out.final = True
        out.write("summary", b"3")
        out.used = output.LIMIT-output.MARGIN
        with self.assertRaisesRegex(cal.Stop, "evidence_budget"):
            out.write("extra", b"4")

    def test_stop_with_manifest(self):
        with patch.object(output, "LIMIT", output.RESERVE+output.MARGIN+output.MIB+1):
            result = self.run_job()
        self.assertEqual(result["termination"], "evidence_budget")
        self.assertEqual(result["pooled"]["D"]["bytes"], 0)
        check_manifest(self, self.directory)

    def test_oversize(self):
        with patch.object(cal, "MAX_ROW", 100):
            result = self.run_job()
        self.assertEqual(result["termination"], "oversized_record")
        self.assertEqual(result["pooled"]["D"]["unpersisted"], 1)
        check_manifest(self, self.directory)

    def test_partial_finalization(self):
        with patch.object(cal, "report", side_effect=OSError):
            result = self.until(4)
        self.assertEqual(result["termination"], "OSError")
        self.assertEqual(result["collection"], "SIGINT")
        self.assertTrue((self.directory/"failure.json").is_file())
        check_manifest(self, self.directory)

    def test_manifest_detects_tampering(self):
        self.until(4)
        with (self.directory/"report.md").open("ab") as stream:
            stream.write(b"altered fixture")
        with self.assertRaises(AssertionError):
            check_manifest(self, self.directory)

    def test_unexpected_error_retains_prefix(self):
        def fail():
            if self.rt.calls == 35:
                raise TypeError("private")
        result = self.until(40, fail)
        self.assertEqual(result["termination"], "TypeError")
        self.assertEqual(result["pooled"]["D"]["dropped"], 1)
        self.assertNotIn("private", (self.directory/"summary.json").read_text())
        check_manifest(self, self.directory)


if __name__ == "__main__":
    unittest.main()
