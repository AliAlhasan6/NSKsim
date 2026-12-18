"""Offline W3a. All process, device, unit, space and time readings are synthetic."""
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments.diagnostics.k4_timing.supervisor import host_sources as sources
from experiments.diagnostics.k4_timing.supervisor.host_observer import (
    ACTIVE, CLEAR, UNKNOWN, HostObserver)


def put(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content)


class Fixture(sources.LinuxSources):
    now = 0
    space = 17_179_869_184

    def __init__(self, base):
        self.root = base
        super().__init__(base, {"output": base / "output"})
        self.states = {}
        self.proc_dir = base / "proc"
        put(self.proc_dir / "self/status", "NSpid:\t9\n")
        put(self.proc_dir / "self/mountinfo", "10 1 0:1 / /proc rw - proc proc rw\n")
        for pid in ("self", "1"):
            folder = self.proc_dir / pid / "ns"
            folder.mkdir(parents=True)
            (folder / "pid").symlink_to("pid:[42]")
        self.add(1, "systemd")
        self.add(2, "systemd-journal")
        self.add(9, "private")
        for key in sources.DATABASE[1:]:
            (base / key).mkdir(parents=True)
        for key in (*sources.LOCKS, sources.DATABASE[0]):
            put(base / key, "")
        put(self.proc_dir / "locks", "")
        self.disk = base / "sys/block/disk"
        self.part = self.disk / "p1"
        dev = base.stat().st_dev
        key = f"{os.major(dev)}:{os.minor(dev)}"
        link = base / "sys/dev/block" / key
        link.parent.mkdir(parents=True)
        link.symlink_to(self.part)
        put(self.part / "partition", "1")
        put(self.disk / "dev", "8:0")
        put(self.part / "dev", key)
        put(self.disk / "diskseq", "10")
        self.sectors(10)

    def sectors(self, n):
        for path in (self.disk, self.part):
            put(path / "stat", f"0 0 0 0 0 0 {n} 0 0 0 0")

    def add(self, pid, name="private", ticks=20, written=0):
        folder = self.proc_dir / str(pid)
        put(folder / "stat", f"{pid} (private) name) S 0 " + "0 " * 17 + str(ticks))
        put(folder / "comm", name + "\n")
        put(folder / "io", f"write_bytes: {written}\ncancelled_write_bytes: 0\n")

    def lock(self, pid, wait=False):
        info = (self.root / sources.LOCKS[0]).stat()
        key = f"{os.major(info.st_dev):02x}:{os.minor(info.st_dev):02x}:{info.st_ino}"
        arrow = "-> " if wait else ""
        put(self.proc_dir / "locks", f"2: {arrow}POSIX ADVISORY WRITE {pid} {key} 0 EOF\n")

    def mono(self):
        self.now += 10
        return self.now

    def wall(self):
        return 1_800_000_000_000_000_000 + self.now

    def free(self, path):
        return self.space

    def units(self):
        blocks = []
        for name in sources.SERVICES + sources.TIMERS:
            active, sub = self.states.get(name, ("inactive", "dead"))
            timer = ("\nNextElapseUSecRealtime=Thu 2030-01-03 10:00:00 UTC"
                     if name in sources.TIMERS else "\nMainPID=0")
            blocks.append(f"Id={name}\nActiveState={active}\nSubState={sub}\nLoadState=loaded"
                          f"\nActiveEnterTimestampMonotonic=10{timer}")
        return sources.unit_rows("\n\n".join(blocks))


class Observation(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.src = Fixture(Path(tmp.name))
        self.observer = HostObserver.synthetic(self.src, host_pid_ns=42)
        self.sample = self.observer.sample

    def findings(self, **kwargs):
        return self.sample(**kwargs)["findings"]

    def current(self):
        return self.findings()["maintenance"]["current"]

    def test_complete_scope(self):
        record = self.sample()
        scope = record["findings"]["visibility"]
        self.assertEqual(scope["state"], CLEAR)
        self.assertTrue(scope["complete"])
        self.assertEqual(scope["counters"], 3)
        self.assertNotIn("private", json.dumps(record))
        self.assertEqual(record["raw"]["inventory"][1]["started_ticks"], 20)

    def test_unanchored_namespace(self):
        obs = HostObserver.synthetic(self.src)
        self.assertEqual(obs.sample()["findings"]["visibility"]["state"], UNKNOWN)

    def test_restricted_namespace(self):
        put(self.src.proc_dir / "self/status", "NSpid: 100 9")
        result = self.findings()
        self.assertEqual(result["visibility"]["signals"], ["pid_namespace"])
        self.assertEqual(result["maintenance"]["current"]["state"], UNKNOWN)

    def test_consistent_but_wrong_namespace(self):
        obs = HostObserver.synthetic(self.src, host_pid_ns=30)
        self.assertEqual(obs.sample()["findings"]["visibility"]["state"], ACTIVE)

    def test_hidepid(self):
        put(self.src.proc_dir / "self/mountinfo", "10 1 0:1 / /proc rw - proc proc rw,hidepid=2")
        self.assertEqual(self.findings()["visibility"]["signals"], ["proc_mount"])

    def test_missing_mandatory_service(self):
        self.src.add(2)
        self.assertIn("journald", self.findings()["visibility"]["gaps"])

    def test_missing_procfs(self):
        self.src.proc.root = self.src.root / "absent"
        findings = self.findings()
        self.assertEqual(findings["visibility"]["state"], UNKNOWN)
        self.assertEqual(findings["maintenance"]["current"]["state"], UNKNOWN)
        self.assertEqual(findings["processes"]["reason"], "inventory_unavailable")

    def test_namespace_denied(self):
        with patch.object(self.src, "namespace", side_effect=PermissionError("private")):
            record = self.sample()
        self.assertEqual(record["raw"]["visibility"]["init_ns"]["error"], "denied")
        self.assertEqual(record["findings"]["visibility"]["state"], UNKNOWN)
        self.assertNotIn("private", json.dumps(record))

    def test_unrelated_inaccessible(self):
        original = self.src.proc.birth

        def limited(pid):
            if pid == 9:
                raise PermissionError
            return original(pid)

        with patch.object(self.src.proc, "birth", limited):
            result = self.findings()
        self.assertEqual(result["visibility"]["state"], UNKNOWN)
        self.assertFalse(result["visibility"]["complete"])
        self.assertEqual(result["visibility"]["identities"], 2)
        self.assertEqual(result["maintenance"]["current"]["state"], UNKNOWN)

    def test_unheld_existing_lock_and_idle(self):
        self.src.lock(9, wait=True)
        result = self.findings()["maintenance"]
        self.assertEqual(result["owners"][sources.LOCKS[0]], [])
        self.assertEqual(result["current"]["state"], CLEAR)
        self.assertEqual(result["transitions"]["state"], UNKNOWN)
        self.assertEqual(self.findings()["maintenance"]["transitions"]["state"], CLEAR)

    def test_active_lock(self):
        self.src.lock(9)
        result = self.findings()["maintenance"]
        self.assertEqual(result["current"]["state"], ACTIVE)
        self.assertEqual(result["owners"][sources.LOCKS[0]][0]["observed_ticks"], 20)

    def test_unknown_owner(self):
        self.src.lock(-1)
        result = self.findings()["maintenance"]
        self.assertEqual(result["current"]["state"], ACTIVE)
        self.assertEqual(result["owners"][sources.LOCKS[0]][0]["correlation"], UNKNOWN)

    def test_unreadable_lock_table(self):
        put(self.src.proc_dir / "locks", "bad record")
        self.assertEqual(self.current()["state"], UNKNOWN)
        self.assertEqual(self.current()["state"], UNKNOWN)

    def test_unsupported_service_probe(self):
        with patch.object(self.src, "units", side_effect=NotImplementedError):
            self.assertEqual(self.current()["state"], UNKNOWN)

    def test_unit_timeout(self):
        with patch.object(self.src, "units", side_effect=subprocess.TimeoutExpired("private", 1)):
            record = self.sample()
        self.assertEqual(record["raw"]["units"]["error"], "timeout")
        self.assertNotIn("private", json.dumps(record))

    def test_scheduled_only(self):
        self.src.states[sources.TIMERS[0]] = ("active", "waiting")
        result = self.findings()["maintenance"]
        self.assertEqual(result["scheduled"], [sources.TIMERS[0]])
        self.assertEqual(result["current"]["state"], CLEAR)

    def test_stale_schedule(self):
        self.src.states[sources.TIMERS[0]] = ("active", "waiting")
        with patch.object(self.src, "wall", return_value=2_000_000_000_000_000_000):
            self.assertEqual(self.current()["state"], UNKNOWN)

    def test_unit_query_contract(self):
        with patch.object(subprocess, "check_output", return_value=(
                "Id=apt-daily.timer\nActiveState=active\nLoadState=loaded\nSubState=waiting\n"
                "NextElapseUSecRealtime=Thu 2030-01-03 10:00:00 UTC")) as query:
            result = sources.LinuxSources.units(self.src)
        self.assertIn("show", query.call_args.args[0])
        self.assertEqual(query.call_args.kwargs["env"]["TZ"], "UTC")
        self.assertGreater(result["apt-daily.timer"]["next_epoch_ns"], self.src.wall())

    def test_missing_database(self):
        (self.src.root / sources.DATABASE[0]).rename(self.src.root / "gone")
        self.assertEqual(self.current()["state"], UNKNOWN)

    def test_partial_units(self):
        units = self.src.units()
        del units[sources.SERVICES[0]]
        with patch.object(self.src, "units", return_value=units):
            self.sample()
            result = self.findings()["maintenance"]
            self.assertEqual(result["current"]["state"], UNKNOWN)
            self.assertEqual(result["transitions"]["state"], UNKNOWN)
        self.assertEqual(self.findings()["maintenance"]["transitions"]["state"], UNKNOWN)

    def test_lock_pid_changed(self):
        self.src.lock(9)
        original = self.src.locks

        def race():
            self.src.add(9, ticks=90)
            return original()

        with patch.object(self.src, "locks", race):
            result = self.findings()["maintenance"]
        self.assertEqual(result["owners"][sources.LOCKS[0]][0]["correlation"], UNKNOWN)

    def test_upgrade_starts_between_polls(self):
        self.assertEqual(self.current()["state"], CLEAR)
        self.src.states[sources.SERVICES[1]] = ("activating", "start")
        result = self.findings()["maintenance"]
        self.assertIn(sources.SERVICES[1], result["current"]["signals"])
        self.assertEqual(result["transitions"]["state"], ACTIVE)

    def test_package_markers(self):
        for marker in ("apt", "apt-get", "dpkg", "unattended-upgr"):
            with self.subTest(marker=marker):
                self.src.add(9, marker)
                self.assertEqual(self.current()["state"], ACTIVE)

    def test_database_change(self):
        self.sample()
        put(self.src.root / sources.DATABASE[0], "private")
        result = self.findings()["maintenance"]
        self.assertIn(sources.DATABASE[0], result["transitions"]["signals"])
        self.assertNotIn("private", json.dumps(result))

    def events(self, **kwargs):
        return self.findings(**kwargs)["processes"]["events"]

    def test_stable_and_unknown_ownership(self):
        self.sample()
        self.assertEqual(self.events()[9]["state"], CLEAR)
        self.src.add(9, written=1024)
        event = self.events()[9]
        self.assertEqual(event["owner"], UNKNOWN)
        self.assertEqual(event["delta_bytes"], 1024)

    def test_mixed_writers(self):
        self.src.add(10)
        owners = dict(verified_owned={(9, 20)}, verified_external={(10, 20)})
        self.sample(**owners)
        self.src.add(9, written=1000)
        self.src.add(10, written=5000000)
        result = self.events(**owners)
        self.assertEqual(result[9]["owner"], "diagnostic")
        self.assertEqual(result[10]["owner"], "external")
        self.assertEqual(result[10]["delta_bytes"], 5000000)
        self.assertEqual(result[10]["state"], ACTIVE)
        self.assertEqual(self.events()[9]["owner"], UNKNOWN)

    def test_contradictory_ownership(self):
        with self.assertRaises(ValueError):
            self.sample(verified_owned={(9, 20)}, verified_external={(9, 20)})

    def test_pid_reuse(self):
        self.sample()
        self.src.add(9, ticks=40, written=60)
        record = self.sample(verified_owned=[(9, 20)])
        self.assertEqual(record["raw"]["inventory"][9]["owner"], UNKNOWN)
        self.assertEqual(record["findings"]["processes"]["events"][9]["reason"], "pid_reused")

    def test_counter_reset(self):
        self.src.add(9, written=100)
        self.sample()
        self.src.add(9, written=10)
        self.assertEqual(self.events()[9]["reason"], "counter_reset")

    def test_counter_denied(self):
        self.sample()
        with patch.object(self.src, "counter", side_effect=PermissionError):
            self.assertEqual(self.events()[9]["reason"], "counter_unavailable")
        self.assertEqual(self.events()[9]["state"], UNKNOWN)

    def test_vanish_while_reading(self):
        original = self.src.counter

        def race(pid):
            if pid == 9:
                (self.src.proc_dir / "9/stat").rename(self.src.root / "gone")
            return original(pid)

        with patch.object(self.src, "counter", race):
            record = self.sample()
        self.assertEqual(record["raw"]["inventory"][9]["error"], "vanished")

    def test_appearance_exit_and_blind_interval(self):
        self.sample()
        self.src.add(10, written=50)
        self.assertEqual(self.events()[10]["reason"], "appeared")
        (self.src.proc_dir / "10").rename(self.src.root / "gone")
        self.assertEqual(self.events()[10]["reason"], "disappeared")
        self.src.add(11, written=4096)
        (self.src.proc_dir / "11").rename(self.src.root / "brief")
        result = self.findings()["processes"]
        self.assertNotIn(11, result["events"])
        self.assertEqual(result["attribution"], UNKNOWN)

    def test_device_counters(self):
        self.sample()
        self.src.sectors(12)
        result = self.findings()["devices"]
        for key in ("partition", "disk"):
            self.assertEqual(result[key]["write_bytes"], 1024)
        self.src.sectors(1)
        self.assertEqual(self.findings()["devices"]["disk"]["reason"], "counter_reset")

    def test_device_replacement(self):
        self.sample()
        put(self.src.disk / "diskseq", "20")
        self.assertEqual(self.findings()["devices"]["partition"]["reason"], "device_changed")

    def test_missing_stats(self):
        self.sample()
        (self.src.part / "stat").rename(self.src.root / "gone")
        result = self.findings()["devices"]
        self.assertEqual(result["partition"]["state"], UNKNOWN)
        self.assertEqual(result["disk"]["state"], CLEAR)

    def test_filesystem_change(self):
        self.sample(walk=True)
        self.src.directory = self.src.disk
        self.assertEqual(self.findings(walk=True)["filesystem"]["reason"], "filesystem_changed")

    def test_unattributed_decline(self):
        self.sample(walk=True)
        path = self.src.outputs["output"]
        put(path, "private")
        size = path.stat().st_blocks * 512
        self.src.space -= size + 123
        result = self.findings(walk=True)["filesystem"]
        self.assertEqual(result["allocation_growth"]["output"], size)
        self.assertEqual(result["unattributed"], 123)
        self.assertEqual(result["state"], ACTIVE)

    def test_inaccessible_free(self):
        self.sample(walk=True)
        with patch.object(self.src, "free", side_effect=PermissionError):
            result = self.findings(walk=True)
        self.assertEqual(result["filesystem"]["state"], UNKNOWN)
        self.assertEqual(result["devices"]["disk"]["state"], CLEAR)

    def test_no_walk_by_default(self):
        with patch.object(sources.storage, "allocations", side_effect=AssertionError):
            self.sample()
            self.assertEqual(self.findings()["filesystem"]["state"], UNKNOWN)

    def test_latency_and_gap(self):
        a = self.sample()
        self.src.now += 500
        b = self.sample()
        self.assertIsNone(a["gap_ns"])
        self.assertEqual(b["gap_ns"], 510)
        self.assertEqual(b["duration_ns"], b["end_ns"] - b["start_ns"])
        self.assertEqual(b["costs"]["units"]["duration_ns"], 10)
        self.assertEqual(b["epoch_ns"] - a["epoch_ns"], b["interval_ns"])
        self.assertEqual(b["findings"]["processes"]["events"][9]["interval_ns"], b["interval_ns"])

    def test_regressed_clock(self):
        self.sample()
        self.src.now = 0
        self.assertEqual(self.findings()["state"], UNKNOWN)
        self.assertEqual(self.findings()["processes"]["reason"], "no_baseline")

    def test_synthetic_isolation(self):
        record = self.sample()
        self.assertEqual(record["source"], "synthetic")
        record["source"] = "linux"
        record["raw"]["inventory"][9]["write_bytes"] = 100
        self.assertEqual(self.events()[9]["state"], CLEAR)
        live = HostObserver(self.src.root, {})
        live._source = self.src
        with self.assertRaises(ValueError):
            live.sample()
        with self.assertRaises(TypeError):
            HostObserver(self.src.root, {}, source=self.src)


if __name__ == "__main__":
    unittest.main()
