"""Synthetic clocks and evidence only. No Linux providers, planner or calibration."""
from copy import deepcopy
from dataclasses import replace
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from experiments.diagnostics.k4_timing.supervisor import candidate_replay as replay, storage
from experiments.diagnostics.k4_timing.supervisor.calibration_stats import SECOND, reduce_record
from experiments.diagnostics.k4_timing.supervisor.candidate_model import Model
from experiments.diagnostics.k4_timing.supervisor.candidate_policy import (
    RESIDENT, Role, maintenance, visibility)
from experiments.diagnostics.k4_timing.supervisor.candidate_space import Entry, Walk, filesystem_pair
from experiments.diagnostics.k4_timing.supervisor.host_observer import interpret, timing
from experiments.diagnostics.k4_timing.supervisor.host_sources import DATABASE, LOCKS, SERVICES, TIMERS

DENIED = {"error": "denied"}
NS = 77
DIRECTORY = [8, 2, 11]


def raw_at(start, helper=False):
    stamp = dict(file_id=[8, 2, 12], ctime_ns=1, size=1)
    frequent = dict(
        visibility=dict(observer_ns=NS, init_ns=NS, nspid=[8],
                        mount=dict(id=1, procfs=True, root=True, limits=[])),
        database={name: deepcopy(stamp) for name in DATABASE},
        locks={name: dict(stamp, holders=[]) for name in LOCKS},
        filesystem=dict(identity=dict(directory=DIRECTORY, fsid=9), allocated={"fixture": 9},
                        available=storage.LAUNCH - start // SECOND),
        devices={name: dict(identity=dict(dev=dev, diskseq=1, inode=2),
                            sectors_written=start // SECOND)
                 for name, dev in (("disk", "8:0"), ("partition", "8:2"))})
    units = {name: dict(LoadState="loaded", ActiveState="inactive", SubState="dead", MainPID=0)
             for name in SERVICES}
    for name in TIMERS:
        units[name] = dict(LoadState="loaded", ActiveState="active", SubState="waiting",
                           next_epoch_ns=1000 * SECOND)
    rows = {pid: dict(pid=pid, ppid=1, started_ticks=pid, marker=marker, owner="UNKNOWN",
                      start_ns=start, end_ns=start, write_bytes=start // SECOND)
            for pid, marker in ((1, "systemd"), (2, "systemd-journal"), (3, "other"))}
    expensive = dict(inventory=rows, units=units)
    if helper:
        units[RESIDENT].update(ActiveState="active", SubState="running", MainPID=3,
                               ActiveEnterTimestampMonotonic=20)
        rows[3]["marker"] = "unattended-upgr"
        expensive["role"] = Role(3, 3, 3, RESIDENT, "shutdown-wait", True)
    return frequent, expensive


class Schedule(unittest.TestCase):
    def setUp(self):
        self.calls = []
        self.delay = {}
        self.edit = lambda f, s, i: None
        self.model = Model(0, NS, self.source)

    def source(self, tier, due, start):
        i = due // SECOND
        self.calls.append((tier, i))
        fast, slow = raw_at(start)
        self.edit(fast, slow, i)
        return start + self.delay.get((tier, i), 0), fast if tier == "frequent" else slow

    def ticks(self, n):
        return [self.model.tick(i * SECOND, i * SECOND, "fixture") for i in range(n)]

    def slow(self):
        return [i for tier, i in self.calls if tier == "expensive"]

    def test_independent_pairs(self):
        ticks = self.ticks(21)
        self.assertEqual(self.slow(), [0, 10, 20])
        self.assertEqual(len(self.calls), 24)
        first = ticks[0]["snapshot"]
        self.assertEqual(first["comparisons"]["expensive"]["reason"], "no_baseline")
        self.assertEqual(first["maintenance"]["state"], "UNKNOWN")
        self.assertEqual(ticks[1]["decisions"]["expensive"], "unsampled")
        mid = ticks[9]["snapshot"]
        self.assertEqual(mid["components"]["role"]["state"], "unsampled")
        self.assertEqual(mid["components"]["inventory"]["age_ns"], 9 * SECOND)
        self.assertEqual(mid["components"]["units"]["state"], "cached")
        self.assertEqual(mid["maintenance"]["state"], "NONE_OBSERVED")
        now = ticks[10]["snapshot"]
        self.assertEqual(now["components"]["units"]["state"], "fresh")
        self.assertEqual(now["comparisons"]["frequent"]["filesystem"]["available_loss"], 1)
        event = now["comparisons"]["expensive"]["events"][3]
        self.assertEqual((event["delta_bytes"], event["owner"]), (10, "UNKNOWN"))

    def test_query_timeout_does_not_block(self):
        self.delay["expensive", 10] = 3 * SECOND
        self.edit = lambda f, s, i: s.update(units={"error": "timeout"}) if i == 10 else None
        ticks = self.ticks(13)
        for i in (10, 11, 12):
            view = ticks[i]["snapshot"]
            self.assertEqual(view["pending"], ["expensive"])
            self.assertEqual(view["components"]["locks"]["state"], "fresh")
            self.assertEqual(view["components"]["units"]["state"], "cached")
        self.assertEqual(self.model.view(13 * SECOND - 1, 0)["components"]["units"]["state"],
                         "stale")
        end = self.model.view(13 * SECOND, 0)
        self.assertEqual(end["components"]["units"]["value"], {"error": "timeout"})
        self.assertEqual(end["components"]["units"]["state"], "unavailable")
        self.assertEqual(end["maintenance"]["state"], "UNKNOWN")
        self.assertEqual(end["comparisons"]["expensive"]["events"][3]["delta_bytes"], 10)

    def test_delayed_publication(self):
        self.delay["expensive", 0] = 2 * SECOND
        ticks = self.ticks(3)
        self.assertIsNone(ticks[1]["snapshot"]["components"]["units"]["value"])
        row = ticks[2]["snapshot"]["components"]["units"]
        self.assertEqual((row["scheduled_ns"], row["started_ns"], row["completed_ns"],
                          row["age_ns"]), (0, 0, 2 * SECOND, 2 * SECOND))

    def test_busy_slot_breaks_baseline(self):
        self.delay["expensive", 0] = 11 * SECOND
        ticks = self.ticks(12)
        self.assertEqual(ticks[10]["decisions"]["expensive"], "missed")
        self.assertEqual(ticks[10]["snapshot"]["components"]["units"]["state"], "missed")
        self.assertEqual(ticks[11]["snapshot"]["comparisons"]["expensive"]["reason"],
                         "no_baseline")

    def test_stalled_frequent(self):
        self.delay["frequent", 1] = 2 * SECOND
        ticks = self.ticks(4)
        self.assertEqual(ticks[2]["decisions"]["frequent"], "missed")
        self.assertNotIn("available_loss", ticks[3]["snapshot"]["comparisons"]["frequent"]
                         ["filesystem"])

    def test_no_catchup(self):
        for i in range(4):
            t = self.model.tick(4 * SECOND, 0, "fixture")
            self.assertEqual(t["decisions"]["frequent"], "missed")
        self.assertFalse(self.calls)
        self.model.tick(4 * SECOND, 0, "fixture")
        self.assertEqual(len(self.calls), 2)

    def test_deadline_crossed_while_busy(self):
        self.delay["frequent", 0] = SECOND + 1
        self.ticks(1)
        late = self.model.tick(SECOND + 2, 0, "fixture")
        self.assertEqual(late["decisions"]["frequent"], "missed")

    def test_missing_device_identity(self):
        def edit(f, s, i):
            if i == 1:
                del f["devices"]["disk"]["identity"]["diskseq"]
        self.edit = edit
        for tick in self.ticks(3)[1:]:
            layers = tick["snapshot"]["comparisons"]["frequent"]["devices"]
            self.assertEqual(layers["disk"]["state"], "UNKNOWN")
            self.assertEqual(layers["partition"]["write_bytes"], 512)

    def test_service_survives_visibility_failure(self):
        def edit(f, s, i):
            s["units"][SERVICES[0]].update(ActiveState="active", SubState="running", MainPID=2)
            if i == 1:
                f["visibility"] = DENIED
        self.edit = edit
        snap = self.ticks(2)[1]["snapshot"]
        self.assertEqual(snap["maintenance"]["state"], "ACTIVE")
        self.assertIn("visibility:denied", snap["maintenance"]["gaps"])
        self.assertEqual(snap["comparisons"]["expensive"]["state"], "UNKNOWN")

    def test_positive_role_requires_two_readings(self):
        def edit(f, s, i):
            s.update(raw_at(i * SECOND, True)[1])
            if i == 20:
                s["role"] = DENIED
        self.edit = edit
        ticks = self.ticks(21)
        self.assertEqual(ticks[9]["snapshot"]["maintenance"]["state"], "UNKNOWN")
        self.assertEqual(ticks[10]["snapshot"]["maintenance"]["state"], "RESIDENT_IDLE")
        self.assertEqual(ticks[20]["snapshot"]["maintenance"]["state"], "UNKNOWN")

    def test_cached_schedule_expires(self):
        self.edit = lambda f, s, i: s["units"][TIMERS[0]].update(next_epoch_ns=2 * SECOND)
        ticks = self.ticks(3)
        self.assertEqual(ticks[1]["snapshot"]["maintenance"]["state"], "NONE_OBSERVED")
        self.assertEqual(ticks[2]["snapshot"]["maintenance"]["state"], "UNKNOWN")

    def test_missing_counter_clock(self):
        self.edit = lambda f, s, i: s["inventory"][3].update(end_ns=i * SECOND + 1)
        result = self.ticks(11)[10]["snapshot"]
        self.assertEqual(result["comparisons"]["expensive"]["events"][3]["reason"],
                         "counter_unavailable")

    def test_event_coalescing(self):
        def edit(f, s, i):
            if i >= 2:
                f["locks"][LOCKS[0]]["holders"] = [dict(pid=-1)]
                f["database"][DATABASE[0]]["size"] += 1
                f["visibility"]["init_ns"] = DENIED
        self.edit = edit
        ticks = self.ticks(31)
        self.assertEqual(self.slow(), [0, 5, 10, 20, 30])
        self.assertTrue({"held_lock", "database_change", "init_ns"} <= set(ticks[5]["triggers"]))

    def test_changing_every_tick(self):
        self.edit = lambda f, s, i: f["database"][DATABASE[0]].update(size=i)
        self.ticks(31)
        self.assertEqual(self.slow(), list(range(0, 31, 5)))

    def test_service_change_refresh(self):
        self.edit = lambda f, s, i: s["units"][SERVICES[0]].update(MainPID=int(i >= 10))
        self.ticks(17)
        self.assertEqual(self.slow(), [0, 10, 15])

    def test_cache_expiry(self):
        self.ticks(1)
        for name, ttl in (("locks", 2), ("inventory", 12)):
            self.assertEqual(self.model.view(ttl * SECOND, 0)["components"][name]["state"], "cached")
            view = self.model.view(ttl * SECOND + 1, 0)
            self.assertEqual(view["components"][name]["state"], "stale")
            self.assertEqual(view["maintenance"]["state"], "UNKNOWN")

    def test_regression(self):
        self.ticks(2)
        with self.assertRaises(ValueError):
            self.model.view(0, 0)
        with self.assertRaises(ValueError):
            self.model.tick(2 * SECOND, 0, "fixture")

    def test_source_change(self):
        self.ticks(2)
        view = self.model.tick(2 * SECOND, 0, "other")["snapshot"]
        self.assertEqual(view["comparisons"]["expensive"]["reason"], "no_baseline")
        self.assertNotIn("available_loss", view["comparisons"]["frequent"]["filesystem"])

    def test_partial_failure(self):
        def edit(f, s, i):
            if i == 1:
                f["filesystem"].update(available=DENIED)
                f["locks"] = DENIED
            if i == 10:
                s["inventory"][1].update(write_bytes=DENIED)
        self.edit = edit
        ticks = self.ticks(21)
        for i in (1, 2):
            snap = ticks[i]["snapshot"]
            self.assertEqual(snap["maintenance"]["state"], "UNKNOWN")
            self.assertNotIn("available_loss", snap["comparisons"]["frequent"]["filesystem"])
            self.assertEqual(snap["comparisons"]["frequent"]["devices"]["disk"]["write_bytes"], 512)
        for i in (10, 20):
            self.assertEqual(ticks[i]["snapshot"]["comparisons"]["expensive"]["events"][1]
                             ["reason"], "counter_unavailable")

    def test_replacements_and_resets(self):
        def edit(f, s, i):
            if i == 10:
                s["inventory"][2]["started_ticks"] += 1
                s["inventory"][3]["write_bytes"] = 0
                f["devices"]["disk"]["identity"]["diskseq"] += 1
                f["devices"]["partition"]["sectors_written"] = 0
            elif not i:
                s["inventory"][3]["write_bytes"] = 1
        self.edit = edit
        data = self.ticks(11)[10]["snapshot"]["comparisons"]
        self.assertEqual(data["expensive"]["events"][2]["reason"], "pid_reused")
        self.assertEqual(data["expensive"]["events"][3]["reason"], "counter_reset")
        self.assertEqual(data["frequent"]["devices"]["disk"]["reason"], "device_changed")
        self.assertEqual(data["frequent"]["devices"]["partition"]["reason"], "counter_reset")

    def test_namespace_replacement(self):
        self.edit = lambda f, s, i: f["visibility"]["mount"].update(id=1 + int(i >= 3))
        ticks = self.ticks(6)
        self.assertEqual(ticks[5]["snapshot"]["comparisons"]["expensive"]["reason"],
                         "no_baseline")

    def test_init_contradiction_requires_fresh_inventory(self):
        def edit(f, s, i):
            if i == 1:
                f["visibility"]["init_ns"] = 999
        self.edit = edit
        ticks = self.ticks(6)
        for i in range(1, 5):
            snap = ticks[i]["snapshot"]
            self.assertEqual(snap["maintenance"]["state"], "UNKNOWN")
            self.assertEqual(snap["components"]["inventory"]["state"], "unavailable")
            self.assertEqual(snap["comparisons"]["expensive"]["state"], "UNKNOWN")
        restored = ticks[5]["snapshot"]
        self.assertEqual(restored["maintenance"]["state"], "NONE_OBSERVED")
        self.assertEqual(restored["comparisons"]["expensive"]["reason"], "no_baseline")

    def test_contradiction_keeps_independent_positives(self):
        def edit(f, s, i):
            s["units"][SERVICES[0]].update(ActiveState="active", SubState="running", MainPID=2)
            if i == 1:
                f["visibility"]["init_ns"] = 999
                f["database"][DATABASE[0]]["size"] += 1
        self.edit = edit
        result = self.ticks(2)[1]["snapshot"]["maintenance"]
        self.assertEqual(result["state"], "ACTIVE")
        self.assertEqual(result["coverage"], "UNKNOWN")
        self.assertCountEqual(result["positive"], [SERVICES[0], "metadata:" + DATABASE[0]])

    def test_contradiction_and_recovery_completion_order(self):
        # A concurrent inventory started before the first restored agreement.
        for recovery in (False, True):
            for fast, slow in ((0, 0), (0, 5), (5, 0), (5, 5)):
                with self.subTest(recovery=recovery, fast=fast, slow=slow):
                    self.setUp()
                    def edit(f, s, i):
                        if i == (9 if recovery else 10):
                            f["visibility"]["init_ns"] = 999
                    self.edit = edit
                    self.delay["frequent", 10] = fast
                    self.delay["expensive", 10] = slow
                    ticks = self.ticks(16)
                    for i in range(11, 15):
                        snap = ticks[i]["snapshot"]
                        self.assertEqual(snap["maintenance"]["state"], "UNKNOWN")
                        self.assertNotIn("events", snap["comparisons"]["expensive"])
                    self.assertEqual(ticks[15]["snapshot"]["maintenance"]["state"], "NONE_OBSERVED")

    def test_denial_and_missing_after_contradiction(self):
        def edit(f, s, i):
            if i == 1:
                f["visibility"]["init_ns"] = 999
            elif 2 <= i <= 5:
                f["visibility"]["init_ns"] = DENIED
            elif i == 6:
                del f["visibility"]["init_ns"]
        self.edit = edit
        ticks = self.ticks(11)
        self.assertEqual(ticks[2]["snapshot"]["visibility"]["gaps"]["init_ns"], "denied")
        self.assertIn("init_ns", ticks[6]["snapshot"]["visibility"]["gaps"])
        self.assertEqual(ticks[7]["snapshot"]["maintenance"]["state"], "UNKNOWN")
        self.assertEqual(ticks[10]["snapshot"]["maintenance"]["state"], "NONE_OBSERVED")

    def test_persistent_denial_local_pairs(self):
        self.edit = lambda f, s, i: f["visibility"].update(init_ns=DENIED)
        ticks = self.ticks(31)
        self.assertEqual(self.slow(), [0, 5, 10, 20, 30])
        self.assertTrue(all(t["snapshot"]["maintenance"]["state"] == "UNKNOWN" for t in ticks))
        self.assertEqual(ticks[10]["snapshot"]["comparisons"]["expensive"]["events"][3]
                         ["delta_bytes"], 5)

    def test_helper_must_reestablish_two_proofs(self):
        def edit(f, s, i):
            s.update(raw_at(i * SECOND, True)[1])
            if i == 11:
                f["visibility"]["init_ns"] = 999
        self.edit = edit
        ticks = self.ticks(21)
        self.assertEqual(ticks[10]["snapshot"]["maintenance"]["state"], "RESIDENT_IDLE")
        for i in (11, 12, 15, 19):
            self.assertFalse(ticks[i]["snapshot"]["maintenance"]["role_verified"])
        self.assertEqual(ticks[20]["snapshot"]["maintenance"]["state"], "RESIDENT_IDLE")

    def test_cached_timer_refresh_once(self):
        self.edit = lambda f, s, i: s["units"][TIMERS[0]].update(next_epoch_ns=2 * SECOND)
        ticks = self.ticks(31)
        self.assertEqual(self.slow(), [0, 5, 10, 20, 30])
        self.assertIn("timer:" + TIMERS[0], ticks[2]["triggers"])
        self.assertTrue(all(t["snapshot"]["maintenance"]["state"] == "UNKNOWN" for t in ticks[2:]))

    def test_cached_timer_recovery_and_second_expiry(self):
        def edit(f, s, i):
            s["units"][TIMERS[0]]["next_epoch_ns"] = (2 if i == 0 else 13) * SECOND
        self.edit = edit
        ticks = self.ticks(22)
        self.assertEqual(self.slow(), [0, 5, 10, 15, 20])
        self.assertEqual(ticks[5]["snapshot"]["maintenance"]["state"], "NONE_OBSERVED")
        self.assertIn("timer:" + TIMERS[0], ticks[13]["triggers"])
        self.assertNotIn("timer:" + TIMERS[0], ticks[12]["triggers"])

    def test_supplied_epoch_and_pending_timer(self):
        self.delay["expensive", 0] = 3 * SECOND
        self.edit = lambda f, s, i: s["units"][TIMERS[0]].update(next_epoch_ns=50)
        ticks = [self.model.tick(i * SECOND, epoch, "fixture")
                 for i, epoch in enumerate((0, 100, 100, 49, 50, 51))]
        self.assertFalse(any("timer:" + TIMERS[0] in t["triggers"] for t in ticks[:4]))
        self.assertIn("timer:" + TIMERS[0], ticks[4]["triggers"])
        self.assertEqual(self.slow(), [0, 5])

    def test_package_marker_change_same_birth(self):
        def edit(f, s, i):
            if i >= 10:
                s["inventory"][3]["marker"] = "dpkg"
        self.edit = edit
        ticks = self.ticks(31)
        self.assertEqual(self.slow(), [0, 10, 15, 20, 30])
        self.assertIn("marker_appeared", ticks[15]["triggers"])
        self.assertEqual(ticks[10]["snapshot"]["maintenance"]["state"], "UNKNOWN")
        self.assertNotIn("process_identity", ticks[15]["triggers"])

    def test_marker_change_then_removal(self):
        def edit(f, s, i):
            s["inventory"][3]["marker"] = "dpkg" if i < 10 else "apt" if i < 20 else "other"
        self.edit = edit
        ticks = self.ticks(31)
        self.assertIn("marker_changed", ticks[15]["triggers"])
        self.assertIn("marker_disappeared", ticks[25]["triggers"])
        self.assertEqual(ticks[25]["snapshot"]["maintenance"]["state"], "NONE_OBSERVED")

    def test_unknown_marker_is_not_a_disappearance(self):
        def edit(f, s, i):
            s["inventory"][3]["marker"] = "dpkg" if i < 10 else None
        self.edit = edit
        ticks = self.ticks(16)
        self.assertIn("markers", ticks[15]["triggers"])
        self.assertNotIn("marker_disappeared", ticks[15]["triggers"])
        self.assertEqual(ticks[10]["snapshot"]["maintenance"]["state"], "UNKNOWN")

    def test_newly_readable_package_marker(self):
        def edit(f, s, i):
            if i < 10:
                s["inventory"][3] = DENIED
            else:
                s["inventory"][3]["marker"] = "dpkg"
        self.edit = edit
        ticks = self.ticks(26)
        self.assertIn("marker_newly_readable", ticks[15]["triggers"])
        self.assertNotIn("process_identity", ticks[15]["triggers"])
        self.assertEqual(self.slow(), [0, 5, 10, 15, 20])

    def test_marked_process_reuse_and_exit(self):
        def edit(f, s, i):
            if i >= 20:
                del s["inventory"][3]
            else:
                s["inventory"][3].update(marker="dpkg", started_ticks=3 if i < 10 else 4)
        self.edit = edit
        ticks = self.ticks(26)
        self.assertIn("process_identity", ticks[15]["triggers"])
        self.assertIn("marked_process_exit", ticks[25]["triggers"])

    def test_stable_helper_no_extra_refresh(self):
        self.edit = lambda f, s, i: s.update(raw_at(i * SECOND, True)[1])
        self.ticks(31)
        self.assertEqual(self.slow(), [0, 10, 20, 30])

    def test_adjacent_event_and_periodic(self):
        for delay, decision in ((0, "started"), (2 * SECOND, "missed")):
            with self.subTest(delay=delay):
                self.setUp()
                self.delay["expensive", 9] = delay
                self.edit = lambda f, s, i: f["database"][DATABASE[0]].update(size=int(i >= 8))
                ticks = self.ticks(21)
                self.assertEqual(ticks[9]["decisions"]["expensive"], "started")
                self.assertEqual(ticks[10]["decisions"]["expensive"], decision)
                self.assertEqual(ticks[20]["decisions"]["expensive"], "started")
                if delay:
                    self.assertEqual(self.slow(), [0, 9, 14, 20])

    def test_marker_entry_with_positive_service(self):
        def edit(f, s, i):
            if i >= 10:
                s["inventory"][7] = dict(s["inventory"][3], pid=7, marker="apt")
                s["units"][SERVICES[0]].update(ActiveState="active", SubState="running", MainPID=7)
        self.edit = edit
        ticks = self.ticks(16)
        self.assertIn("marked_process_entry", ticks[15]["triggers"])
        result = ticks[10]["snapshot"]["maintenance"]
        self.assertEqual(result["state"], "ACTIVE")
        self.assertIn("ambiguous_marker:apt", result["gaps"])

    def test_expiring_timer_during_query(self):
        self.delay["expensive", 10] = 3 * SECOND
        self.edit = lambda f, s, i: s["units"][TIMERS[0]].update(next_epoch_ns=11 * SECOND)
        ticks = self.ticks(21)
        self.assertIn("timer:" + TIMERS[0], ticks[11]["triggers"])
        self.assertEqual(ticks[11]["snapshot"]["pending"], ["expensive"])
        self.assertEqual(self.slow(), [0, 10, 15, 20])

    def test_observer_namespace_replacement(self):
        def edit(f, s, i):
            if i == 1:
                f["visibility"]["observer_ns"] = 88
        self.edit = edit
        ticks = self.ticks(6)
        self.assertEqual(ticks[2]["snapshot"]["maintenance"]["state"], "UNKNOWN")
        self.assertEqual(ticks[5]["snapshot"]["comparisons"]["expensive"]["reason"], "no_baseline")

    def test_malformed_nested_shapes(self):
        cases = (
            ("locks", LOCKS[0], None), ("database", DATABASE[0], []),
            ("inventory", 3, None), ("inventory", 1, {"pid": True, "started_ticks": 1}),
            ("units", RESIDENT, []), ("units", TIMERS[1], None),
            ("visibility", "mount", None), ("visibility", "nspid", [False]),
            ("visibility", "mount", dict(root=True, procfs=True, id=1, limits=[{}])),
            ("visibility", "init_ns", dict(error=[])),
        )
        for key, name, value in cases:
            with self.subTest(key=key, name=name, value=value):
                self.setUp()
                def edit(f, s, i):
                    (f if key in f else s)[key][name] = value
                self.edit = edit
                snap = self.ticks(6)[5]["snapshot"]
                result = snap["maintenance"]
                self.assertEqual(result["state"], "UNKNOWN")
                self.assertTrue(result["gaps"])
                self.assertEqual(snap["comparisons"]["frequent"]["filesystem"]["available_loss"], 1)

    def test_invalid_component_preserves_activity(self):
        def edit(f, s, i):
            f.update(locks=None, visibility=[])
            s.update(inventory=False)
            s["units"][SERVICES[0]].update(ActiveState="active", MainPID=[], SubState="running")
            s["units"][RESIDENT]["MainPID"] = {}
            s["units"][TIMERS[1]]["next_epoch_ns"] = []
        self.edit = edit
        result = self.ticks(2)[1]["snapshot"]["maintenance"]
        self.assertEqual(result["state"], "ACTIVE")
        self.assertEqual(result["coverage"], "UNKNOWN")
        self.assertIn("inconsistent:" + SERVICES[0], result["gaps"])
        self.assertIn("inventory:invalid_component", result["gaps"])
        self.assertIn(TIMERS[1] + ":missing_or_stale_timer", result["gaps"])

    def test_malformed_holder_in_model(self):
        self.edit = lambda f, s, i: f["locks"][LOCKS[0]].update(holders=[None])
        ticks = self.ticks(6)
        result = ticks[5]["snapshot"]["maintenance"]
        self.assertIn("invalid_holder:" + LOCKS[0], result["gaps"])
        self.assertEqual(result["state"], "UNKNOWN")
        self.assertFalse(result["owners"] or result["positive"])
        self.assertNotIn("held_lock", ticks[5]["triggers"])

    def test_invalid_source_contract(self):
        for response in (None, (0,), (0, []), ("later", {})):
            with self.subTest(response=response), self.assertRaises(ValueError):
                Model(0, NS, lambda *args: response).tick(0, 0, "fixture")


class Classification(unittest.TestCase):
    def setUp(self):
        self.raw = dict(**raw_at(0, True)[0], **raw_at(0, True)[1])
        self.old = deepcopy(self.raw)

    def result(self):
        return maintenance(self.raw, self.old, visibility(self.raw, NS), 0)

    def test_resident(self):
        self.assertEqual(self.result()["state"], "RESIDENT_IDLE")
        self.assertEqual(self.result()["scheduled"], list(TIMERS))

    def test_holder_shapes_and_mixed_evidence(self):
        for invalid in (None, [], {}, {"pid": []}, {"pid": False}, {"pid": 2, "mode": []}):
            with self.subTest(holder=invalid):
                self.raw["locks"][LOCKS[0]]["holders"] = [
                    invalid, dict(pid=2, birth=dict(pid=2, started_ticks=2))]
                result = self.result()
                self.assertEqual(result["state"], "ACTIVE")
                self.assertEqual(result["owners"], [(LOCKS[0], 2, 2)])
                self.assertIn("invalid_holder:" + LOCKS[0], result["gaps"])

    def test_malformed_birth_never_matches(self):
        for birth in (None, [], dict(pid=True, started_ticks=1), dict(pid=1, started_ticks=True),
                      dict(pid=1, started_ticks=1, error="denied")):
            with self.subTest(birth=birth):
                self.raw["locks"][LOCKS[0]]["holders"] = [dict(pid=1, birth=birth)]
                result = self.result()
                self.assertEqual(result["state"], "ACTIVE")
                self.assertEqual(result["owners"], [(LOCKS[0], 1, "UNKNOWN")])
                self.assertIn("owner:" + LOCKS[0], result["gaps"])

    def test_direct_policy_malformed_evidence(self):
        self.raw["units"][RESIDENT]["MainPID"] = []
        self.raw["units"][TIMERS[0]] = None
        self.raw["inventory"][3] = None
        self.raw["visibility"]["mount"] = dict(error=[])
        self.old["locks"][LOCKS[0]] = None
        result = self.result()
        self.assertFalse(result["role_verified"])
        self.assertEqual(result["state"], "UNKNOWN")
        self.assertTrue({"identities", "mount", "baseline:" + LOCKS[0]} <= set(result["gaps"]))

    def test_ambiguous_resident(self):
        self.raw.pop("role")
        self.assertEqual(self.result()["state"], "UNKNOWN")
        self.raw["inventory"][3]["marker"] = "other"
        self.assertEqual(self.result()["state"], "UNKNOWN")

    def test_spoof(self):
        self.raw["inventory"][3]["ppid"] = 8
        self.assertFalse(self.result()["role_verified"])
        self.raw["inventory"][3]["ppid"] = 1
        self.raw["role"] = replace(self.raw["role"], invocation="other")
        self.assertEqual(self.result()["state"], "UNKNOWN")
        with self.assertRaises(ValueError):
            replace(self.raw["role"], invocation="unfiltered arguments")

    def test_pid_reuse(self):
        self.raw["inventory"][3]["started_ticks"] = 123
        self.raw["role"] = replace(self.raw["role"], before_ticks=123, after_ticks=123)
        self.assertEqual(self.result()["state"], "UNKNOWN")

    def test_changed_helper(self):
        self.raw["units"][RESIDENT]["ActiveEnterTimestampMonotonic"] += 1
        self.assertFalse(self.result()["role_verified"])
        self.raw["units"][RESIDENT]["MainPID"] = 5
        self.assertEqual(self.result()["state"], "UNKNOWN")

    def test_active_services(self):
        for name in SERVICES[:2]:
            self.raw["units"][name].update(ActiveState="active", SubState="running", MainPID=4)
            self.assertEqual(self.result()["state"], "ACTIVE")
            self.assertTrue(self.result()["role_verified"])
            self.assertIn(name, self.result()["positive"])
            self.assertEqual(self.result()["transaction"], "UNKNOWN")

    def test_lock_unknown_owner_and_contradiction(self):
        self.raw["locks"][LOCKS[0]]["holders"].append(dict(pid=-1))
        self.raw["units"][SERVICES[0]]["MainPID"] = 3
        self.raw["database"][DATABASE[1]] = DENIED
        result = self.result()
        self.assertEqual(result["state"], "ACTIVE")
        self.assertEqual(result["coverage"], "UNKNOWN")
        self.assertIn("owner:" + LOCKS[0], result["gaps"])
        self.assertIn("inconsistent:" + SERVICES[0], result["gaps"])
        self.assertIn(DATABASE[1] + ":denied", result["gaps"])

    def test_database_transition(self):
        self.raw["database"][DATABASE[2]]["ctime_ns"] += 1
        self.assertEqual(self.result()["positive"], ["metadata:" + DATABASE[2]])
        self.assertEqual(self.result()["state"], "ACTIVE")

    def test_timer(self):
        self.raw["units"][TIMERS[0]]["next_epoch_ns"] = 0
        self.assertEqual(self.result()["state"], "UNKNOWN")
        del self.raw["units"][TIMERS[0]]
        self.assertEqual(self.result()["state"], "UNKNOWN")

    def test_independent_visibility(self):
        self.raw["inventory"][2]["write_bytes"] = DENIED
        self.assertEqual(self.result()["state"], "RESIDENT_IDLE")
        self.raw["visibility"]["init_ns"] = DENIED
        scope = visibility(self.raw, NS)
        self.assertEqual(scope["gaps"], {"init_ns": "denied"})
        self.assertEqual(scope["counters"], 2)
        self.assertEqual(self.result()["state"], "UNKNOWN")
        self.raw["visibility"]["mount"]["limits"].append("hidepid=2")
        del self.raw["inventory"][2]
        self.assertTrue({"journal", "mount", "reference"} <= visibility(self.raw, None)["gaps"].keys())


class Accounting(unittest.TestCase):
    def setUp(self):
        self.item = Entry("nested/a", "observer", (8, 2), 8, "birth", 8, 3)
        self.a, self.b = (0, 1), (2, 3)
        self.before = raw_at(0)[0]["filesystem"]
        self.after = deepcopy(self.before)
        self.before.update(walk=Walk(self.a, (), True, "fixture"))
        self.after.update(walk=Walk(self.b, (self.item,), True, "fixture"))

    def pair(self):
        return filesystem_pair(self.before, self.after, self.a, self.b)

    def test_signed_growth(self):
        self.after["walk"] = Walk(self.b, (
            self.item, replace(self.item, category="diagnostic", inode=2, path="d"),
            replace(self.item, category="other", inode=3, path="o")), True, "fixture")
        self.after["available"] -= 4096
        result = self.pair()
        self.assertEqual(result["growth"], dict(diagnostic=4096, observer=4096, other=4096))
        self.assertEqual(result["logical"]["observer"], 3)
        self.assertEqual(result["unattributed"], -8192)

    def test_nested_alias_and_links(self):
        item = replace(self.item, links=2)
        self.after["walk"] = Walk(self.b, (item, item, replace(item, path="alias")), True, "fixture")
        self.assertEqual(self.pair()["unattributed"], -4096)
        self.after["walk"] = Walk(self.b, (item,), True, "fixture")
        self.assertEqual(self.pair()["reason"], "unresolved_links")

    def test_ownership_conflict(self):
        for other in (replace(self.item, category="other"),
                      replace(self.item, category="other", path="alias"),
                      replace(self.item, verified=False), replace(self.item, device=(8, 1)),
                      replace(self.item, blocks=None)):
            self.after["walk"] = Walk(self.b, (self.item, other), True, "fixture")
            self.assertNotIn("unattributed", self.pair())

    def test_loss_and_replacement(self):
        self.before["walk"] = Walk(self.a, (self.item,), True, "fixture")
        for entries in ((), (replace(self.item, generation="new"),),
                        (replace(self.item, inode=60),)):
            self.after["walk"] = Walk(self.b, entries, True, "fixture")
            self.assertEqual(self.pair()["reason"], "scope_replacement_or_loss")

    def test_unpaired(self):
        for walk in (None, replace(self.after["walk"], complete=False),
                     replace(self.after["walk"], bracket=self.a)):
            self.after["walk"] = walk
            result = self.pair()
            self.assertEqual(result["available_loss"], 0)
            self.assertNotIn("unattributed", result)
        self.after["identity"]["fsid"] += 1
        self.assertNotIn("available_loss", self.pair())
        self.before = None
        self.assertEqual(self.pair()["reason"], "unpaired_free")

    def test_guard_independent(self):
        self.assertEqual((storage.FLOOR, storage.STOP, storage.LAUNCH),
                         (10_000_000_000, 11_931_423_488, 13_683_266_304))
        for phase, value, expected in (("active", storage.FLOOR - 1, "breach"),
                                       ("active", storage.FLOOR, "stop"),
                                       ("active", storage.STOP, "stop"),
                                       ("active", storage.STOP + 1, "continue"),
                                       ("locked", storage.LAUNCH - 1, "refuse"),
                                       ("prelaunch", storage.LAUNCH, "launch"),
                                       ("prelaunch", 17_179_869_184, "launch"),
                                       ("teardown", storage.STOP, "monitor")):
            self.after["available"] = value
            self.pair()
            self.assertEqual(storage.decision(self.after["available"], phase), expected)


def window(origin, count):
    """Minimal synthetic v1-shaped records, never accepted by the pinned replay."""
    from types import SimpleNamespace
    import os

    files, metadata = {}, {}
    result = dict(start_ns=origin, slots=[], rep=1, condition="D")
    prior = None
    for i in range(count):
        due = origin + i * SECOND
        start = due + 100
        fast, slow = raw_at(start)
        raw = dict(**fast, **slow)
        findings = interpret(raw, prior, NS, start)
        costs = {name: timing(start, start, prior["costs"][name] if prior else None)
                 for name in raw}
        record = dict(raw=raw, epoch_ns=start, host_pid_ns=NS, source="linux",
                      observation_only=True, costs=costs, findings=findings,
                      **timing(start, start + 10, prior))
        name = f"1-D-{i:02}.json"
        files[name] = json.dumps(dict(observation=record, scheduled_ns=due,
                                      rep=1, condition="D")).encode()
        metadata[name] = SimpleNamespace(st_dev=os.makedev(8, 2), st_blocks=i+1,
                                         st_size=len(files[name]), st_nlink=1)
        result["slots"].append(dict(status="completed", index=i, scheduled_ns=due, file=name,
                                    bytes=len(files[name]), start_ns=start, end_ns=start+11,
                                    epoch_ns=start, available=fast["filesystem"]["available"],
                                    coverage=reduce_record(record)))
        prior = dict(record, gaps=findings["maintenance"]["current"]["gaps"])
    return result, files, metadata, NS, DIRECTORY


class Replay(unittest.TestCase):
    def test_invalid_nested_records_rejected_before_interpretation(self):
        for group, name, value in (("locks", LOCKS[0], dict(holders=[None])),
                                   ("units", TIMERS[0], None), ("inventory", "3", []),
                                   ("visibility", "mount", {"limits": [[]]})):
            with self.subTest(group=group):
                args = window(0, 1)
                slot = args[0]["slots"][0]
                data = json.loads(args[1][slot["file"]])
                data["observation"]["raw"][group][name] = value
                args[1][slot["file"]] = json.dumps(data).encode()
                slot["bytes"] = len(args[1][slot["file"]])
                with self.assertRaises(ValueError):
                    replay.replay_window(*args)

    def test_missing_replay_fields(self):
        args = window(0, 1)
        del args[0]["slots"][0]["scheduled_ns"]
        with self.assertRaises(ValueError):
            replay.replay_window(*args)
        args = window(0, 1)
        args[1]["1-D-00.json"] = b'{"observation":{}}'
        with self.assertRaises(ValueError):
            replay.replay_window(*args)

    def test_paired_earlier_only(self):
        rows, pairs = replay.replay_window(*window(0, 3))
        self.assertEqual([p["observer"] for p in pairs], [512, 1024])
        self.assertEqual([p["residual"] for p in pairs], [-511, -1023])
        self.assertEqual(len(rows), 3)

    def test_copied_allocation(self):
        args = window(0, 2)
        args[2]["1-D-00.json"].st_nlink = 2
        _, pairs = replay.replay_window(*args)
        self.assertEqual(pairs[0]["reason"], "allocation_metadata")
        self.assertNotIn("residual", pairs[0])

    def test_reset_and_availability(self):
        for start in (0, 12 * SECOND):
            rows, pairs = replay.replay_window(*window(start, 11))
            self.assertEqual(len(pairs), 10)
            first = rows[0]
            self.assertIsNone(first["tick"]["snapshot"]["components"]["inventory"]["value"])
            self.assertEqual(first["completed"]["comparisons"]["expensive"]["reason"], "no_baseline")
            prior = rows[10]["tick"]["snapshot"]["components"]["inventory"]
            self.assertEqual(prior["value"][3]["write_bytes"], start // SECOND)
            latest = rows[10]["completed"]["comparisons"]["expensive"]
            self.assertEqual(latest["events"][3]["delta_bytes"], 10)

    def test_broken_bindings(self):
        for change in (dict(status="missed"), dict(scheduled_ns=1), dict(available=0),
                       dict(end_ns=0), dict(coverage={})):
            args = window(0, 1)
            args[0]["slots"][0].update(change)
            with self.assertRaises(ValueError):
                replay.replay_window(*args)
        args = window(0, 1)
        args[1]["1-D-00.json"] = b"{"
        with self.assertRaises(ValueError):
            replay.replay_window(*args)

    def test_json_identity(self):
        with self.assertRaises(ValueError):
            replay.normalize({"01": dict(pid=1)})
        with self.assertRaises(ValueError):
            replay.normalize({"1": dict(pid=2)})
        with self.assertRaises(ValueError):
            replay.decode(b'{"1":{}, "1":{}}')

    def test_unsafe_seal(self):
        with TemporaryDirectory(dir=".") as temporary:
            root = Path(temporary).resolve().relative_to(Path.cwd())
            (root / "item").write_bytes(b"fixture")
            (root / "link").symlink_to("item")
            digest = hashlib.sha256(b"fixture").hexdigest()
            for name in ("item", "link", "../item", "/item"):
                data = f"{digest}  {name}\n".encode()
                (root / "SHA256SUMS").write_bytes(data)
                sha = hashlib.sha256(data).hexdigest()
                with self.assertRaisesRegex(ValueError, "manifest digest"):
                    replay.sealed(root, digest, 1)
                if name == "item":
                    self.assertEqual(replay.sealed(root, sha, 1)[0][name], b"fixture")
                    with self.assertRaises(ValueError):
                        replay.sealed(root, sha, 2)
                else:
                    with self.assertRaises(ValueError):
                        replay.sealed(root, sha, 1)


if __name__ == "__main__":
    unittest.main()
