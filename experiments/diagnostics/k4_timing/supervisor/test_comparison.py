"""Only virtual registered windows and short, isolated synthetic process fixtures."""
import hashlib
import json
import os
from pathlib import Path
import signal
import tempfile
import time
import unittest
from unittest.mock import patch

from experiments.diagnostics.k4_timing.supervisor import (
    comparison as harness, comparison_output as output, comparison_stats as stats,
    comparison_workers as workers, storage)
from experiments.diagnostics.k4_timing.supervisor.calibration_output import (
    MAX_ROW, Stop, TimedRoot)
from experiments.diagnostics.k4_timing.supervisor.calibration_stats import ORDER, SECOND
from experiments.diagnostics.k4_timing.supervisor.candidate_model import GROUPS, Model
from experiments.diagnostics.k4_timing.supervisor.comparison_adapter import (
    Adapter, Collector, tiers)
from experiments.diagnostics.k4_timing.supervisor.host_sources import DATABASE, LOCKS, TIMERS
from experiments.diagnostics.k4_timing.supervisor.test_calibration import BOOT
from experiments.diagnostics.k4_timing.supervisor.test_candidate import DENIED, NS, raw_at


class Source:
    """No OS readers. Only the private fixture walk is real."""

    def __init__(self, mono, outputs, edit=lambda f, s: None):
        self.mono = self.wall = mono
        self.outputs = outputs
        self.edit = edit

    def data(self):
        fast, slow = raw_at(self.mono())
        self.edit(fast, slow)
        return fast | slow

    def visibility(self):
        return self.data()["visibility"]

    def inventory(self):
        return self.data()["inventory"]

    def units(self):
        return self.data()["units"]

    def database(self):
        return self.data()["database"]

    def locks(self):
        return self.data()["locks"]

    def devices(self, fs):
        return self.data()["devices"]

    def filesystem(self, walk):
        fs = self.data()["filesystem"]
        fs["allocated"] = (storage.allocations(self.outputs, self.outputs["fixture"].identity.st_dev)
                           if walk else dict(error="not_sampled"))
        return fs


def accounting():
    return dict(ready_cpu=[10, 0], stopped_cpu=[110, 50], reaped=True,
                waits=[dict(exit=0, cpu_ns=180)], forced=False)


class VirtualPool:
    def __init__(self, rt, directory, fixture, ns):
        self.rt, self.args = rt, (directory, fixture, ns)
        self.pending = {}
        self.readers = {}

    def open(self, names):
        for tier in names:
            self.readers[tier] = Collector(tier, *self.args, self.rt.factory)

    def dispatch(self, tier, token, walk):
        assert tier not in self.pending
        rt = self.rt
        key = (token[0], tier, (token[2]-rt.origin)//SECOND)
        rt.calls.append((key, walk))
        start = rt.t
        delay = rt.delay.get(key, 100)
        rt.key = key
        record = self.readers[tier].collect(walk)
        end = start+delay
        self.pending[tier] = [
            (start, dict(event="start", start_ns=start, tier=tier, token=token)),
            (end, dict(event="done", tier=tier, token=token, record=record,
                       begin_ns=start, end_ns=end, encoded_ns=end,
                       sent_ns=end, packet_ns=end, receipt_ns=end, size=1))]
        rt.maximum = max(rt.maximum, len(self.pending))

    def poll(self, delay):
        rt = self.rt
        rt.before()
        next_time = min([rt.t+delay] + [e[0][0] for e in self.pending.values()])
        rt.t = max(rt.t, next_time)
        result = []
        for tier, events in list(self.pending.items()):
            if events[0][0] <= rt.t:
                _, message = events.pop(0)
                rt.modify(message)
                result.append(message)
                if not events:
                    del self.pending[tier]
        return result

    def close(self):
        self.rt.closed += 1
        self.rt.waited += 180*len(self.readers)
        return {t: accounting() for t in self.readers}


class Runtime:
    t = waited = maximum = closed = 0
    interrupt = None
    space = output.PREFERRED
    boot = staticmethod(lambda: BOOT)
    before = staticmethod(lambda: None)
    modify = staticmethod(lambda message: None)
    edit = staticmethod(lambda f, s: None)

    def __init__(self):
        self.delay = {}
        self.calls = []

    def pool(self, *args):
        self.origin = self.t
        return VirtualPool(self, *args)

    def factory(self, directory, outputs):
        return Source(self.mono, outputs, self.edit)

    def mono(self):
        return self.t

    wall = mono

    def cpu(self):
        return self.t//100, self.waited

    def free(self, path):
        return self.space


class Folder(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.parent = Path(temp.name)
        self.root = self.parent / "synthetic"
        self.rt = Runtime()

    def run_fixture(self):
        self.result = harness.synthetic(self.parent, BOOT, NS, self.rt)
        if (self.root / "summary.json").exists():
            self.summary = json.loads((self.root / "summary.json").read_bytes())
        return self.result

    def create(self):
        return output.Output(self.root, self.rt.free, lambda: None)


class Registered(Folder):
    def test_schedule_and_reset(self):
        result = self.run_fixture()
        self.assertEqual(result["status"], "complete", result)
        self.assertEqual(ORDER, ("ABDC", "BCAD", "CDBA", "DACB"))
        self.assertEqual(self.rt.t, 482*SECOND)
        self.assertEqual(self.rt.closed, 18)
        windows = self.summary["windows"]
        self.assertEqual("".join(w["condition"] for w in windows), "".join(ORDER))
        for w in windows:
            self.assertEqual(w["usage"]["elapsed_ns"], 30*SECOND)
            c = w["condition"]
            self.assertEqual(set(w["workers"]), set(tiers(c)))
            for slot in w["slots"]:
                i = slot["index"]
                self.assertEqual(slot["scheduled_ns"], w["start_ns"]+i*SECOND)
                self.assertEqual("file" in slot, c in "CD")
                if c in "BD":
                    self.assertEqual("expensive" in slot["jobs"], i % 10 == 0)
                    self.assertNotIn("inventory", slot["jobs"]["frequent"]["calls"])
                    if i == 0:
                        self.assertEqual(slot["triggers"], ["initial"])
                        self.assertIsNone(slot["snapshot"]["visibility"]["listed"])
                else:
                    self.assertIn("inventory", slot["jobs"]["full"]["calls"])
                    if i == 0:
                        self.assertEqual(slot["jobs"]["full"]["view"]["reduction"]["errors"]
                                         ["process_interval.no_baseline"], 1)
        self.assertEqual(self.rt.maximum, 2)
        self.assertEqual(result["overall"]["workers_ns"]["waited_inclusive"], 27*180)
        for c, group in self.summary["pooled"].items():
            self.assertEqual(group["scheduled"], 120)
            if c in "BD":
                self.assertEqual(group["tiers"]["expensive"]["calls"]["units"], 12)
                self.assertEqual(group["tiers"]["expensive"]["unsampled"], 108)
            if c in "CD":
                self.assertEqual(group["unpaired_writes"], 4)
                self.assertEqual(group["pairs"], 116)
                self.assertEqual(group["fixture_growth"], 0)
                self.assertGreater(group["observer_growth"], 0)
                self.assertEqual(group["residual"], -group["observer_growth"])
        self.assertEqual(self.summary["paired_distributions"]["B-A"]["cpu_ns"]["n"], 4)

    def test_matched_bundles_and_manifest(self):
        result = self.run_fixture()
        digest = result["manifest_sha256"]
        self.assertEqual(output.verify(self.root, digest, "synthetic"), self.summary)
        self.assertEqual(result["logical"], sum(len(x) for x in output.files_at(self.root).values()))
        self.assertEqual(len(list(self.root.glob("slot-*"))), 240)
        for c in "CD":
            for i in (0, 1):
                bundle = json.loads((self.root / f"slot-1-{c}-{i:02}.json").read_bytes())
                records = bundle["records"]
                self.assertEqual(sum("inventory" in r["raw"] for r in records.values()),
                                 int(c == "C" or i == 0))
                self.assertEqual(sum(r["walk_ns"] is not None for r in records.values()), 1)
        with self.assertRaises(ValueError):
            output.verify(self.root, digest, "linux")
        member = self.root / "slot-1-D-01.json"
        member.write_bytes(b"corrupt")
        with self.assertRaises(ValueError):
            output.verify(self.root, digest, "synthetic")

    def test_expensive_query_timeout_and_late_completion(self):
        self.rt.delay["1-B", "expensive", 10] = 3*SECOND
        def edit(f, s):
            if self.rt.key == ("1-B", "expensive", 10):
                s["units"] = dict(error="timeout")
        self.rt.edit = edit
        self.assertEqual(self.run_fixture()["status"], "incomplete")
        slots = self.summary["windows"][1]["slots"]
        self.assertTrue(slots[10]["jobs"]["expensive"]["timeout"])
        for i in (10, 11, 12):
            self.assertEqual(slots[i]["jobs"]["frequent"]["status"], "completed")
        self.assertEqual(slots[13]["snapshot"]["components"]["units"]["state"], "unavailable")

    def test_out_of_order_writes_and_replay(self):
        self.rt.delay["1-D", "expensive", 10] = 2*SECOND
        self.assertEqual(self.run_fixture()["status"], "complete")
        window = self.summary["windows"][2]
        slots = window["slots"]
        self.assertEqual(slots[10]["pair"]["earlier"], slots[11]["file"])
        self.assertIn("reason", slots[10]["pair"])
        self.assertTrue(slots[11]["unpaired"])
        output.verify(self.root, self.result["manifest_sha256"], "synthetic")

    def test_changed_schedule_with_recomputed_seal(self):
        self.run_fixture()
        self.summary["windows"][2]["slots"][0]["snapshot"]["maintenance"]["state"] = "ACTIVE"
        (self.root / "summary.json").write_text(json.dumps(self.summary))
        files = output.files_at(self.root)
        files.pop("SHA256SUMS")
        manifest = "".join(f"{hashlib.sha256(data).hexdigest()}  {name}\n"
                           for name, data in sorted(files.items())).encode()
        (self.root / "SHA256SUMS").write_bytes(manifest)
        with self.assertRaisesRegex(ValueError, "decision mismatch"):
            output.verify(self.root, hashlib.sha256(manifest).hexdigest(), "synthetic")

    def test_worker_limit_preserves_frequent(self):
        self.rt.delay["1-B", "expensive", 0] = 8*SECOND
        self.assertIn("worker_timeout", self.run_fixture()["failures"])
        w = self.summary["windows"][-1]
        self.assertFalse(w["finished"])
        self.assertEqual(self.rt.maximum, 2)
        for slot in w["slots"][:5]:
            self.assertEqual(slot["jobs"]["frequent"]["status"], "completed")
        self.assertTrue(w["workers"]["expensive"]["reaped"])

    def test_busy_frequent_invalidates_reply(self):
        self.rt.delay["1-B", "frequent", 1] = SECOND+1
        self.assertIn("missed_slot", self.run_fixture()["failures"])
        slots = self.summary["windows"][1]["slots"]
        self.assertEqual(slots[2]["decisions"]["frequent"], "missed")
        self.assertTrue(slots[1]["jobs"]["frequent"]["invalidated"])
        self.assertEqual(slots[3]["jobs"]["frequent"]["status"], "completed")

    def test_denial_and_ambiguous_resident(self):
        def edit(f, s):
            f["visibility"]["init_ns"] = DENIED
            s["inventory"][3]["marker"] = "unattended-upgr"
        self.rt.edit = edit
        self.run_fixture()
        group = self.summary["pooled"]["B"]
        self.assertEqual(group["maintenance"]["UNKNOWN"], 120)
        self.assertEqual(group["gaps"]["init_ns.denied"], 120)
        self.assertGreater(group["gaps"]["ambiguous_marker:unattended-upgr"], 0)
        self.assertEqual(group["tiers"]["expensive"]["started"], 16)
        output.verify(self.root, self.result["manifest_sha256"], "synthetic")


class Equivalence(unittest.TestCase):
    def simulate(self, edit, delay=None):
        delay = delay or {}
        def selected(tier, due, start):
            f, s = raw_at(start)
            i = due//SECOND
            edit(i, f, s)
            return start+delay.get((tier, i), 0), f if tier == "frequent" else s
        adapter = Adapter("w", 0, NS)
        model = Model(0, NS, selected)
        pending, trace = [], []
        for i in range(30):
            now = i*SECOND
            for event in sorted(pending.copy(), key=lambda e: e[0]):
                end, job, raw = event
                if end <= now:
                    adapter.publish(job, raw, end, end)
                    pending.remove(event)
            expected = model.tick(now, now, "w")
            actual = adapter.tick(now, now)
            self.assertEqual(actual["decisions"], expected["decisions"])
            self.assertEqual(actual["triggers"], expected["triggers"])
            for tier, decision in actual["decisions"].items():
                if decision == "started":
                    job = dict(tier=tier, generation="w", scheduled_ns=now, start_ns=now)
                    end, raw = selected(tier, now, now)
                    if end == now:
                        adapter.publish(job, raw, end, end)
                    else:
                        pending.append((end, job, raw))
            snapshot = adapter.model.view(now, now)
            self.assertEqual(snapshot, expected["snapshot"], i)
            trace.append(dict(actual, snapshot=snapshot))
        return trace

    @staticmethod
    def starts(trace):
        return [i for i, t in enumerate(trace) if t["decisions"]["expensive"] == "started"]

    def test_timer_coalescing(self):
        def edit(i, f, s):
            for name in TIMERS:
                s["units"][name]["next_epoch_ns"] = 2*SECOND
        trace = self.simulate(edit)
        self.assertEqual(self.starts(trace), [0, 5, 10, 20])
        self.assertEqual(len(trace[5]["triggers"]), 2)

    def test_package_marker_change(self):
        def edit(i, f, s):
            if i >= 10:
                s["inventory"][3]["marker"] = "dpkg"
        trace = self.simulate(edit)
        self.assertEqual(self.starts(trace), [0, 10, 15, 20])
        self.assertIn("marker_appeared", trace[15]["triggers"])

    def test_scope_and_recovery_with_simultaneous_completion(self):
        def edit(i, f, s):
            if i == 1:
                f["visibility"]["init_ns"] = 999
                f["locks"][LOCKS[0]]["holders"] = [dict(pid=-1)]
        trace = self.simulate(edit, {("expensive", 0): 2*SECOND+1, ("frequent", 2): 1})
        self.assertEqual(trace[1]["snapshot"]["maintenance"]["state"], "ACTIVE")
        self.assertEqual(trace[3]["snapshot"]["components"]["inventory"]["state"], "unavailable")
        self.assertEqual(trace[5]["snapshot"]["maintenance"]["state"], "NONE_OBSERVED")

    def test_slow_first(self):
        self.simulate(lambda *args: None, {("frequent", 0): 100, ("expensive", 0): 1})

    def test_fast_first(self):
        self.simulate(lambda *args: None, {("frequent", 0): 1, ("expensive", 0): 100})

    @staticmethod
    def change_at_eight(i, f, s):
        if i >= 8:
            f["database"][DATABASE[0]]["size"] += 1

    def test_adjacent_event_and_periodic(self):
        trace = self.simulate(self.change_at_eight)
        self.assertEqual(self.starts(trace), [0, 9, 10, 20])

    def test_busy_periodic(self):
        trace = self.simulate(self.change_at_eight, {("expensive", 9): 2*SECOND})
        self.assertEqual(self.starts(trace), [0, 9, 14, 20])
        self.assertEqual(trace[10]["decisions"]["expensive"], "missed")

    def test_cooldown_actual_start_and_receipt_age(self):
        adapter = Adapter("w", 0, NS)
        adapter.tick(0, 0)
        f, s = raw_at(10)
        f["visibility"]["init_ns"] = DENIED
        for tier, raw in zip(GROUPS, (f, s)):
            job = dict(tier=tier, generation="w", scheduled_ns=0, start_ns=10)
            view = adapter.publish(job, raw, 100, 100)
        self.assertEqual(view["components"]["units"]["age_ns"], 90)
        for i in range(1, 7):
            now = i*SECOND
            row = adapter.tick(now, now)
            self.assertEqual(row["decisions"]["expensive"], "started" if i == 6 else "unsampled")
            adapter.publish(dict(tier="frequent", generation="w", scheduled_ns=now,
                                 start_ns=now), f, now, now)

    def test_wrong_window_and_stale_reply(self):
        adapter = Adapter("w2", 0, NS)
        adapter.tick(0, 0)
        for generation, due in (("w1", 0), ("w2", SECOND)):
            with self.assertRaisesRegex(Stop, "stale_reply"):
                adapter.publish(dict(generation=generation, scheduled_ns=due,
                                     tier="frequent"), {}, 0, 0)
        self.assertFalse(adapter.model.latest)


class Failure(Folder):
    def test_stale_worker_reply(self):
        def wrong(message):
            message["token"] = ["old", "full", 0]
        self.rt.modify = wrong
        self.assertIn("stale_reply", self.run_fixture()["failures"])
        self.assertEqual(self.rt.closed, 1)

    def test_synthetic_live_mixing(self):
        def wrong(message):
            if "record" in message:
                message["record"]["source"] = "linux"
        self.rt.modify = wrong
        self.assertIn("invalid_provenance", self.run_fixture()["failures"])
        with self.assertRaises(ValueError):
            harness.synthetic(self.parent, BOOT, NS, None)

    def test_host_contradiction(self):
        self.rt.edit = lambda f, s: f["visibility"].update(init_ns=999)
        self.assertIn("host_identity", self.run_fixture()["failures"])
        self.assertFalse(self.summary["windows"])

    def test_reference(self):
        for boot, ns in ((BOOT, True), ("other", NS), (BOOT, 0)):
            with self.assertRaises(ValueError):
                harness.synthetic(self.parent, boot, ns, self.rt)
        self.assertFalse(self.root.exists())

    def test_regression(self):
        def regress():
            if self.rt.t > 0:
                self.rt.t = -1
        self.rt.before = regress
        self.assertIn("clock_regression", self.run_fixture()["failures"])

    def test_deadline(self):
        self.rt.before = lambda: setattr(self.rt, "t", 875*SECOND)
        self.assertIn("elapsed_budget", self.run_fixture()["failures"])

    def test_interruption_retains_partial_window(self):
        def interrupt():
            if self.rt.t >= 5*SECOND:
                self.rt.interrupt = "SIGTERM"
        self.rt.before = interrupt
        self.assertIn("SIGTERM", self.run_fixture()["failures"])
        self.assertFalse(self.summary["windows"][0]["finished"])
        self.assertEqual(self.rt.closed, 3)
        with self.assertRaises(ValueError):
            output.verify(self.root, self.result["manifest_sha256"], "synthetic")

    def test_storage_active_stop(self):
        self.rt.before = lambda: setattr(self.rt, "space", storage.STOP)
        self.assertIn("active_space", self.run_fixture()["failures"])
        self.assertEqual(self.rt.closed, 1)

    def test_unreaped(self):
        bad = accounting()
        bad["reaped"] = False
        with patch(__name__ + ".accounting", return_value=bad):
            self.assertIn("worker_shutdown", self.run_fixture()["failures"])
        self.assertIsNone(self.summary["warmup"][0]["usage"]["cpu_ns"])
        self.assertIsNone(self.result["overall"]["cpu_ns"])

    def test_communication_failure(self):
        def disconnected(message):
            raise BrokenPipeError
        self.rt.modify = disconnected
        self.assertIn("BrokenPipeError", self.run_fixture()["failures"])
        job = self.summary["warmup"][0]["slots"][0]["jobs"]["full"]
        self.assertEqual(job["status"], "unavailable")
        self.assertEqual(self.rt.closed, 1)

    def test_malformed_component_clock(self):
        def corrupt(message):
            if "record" in message:
                message["record"]["costs"]["units"]["start_ns"] = -1
        self.rt.modify = corrupt
        self.assertIn("clock_regression", self.run_fixture()["failures"])

    def test_write_failure_still_reaps(self):
        original = output.Output.write
        def fail(out, name, data):
            if name.startswith("slot-"):
                raise OSError
            original(out, name, data)
        with patch.object(output.Output, "write", fail):
            self.assertIn("OSError", self.run_fixture()["failures"])
        self.assertEqual(self.rt.closed, 5)
        self.assertFalse(self.summary["windows"][-1]["finished"])

    def test_failure_fallback(self):
        self.rt.before = lambda: setattr(self.rt, "interrupt", "SIGINT")
        with patch.object(harness, "report", side_effect=ValueError):
            self.assertEqual(self.run_fixture()["status"], "incomplete")
        self.assertTrue((self.root / "failure.json").is_file())


class Safeguards(Folder):
    def test_entry_and_active_boundaries(self):
        self.rt.space = storage.LAUNCH-1
        with self.assertRaises(Stop):
            self.create()
        self.rt.space += 1
        out = self.create()
        self.rt.space = storage.STOP+1
        self.assertEqual(out.space(), self.rt.space)
        self.rt.space -= 1
        with self.assertRaisesRegex(Stop, "active_space"):
            out.space()
        self.rt.space = storage.FLOOR
        with self.assertRaisesRegex(Stop, "hard_floor"):
            out.space()
        out.final = True
        with self.assertRaisesRegex(Stop, "unsafe"):
            out.write("receipt.json", b"x")

    def test_fresh_contained_only(self):
        out = self.create()
        with self.assertRaises(FileExistsError):
            self.create()
        with self.assertRaises(ValueError):
            out.write("../escape", b"")
        with self.assertRaises(ValueError):
            output.Output(self.parent / "w3b-calibration-host01", self.rt.free, lambda: None)
        link = self.parent / "link"
        link.symlink_to(self.root)
        with self.assertRaises(ValueError):
            output.Output(link / "synthetic", self.rt.free, lambda: None)
        (self.root / "sub").symlink_to(self.parent)
        with self.assertRaises(ValueError):
            out.write("sub/escaped", b"")

    def test_caps_and_reserve(self):
        out = self.create()
        with self.assertRaisesRegex(Stop, "slot_budget"):
            out.write("slot-big", bytes(MAX_ROW+1))
        out.bundles = 240
        with self.assertRaisesRegex(Stop, "slot_budget"):
            out.write("slot-extra", b"x")
        out.used = output.LIMIT-output.MARGIN-output.RESERVE
        with self.assertRaisesRegex(Stop, "evidence_budget"):
            out.write("x", b"x")
        out.final = True
        out.write("summary.json", b"x")
        out.seal()
        out.used = output.LIMIT-output.MARGIN
        with self.assertRaisesRegex(Stop, "evidence_budget"):
            out.write("extra", b"x")

    def test_signed_growth(self):
        a = dict(available=1000, observer=1, fixture=10, walk_end_ns=1)
        b = dict(available=1001, observer=5, fixture=8, walk_start_ns=2)
        self.assertEqual(output.paired(a, b), dict(available_loss=-1, fixture_growth=-2,
                                                 observer_growth=4, residual=-3))
        b["fixture"] = None
        self.assertNotIn("residual", output.paired(a, b))

    def test_cpu_partition(self):
        info = accounting()
        self.assertEqual(stats.worker_costs({"full": info}), {"full": 150})
        self.assertEqual((info["startup_ns"], info["worker_ns"], info["queries_ns"],
                          info["shutdown_ns"]), (10, 100, 50, 20))
        self.assertIsNone(stats.usage(100, 1, {"expensive": None})["one_core_pct"])
        self.assertEqual(stats.usage(1000, 50, {"full": 150})["one_core_pct"], 20)
        info["ready_cpu"][0] = None
        self.assertIsNone(stats.worker_costs({"full": info})["full"])

    def test_signed_pairs_and_missing(self):
        windows = [dict(rep=1, condition=c, finished=True, slots=[],
                        usage=stats.usage(100, main, {t: 0 for t in tiers(c)}))
                   for c, main in zip("ABCD", (10, 1, 5, 20))]
        reps = stats.analysis(windows)["repetitions"]
        self.assertEqual(reps[0]["paired"]["B-A"]["cpu_ns"], -9)
        self.assertEqual(reps[0]["paired"]["D-C"]["one_core_points"], 15)
        self.assertIsNone(reps[0]["paired"]["B-A"]["frequent"]["collection_ns"]["p95"])
        self.assertEqual(reps[1]["paired"]["D-C"]["reason"], "incomplete_pair")


class IPC(Folder):
    """Short real transport tests. The worker always uses a synthetic source."""

    def pool(self, operation=None, names=("frequent", "expensive")):
        self.root.mkdir()
        def factory(directory, outputs):
            src = Source(time.monotonic_ns, outputs)
            if operation:
                src.units = operation
            return src
        pool = workers.Pool(self.root, TimedRoot(self.root, time.monotonic_ns), NS, factory)
        self.addCleanup(pool.close)
        pool.open(names)
        return pool

    def test_round_trip(self):
        pool = self.pool()
        for tier in GROUPS:
            pool.dispatch(tier, ["w", tier, 0], False)
            with self.assertRaisesRegex(Stop, "queue_overflow"):
                pool.dispatch(tier, ["w", tier, 1], False)
        messages = []
        for _ in range(4):
            messages.extend(pool.poll(SECOND))
            if not pool.busy:
                break
        self.assertEqual(len(messages), 4)
        for msg in messages:
            if msg["event"] == "done":
                self.assertEqual(msg["record"]["source"], "synthetic")
                self.assertLessEqual(msg["end_ns"], msg["sent_ns"])
                self.assertLessEqual(msg["sent_ns"], msg["receipt_ns"])
        closed = pool.close()
        self.assertTrue(all(w["reaped"] and not w["forced"] for w in closed.values()))
        self.assertTrue(all(n is not None for n in stats.worker_costs(closed).values()))

    def test_crash_and_eof(self):
        pool = self.pool(lambda: os._exit(22), ("expensive",))
        pool.dispatch("expensive", ["w", "expensive", 0], False)
        self.assertEqual(pool.poll(SECOND)[0]["event"], "start")
        with self.assertRaisesRegex(Stop, "worker_exit"):
            pool.poll(SECOND)
        closed = pool.close()["expensive"]
        self.assertTrue(closed["reaped"])
        self.assertEqual(closed["waits"][0]["exit"], 22)

    def test_frozen_round_trip_and_walk(self):
        pool = self.pool(names=("full",))
        pool.dispatch("full", ["w", "full", 0], True)
        self.assertEqual(pool.poll(SECOND)[0]["event"], "start")
        event = pool.poll(SECOND)[0]
        record = event["record"]
        harness.check_record(record, "full", "synthetic", NS, event["begin_ns"], event["end_ns"])
        self.assertIsInstance(record["walk_ns"], int)
        self.assertIn(1, record["raw"]["inventory"])
        self.assertTrue(pool.close()["full"]["reaped"])

    def test_transport_detects_corrupt_payload(self):
        pool = self.pool(names=("frequent",))
        pool.dispatch("frequent", ["w", "frequent", 0], False)
        self.assertEqual(pool.poll(SECOND)[0]["event"], "start")
        with patch.object(workers.hashlib, "sha256") as digest:
            digest.return_value.hexdigest.return_value = "wrong"
            with self.assertRaisesRegex(Stop, "corrupt_reply"):
                pool.poll(SECOND)
        self.assertTrue(pool.close()["frequent"]["reaped"])

    def test_stalled_query_with_descendant(self):
        # Apply the subreaper flag only in an isolated synthetic test process.
        pid = os.fork()
        if pid == 0:
            try:
                signal.alarm(5)
                workers.prctl(workers.PR_SET_CHILD_SUBREAPER, 1)
                def stall():
                    if not os.fork():
                        time.sleep(2)
                        os._exit(0)
                    time.sleep(2)
                pool = self.pool(stall)
                for tier in GROUPS:
                    pool.dispatch(tier, ["w", tier, 0], False)
                for _ in range(4):
                    pool.poll(100_000_000)
                    if list(pool.busy) == ["expensive"]:
                        break
                self.assertEqual(list(pool.busy), ["expensive"])
                time.sleep(.05)
                result = pool.close()["expensive"]
                self.assertTrue(result["forced"] and result["reaped"])
                self.assertEqual(len(result["waits"]), 2)
            except BaseException:
                os._exit(1)
            os._exit(0)
        self.assertEqual(os.waitpid(pid, 0)[1], 0)


if __name__ == "__main__":
    unittest.main()
