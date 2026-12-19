"""Read-only, detached W3b.4b audit. Only D has candidate raw publications."""
from collections import Counter
import unittest

from experiments.diagnostics.k4_timing.supervisor import admission as a, comparison_output as c
from experiments.diagnostics.k4_timing.supervisor.admission_host import Reply, Wake, Window
from experiments.diagnostics.k4_timing.supervisor.candidate_replay import decode, normalize

DIGEST = "f441362818d4e31801e1dd559c3aa80839461ff081f6ed2a883981a80d04ce35"


def publications(window):
    """Use only the stationary checkout just verified by the accepted verifier."""
    events = {}
    for slot in window["slots"]:
        events[slot["sequence"]] = Wake(slot["wake_ns"], slot["epoch_ns"])
        records = decode((c.HOST / slot["file"]).read_bytes())["records"]
        for tier, job in slot["jobs"].items():
            raw = records[tier]["raw"]
            if "inventory" in raw:
                raw["inventory"] = normalize(raw["inventory"])
            events[job["sequence"]] = Reply(
                job["generation"], tier, job["scheduled_ns"], job["start_ns"],
                job["receipt_ns"], job["receipt_epoch_ns"], raw)
    return tuple(events[i] for i in range(1, len(events)+1))


@unittest.skipUnless(c.HOST.exists(), "local sealed comparison unavailable")
class Historical(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.summary = c.verify(c.HOST, DIGEST, "linux")

    def test_primary_views(self):
        windows = self.summary["windows"]
        self.assertEqual(sum(len(w["slots"]) for w in windows), 480)
        workers = [worker for w in windows + self.summary["warmup"]
                   for worker in w["workers"].values()]
        self.assertEqual(len(workers), 27)
        self.assertTrue(all(w["reaped"] and not w["forced"] and
                            [row["exit"] for row in w["waits"]] == [0] for w in workers))
        for w in windows:
            for slot in w["slots"]:
                self.assertNotIn("missed", slot["decisions"].values())
                for job in slot["jobs"].values():
                    self.assertFalse(job.get("invalidated") or job["timeout"])
        self.assertEqual(windows[1]["condition"], "B")
        self.assertEqual(windows[1]["free_start"] - windows[1]["free_end"], 9076736)
        self.assertNotIn("pair", windows[1]["slots"][1])
        for condition in "BD":
            slots = [slot for w in windows if w["condition"] == condition for slot in w["slots"]]
            views = [slot["jobs"]["frequent"]["view"] for slot in slots]
            self.assertEqual(Counter(v["maintenance"]["state"] for v in views), {"UNKNOWN": 120})
            self.assertEqual(sum("unverified_resident" in v["maintenance"]["gaps"]
                                 for v in views), 116)
            self.assertEqual(sum(v["visibility"]["listed"] is None for v in views), 4)
            self.assertTrue(all(v["visibility"]["gaps"]["init_ns"] == "denied"
                                and v["visibility"]["counter_coverage"] == "UNKNOWN"
                                and v["visibility"]["observer"] == self.summary["host_pid_ns"]
                                for v in views))
            self.assertTrue(all(s["jobs"]["expensive"]["role_proof"] == "unavailable_no_binding"
                                for s in slots if "expensive" in s["jobs"]))

    def test_final_d_publications(self):
        for w in self.summary["windows"]:
            if w["condition"] != "D":
                continue
            with self.subTest(generation=w["generation"]):
                # No operation, plan, independent writer review or diagnostic endpoints.
                events = publications(w)
                last = events[-1]
                b = a.Binding(None, None, (None,)*5, None, None, self.summary["boot"],
                              self.summary["host_pid_ns"], w["start_ns"], w["end_ns"],
                              w["generation"], "historical")
                s = a.Snapshot(b, last.at_ns, None)
                stream = Window(b, w["start_ns"], events, last.at_ns, last.epoch_ns, None)
                result = a.assess(b, a.Review(None, None), s, stream)
                self.assertEqual(result["technical"], "UNKNOWN")
                self.assertEqual(result["operation_binding"], "UNKNOWN")
                self.assertFalse(result["launch_eligible"])
                for key in ("maintenance", "host.init_ns", "writers.review",
                            "storage.allocations", "review.reconstruction"):
                    self.assertIn(key, result["missing"])
                rows = result["rows"]
                for check in ("pending", "wall_clock"):
                    self.assertEqual(rows[check], dict(state="PASS", required=True, detail=[]))
                self.assertEqual(rows["host.observer_ns"]["state"], "PASS")
                self.assertEqual(rows["host.counter_coverage"]["state"], "UNKNOWN")
                self.assertEqual(rows["host.init_ns"]["detail"], "denied")
                self.assertIn("unverified_resident", rows["maintenance"]["detail"]["gaps"])
                self.assertEqual(rows["continuity"]["state"], "PASS")
                self.assertEqual(rows["storage.prelaunch"]["state"], "PASS")


if __name__ == "__main__":
    unittest.main()
