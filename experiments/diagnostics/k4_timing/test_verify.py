import tempfile
import unittest
from pathlib import Path
from verify import Calibration, NS, STREAMS, STAGES, join, r10, windows


class TraceTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)/"test"
        self.folder.mkdir()

    def fixture(self, timelines=None, stamps=(0, 50_000_000), change=None, realtime_step=0):
        timelines = timelines or {"clock": (0,10,20), "pose": (0,10,20)}
        for stream in STREAMS:
            for j, stage in enumerate(STAGES):
                rows = [(i, s, NS+i*50_000_000+timelines[stream][j]*1000)
                        for i, s in enumerate(stamps)]
                if change:
                    rows = change(stream+stage, rows)
                self.write(stream, stage, rows, realtime_step)

    def write(self, stream, stage, rows, step=0):
        p = self.folder/f"{stream}-{stage}-1.csv"
        header = [f"H,test,{stream},{stage},1","C,0,1000,10",
                  f"C,{2*NS},{2*NS+1000+step},{2*NS+10}"]
        # Arrival of disk records can be reordered without changing their sequence.
        events = [f"E,{i},{s},{t}" for i, s, t in reversed(rows)]
        p.write_text("\n".join(header+events+[f"F,{len(rows)},0,0"])+"\n")

    def test_isolate_each_stream_and_boundary(self):
        baseline = (0, 10, 20)
        for affected in STREAMS:
            other = next(k for k in STREAMS if k != affected)
            for changed in ((100,110,120), (0,110,120), (0,10,120), (40,110,180)):
                with self.subTest(stream=affected, delays=changed):
                    self.fixture({affected:changed, other:baseline})
                    report = join(self.folder)
                    self.assertFalse(report["issues"])
                    row = report["rows"][1]
                    sign = 1 if affected == "pose" else -1
                    self.assertEqual(list(row["separation_ns"].values()),
                                     [(v-b)*1000*sign for v,b in zip(changed,baseline)])
                    for k, times in ((affected, changed), (other,baseline)):
                        self.assertEqual(row["elapsed_ns"][k+"EB"],(times[1]-times[0])*1000)
                        self.assertEqual(row["elapsed_ns"][k+"BP"],(times[2]-times[1])*1000)
                    self.assertTrue(row["causal_order_ok"])

    def test_missing_duplicate_and_bad_sequence(self):
        def change(key, rows):
            if key == "clockB":
                return rows[:1]
            if key == "poseP":
                return rows+[(2,rows[-1][1],rows[-1][2]+100)]
            return rows
        self.fixture(change=change)
        row = join(self.folder)["rows"][1]
        self.assertEqual(row["missing"], ["clockB"])
        self.assertEqual(row["ambiguous"], ["poseP"])
        self.assertNotIn("P",row["separation_ns"])
        self.write("clock","E",[(0,0,1),(0,1,2)])
        with self.assertRaisesRegex(ValueError,"writer sequence"):
            join(self.folder)

    def test_run_identity_and_partial(self):
        self.fixture()
        p=self.folder/"pose-P-1.csv"
        p.rename(p.with_suffix(".csv.partial"))
        self.assertIn("pose-P: expected one writer, found 0",join(self.folder)["issues"])
        self.folder.rename(self.folder.with_name("different"))
        with self.assertRaisesRegex(ValueError,"identity mismatch"):
            join(self.folder.with_name("different"))

    def test_sim_reset_and_host_step_are_independent(self):
        for stamps,resets,step in [((0,10,0,10),1,0), ((0,10),0,3*NS), ((0,10,0),1,3*NS)]:
            self.fixture(stamps=stamps,realtime_step=step)
            report=join(self.folder)
            self.assertEqual(report["simulation_resets"],resets)
            self.assertEqual(len(report["rows"]),len(stamps))
            self.assertEqual([(r["epoch"],r["stamp_ns"]) for r in report["rows"]],
                             [(0 if i<2 else 1,s) for i,s in enumerate(stamps)])
            self.assertEqual(len(report["writers"]["clock-E"]["realtime_step_intervals"]),int(bool(step)))
            bounds = report["rows"][0]["observations"]["clockE"]["wall_bounds_ns"]
            self.assertEqual(bounds is None,bool(step))
        self.fixture(stamps=(0,10,0,10),change=lambda key,rows:rows[:2] if key=="poseB" else rows)
        report=join(self.folder)
        self.assertTrue(any("pose-B" in s for s in report["issues"]))
        self.assertTrue(all("poseB" in row["missing"] for row in report["rows"]))

    def test_calibration_bounds_and_uncovered(self):
        calibration=Calibration([(0,110,20),(NS,NS+110,NS+20)])
        low,high=calibration.wall(NS//2)
        self.assertLess(low,NS//2+100)
        self.assertGreater(high,NS//2+100)
        self.assertIsNone(calibration.wall(-1))
        self.assertIsNone(calibration.wall(2*NS))

    def test_realtime_alignment_recovers_on_both_sides_of_step(self):
        for jump in (-3*NS,3*NS):
            pairs = [(t,t+1000+(jump if t>=2*NS else 0),t+10) for t in (0,NS,2*NS,3*NS)]
            calibration=Calibration(pairs)
            self.assertEqual(len(calibration.steps),1)
            self.assertIsNone(calibration.wall(NS+NS//2))
            for t,offset in ((NS//2,1000),(2*NS+NS//2,1000+jump)):
                low,high=calibration.wall(t)
                self.assertLessEqual(low,t+offset)
                self.assertGreaterEqual(high,t+offset)

    def test_no_crossing_and_crossing_neighborhood(self):
        # A single delay followed by catch-up. Header stamps remain 50 ms apart.
        clock=[(i*10_000_000,i*10_000_000) for i in range(1201)]
        tf=[(i*50_000_000,i*50_000_000+1_000_000) for i in range(240)]
        samples=r10(tf,clock,0,12,0.2)
        self.fixture()
        report=join(self.folder)
        normal=windows(samples,clock,report)
        self.assertEqual((normal["samples"],normal["crossings"],normal["windows"]),(239,0,[]))
        causal=[]
        for i,(stamp,recv) in enumerate(tf):
            if 140 <= i <= 144:
                recv=7*NS+201_000_000+(i-140)*1_000_000
            causal.append((stamp,recv))
        arrivals=r10(causal,clock,0,12,0.2)
        # Calibrate six populated streams against the same wall interval.
        stamps = [s for s, _ in causal]
        for stream in STREAMS:
            for j, stage in enumerate(STAGES):
                rows = [(i, s, s+100+j*10+(400 if stream=="pose" and i==140 else 0))
                        for i,s in enumerate(stamps)]
                self.write(stream,stage,rows)
                path=self.folder/f"{stream}-{stage}-1.csv"
                path.write_text(path.read_text().replace("C,2000000000,2000001000,2000000010",
                                "C,13000000000,13000001000,13000000010"))
        event=windows(arrivals,clock,join(self.folder))["windows"][0]
        self.assertIn([0,7*NS],event["intersecting_trace_keys"])
        self.assertNotIn([0,0],event["intersecting_trace_keys"])
        self.assertEqual(event["ordinary"][0]["crossing_minus_ordinary_separation_ns"]["E"],400)
        self.assertEqual(event["bounds_wall_ns"],[2_201_000_000,9_201_000_000])
        self.assertTrue(event["covered_by_clock"])
        self.assertEqual(event["crossing"]["prev_newest_ns"],6_950_000_000)
        self.assertAlmostEqual(event["crossing"]["age_ms"],251)
        self.assertTrue(all(not v["over"] for v in event["ordinary"]))
        self.assertTrue(event["ordinary"])
        self.assertEqual(event["clock_bracket_ns"],clock[720:722])
        self.assertTrue(all(event["bounds_wall_ns"][0]<=v["recv_ns"]<=event["bounds_wall_ns"][1]
                            for v in event["arrivals"]))
        with self.assertRaisesRegex(ValueError,"ordered /clock"):
            r10(tf,clock+[(13*NS,0)],0,12,0.2)

if __name__ == "__main__":
    unittest.main(verbosity=2)
