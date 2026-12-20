"""Serialized W4c synthetic evidence tests. No production inputs or graph context."""
from contextlib import redirect_stdout
import fcntl
from io import BytesIO, StringIO
import json
import math
import os
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).parent))
from experiments.diagnostics.k4_timing import verify
from experiments.diagnostics.k4_timing.supervisor import (
    w4c, w4c_fixture as gen, w4c_streams as streams, w4c_window as window,
    wrapper, wrapper_files as wf, wrapper_runtime as runtime)
from experiments.diagnostics.k4_timing.supervisor.reservation_fs import RUN
from experiments.diagnostics.k4_timing.supervisor.static_inputs import decode, sha

MS, NS = gen.MS, verify.NS


class Lifecycle(unittest.TestCase):
    def setUp(self):
        self.fixture = wrapper.Fixture(self)

    def run_case(self, *faults, profile="placeholder"):
        r = self.fixture.rehearse(*faults, streams=profile)
        d = r.diagnostic
        json.dumps(d, allow_nan=False)
        self.assertEqual((d["authorization"], d["launch_eligible"], d["execution"]),
                         ("BLOCK", False, "NOT_STARTED"))
        self.assertEqual(d["policy"], "nsk.k4.admission.offline.v1a")
        self.assertEqual(set(d["checks"]), {*w4c.DOMAINS, "release", "lifecycle"})
        self.assertFalse(d["container_verified"] or d["serialization_verified"])
        self.assertEqual(d["qualified"], all(v == ["PASS"] for v in d["checks"].values()))
        return r, d

    def complete(self, profile):
        r, d = self.run_case(profile=profile)
        self.assertTrue(r.complete, r.failures)
        self.assertTrue(d["qualified"], d["checks"])
        self.assertEqual(d["operation"], self.fixture.fixture.operation)
        folder = self.fixture.paths["evidence"]
        raw = (folder/"final.json").read_bytes()
        self.assertEqual(d["final_sha256"], sha(raw))
        self.assertEqual(d["launch_sha256"], sha((folder/"launch-spent").read_bytes()))
        members = decode(raw)["data"]["members"]
        for name in gen.STREAMS:
            parent, filename = name.split("/")
            path = self.fixture.paths.get(parent, folder/parent)/filename
            self.assertEqual(sha(path.read_bytes()), members[name])
        obs = d["observations"]
        self.assertEqual(obs["window"]["counts"]["clock"]["registered"], 120001)
        self.assertGreater(obs["sequence"]["after"], 0)
        self.assertEqual(obs["threads"]["sampler"], 15)
        self.assertTrue(obs["r10"]["available"])
        self.assertEqual(obs["six_tap_joins"], obs["r10"]["samples"])
        self.assertEqual(obs["r10"]["cause"], "unassigned")
        return obs["r10"]

    def test_full_zero_crossings(self):
        obs = self.complete("ordinary")
        self.assertEqual((obs["samples"], obs["crossings"]), (24000, 0))
        self.assertAlmostEqual(obs["maximum_age_ms"], 52)

    def test_full_computed_crossing(self):
        obs = self.complete("crossing")
        self.assertEqual((obs["samples"], obs["crossings"]), (24001, 1))
        event, = obs["observed_crossings"]
        self.assertEqual((event["stamp_ns"], event["prev_newest_ns"]), (7*NS, 6950*MS))
        self.assertAlmostEqual(event["age_ms"], 207.1)
        self.assertEqual(event["taps"].keys(), set(w4c.TAPS))
        self.assertGreater(obs["recv_exposure_ns"][1], obs["recv_exposure_ns"][0])
        self.assertEqual(len(event["clock_bracket_ns"]), 2)

    def rejected_crossing(self, name, producer, domain, reason):
        # Mutate producer output before W4b hashes and indexes the streams.
        with patch.object(gen, name, producer):
            r, d = self.run_case(profile="crossing")
        self.assertTrue(r.complete, r.failures)
        self.assertFalse(d["qualified"])
        checks = d["checks"]
        self.assertEqual([k for k, v in checks.items() if v[0] == "FAIL"], [domain])
        self.assertIn(reason, checks[domain][1])
        for key in ("integrity", "window", "traces", "r10", "release"):
            self.assertEqual(checks[key], ["PASS"])
        obs = d["observations"]
        age = obs["r10"]
        self.assertTrue(age["available"])
        self.assertEqual((obs["six_tap_joins"], age["samples"], age["crossings"]), (24001, 24001, 1))
        self.assertAlmostEqual(age["maximum_age_ms"], 207.1)
        self.assertEqual(age["observed_crossings"][0]["taps"].keys(), set(w4c.TAPS))

    def changed_publication(self, topic, target, delta, reason):
        original = gen.records
        key = window.TOPICS[topic]
        hits = []

        def records(crossing, extracted):
            for chunk in original(crossing, extracted):
                if extracted:
                    k, recv, stamp, pub = struct.unpack("<5sqqq", chunk)
                    if k == key.encode().ljust(5, bytes(1)) and stamp == target:
                        chunk = struct.pack("<5sqqq", k, recv, stamp, recv+delta)
                        hits.append("extracted")
                elif chunk.startswith(topic.encode()+b","):
                    fields = chunk.split(b",")
                    if int(fields[2]) == target:
                        fields[3] = str(int(fields[1])+delta).encode()
                        chunk = b",".join(fields)
                        hits.append("decoded")
                yield chunk

        self.rejected_crossing("records", records, key+"_publication", reason)
        self.assertCountEqual(hits, ["decoded", "extracted"])

    def test_matching_pose_publication_before_emission(self):
        self.changed_publication("/model/robot_4/pose", 7*NS, -10*MS, "pose-E")

    def test_matching_clock_only_publication_after_receive(self):
        self.changed_publication("/clock", 7010*MS, 1, "after receive")

    def test_shared_final_calibrations_overlap(self):
        original = gen.trace

        def trace(name):
            t = gen.CUT + 3*MS
            for chunk in original(name):
                if name.endswith("pose-P-12.csv") and chunk.startswith(f"C,{t},".encode()):
                    chunk = f"C,{t},{t+gen.OFFSET+1500000},{t+2000000}\n".encode()
                yield chunk

        self.rejected_crossing("trace", trace, "cutoff", "P calibration must finish")

    def test_negative_sampler_state(self):
        original = gen.service

        def service(name):
            for i, chunk in enumerate(original(name)):
                if name == "samples.bin" and i == 1000:
                    chunk = chunk[:-4] + struct.pack("<i", -999)
                yield chunk

        self.rejected_crossing("service", service, "samples", "invalid sampler state -999")

    def test_placeholders_never_qualify(self):
        r, d = self.run_case()
        self.assertTrue(r.complete)
        self.assertFalse(d["qualified"])
        self.assertIsNone(d["observations"]["r10"]["crossings"])
        self.assertNotEqual(d["checks"]["integrity"], ["PASS"])

    def test_reject_historical_or_caller_input(self):
        for arg in ("b3test_room74_k4_timing_03", "linux", Path("test"), True, {"source": "synthetic"}):
            with self.assertRaisesRegex(ValueError, "synthetic streams only"):
                self.fixture.rehearse(streams=arg)
        self.assertFalse(self.fixture.marker.exists())

    def test_prebag_no_exposure(self):
        r, d = self.run_case("abort", profile="ordinary")
        self.assertFalse(r.complete or d["qualified"])
        self.assertTrue(d["observations"]["recorder"]["prebag"])
        self.assertFalse(d["observations"]["r10"]["available"])
        self.assertIsNone(d["observations"]["r10"]["crossings"])
        self.assertFalse(d["stream_bytes"])
        self.assertEqual(d["observations"]["r10"]["samples"], 0)

    def test_fallback_is_not_shutdown_proof(self):
        r, d = self.run_case("save_error", "missing")
        self.assertTrue(r.shutdown["diagnostic_only"])
        self.assertIsNone(d["observations"]["native"]["children"]["pose_bridge"]["returncode"])
        self.assertNotEqual(d["checks"]["shutdown"], ["PASS"])
        self.assertFalse(d["qualified"])

    def test_conflicting_wait_clean_leader(self):
        r, d = self.run_case("conflicting")
        self.assertEqual(r.record["leader_exit"]["sim"], 0)
        self.assertIsNone(r.teardown["native"]["pose_bridge"]["returncode"])
        self.assertNotEqual(d["checks"]["shutdown"], ["PASS"])
        self.assertFalse(d["qualified"])

    def test_wrong_parent(self):
        original = runtime.Runtime._sim
        def reparent(rt):
            original(rt)
            (rt.tree.pose/"stat").write_text(runtime.w1.stat_line(12, parent=99))
        with patch.object(runtime.Runtime, "_sim", reparent):
            r, d = self.run_case()
        self.assertEqual(r.writer["failure"]["field"], "launch parent")
        self.assertNotEqual(d["checks"]["processes"], ["PASS"])

    def test_failed_release_after_measurement(self):
        flock = fcntl.flock
        def fail(fd, flags):
            if flags == fcntl.LOCK_UN and os.path.samefile(fd, self.fixture.runner):
                raise OSError("unlock runner")
            flock(fd, flags)
        with patch.object(fcntl, "flock", fail):
            r, d = self.run_case(profile="ordinary")
        self.assertFalse(d["qualified"] or r.complete)
        self.assertEqual(d["checks"]["release"][0], "UNKNOWN")
        self.assertEqual(d["observations"]["r10"]["samples"], 24000)

    def test_extra_writer_rejected(self):
        original = wrapper.verify
        def add(rt, journal):
            original(rt, journal)
            (self.fixture.paths["trace"]/"pose-P-99.csv").write_bytes(b"unexpected")
        with patch.object(wrapper, "verify", add):
            r, d = self.run_case()
        self.assertFalse(d["qualified"])
        self.assertIn("unexpected contents trace", str(r.failures))

    def test_detached_digest_survives_local_reseal(self):
        original = wrapper.verify
        def reseal(rt, journal):
            original(rt, journal)
            files = rt.files
            name = wrapper.e.FINAL
            raw = files.read(name).replace(b'"recorded"', b'"tampered"')
            os.pwrite(files.lease.fds[name], raw, 0)
            files.hashes[name] = sha(raw)
            files.lease.pins[name] = files.lease.verify(name)
            rt.result.durable[name] = sha(raw)
        with patch.object(wrapper, "verify", reseal):
            r, d = self.run_case()
        self.assertTrue(r.complete, r.failures)
        self.assertFalse(d["qualified"])
        self.assertIn("detached final digest", d["checks"]["integrity"][1])

    def test_operation_substitution(self):
        original = wrapper.verify
        def swap(rt, journal):
            original(rt, journal)
            journal.launch["consumption"]["operation"] = "synthetic-only/another"
        with patch.object(wrapper, "verify", swap):
            _, d = self.run_case()
        self.assertFalse(d["qualified"])
        self.assertEqual(d["checks"]["custody"][0], "FAIL")

    def test_substituted_same_bytes_after_index(self):
        original = wrapper.verify
        def substitute(rt, journal):
            original(rt, journal)
            path = self.fixture.paths["trace"]/"pose-P-12.csv"
            replacement = path.with_suffix(".partial")
            replacement.write_bytes(path.read_bytes())
            replacement.chmod(0o600)
            replacement.replace(path)
        with patch.object(wrapper, "verify", substitute):
            r, d = self.run_case()
        self.assertFalse(d["qualified"])
        self.assertIn("replaced", str(r.failures))

    def test_resealed_contradictions_preserve_crossing(self):
        # Mutate producer bytes BEFORE W4b hashes and indexes them.
        service, trace = gen.service, gen.trace
        def corrupt_service(name):
            for chunk in service(name):
                yield chunk.replace(b"pending 0", b"pending 4") if name == "boundary" else chunk
        def corrupt_trace(name):
            for chunk in trace(name):
                if name.endswith("clock-B-13.csv") and chunk.startswith(b"F,"):
                    chunk = b"F,136660,0,1\n"
                yield chunk
        with patch.object(gen, "service", corrupt_service), patch.object(gen, "trace", corrupt_trace):
            r, d = self.run_case("missing", profile="crossing")
        self.assertIsNotNone(r.digest)
        self.assertFalse(d["qualified"])
        self.assertEqual(d["checks"]["integrity"], ["PASS"])
        self.assertEqual(d["checks"]["boundary"][0], "FAIL")
        self.assertEqual(d["checks"]["clock-B"][0], "FAIL")
        self.assertEqual(d["checks"]["shutdown"][0], "FAIL")
        self.assertEqual(d["observations"]["r10"]["crossings"], 1)

    def test_final_binding_contradiction(self):
        # A newly indexed provider contradicts the sealed W1 observation.
        original = wrapper.finalize
        def alter(rt, journal):
            files = rt.files
            key = wf.BINDINGS
            raw = files.read(key).replace(b"parameter_bridge", b"wrong_executable")
            os.pwrite(files.lease.fds[key], raw, 0)
            files.hashes[key] = sha(raw)
            files.lease.pins[key] = files.lease.verify(key)
            original(rt, journal)
        with patch.object(wrapper, "finalize", alter):
            r, d = self.run_case()
        self.assertTrue(r.complete, r.failures)
        self.assertEqual(d["checks"]["bindings"][0], "FAIL")


class Registered(unittest.TestCase):
    def test_missing_tolerance(self):
        with patch.object(window.health, "gate_tolerance", return_value=(None, None)):
            with self.assertRaisesRegex(ValueError, "tolerance"):
                window.tolerance()

    def test_strict_native_threshold_neighbors(self):
        gate, decl = window.tolerance()
        for start, expected in [(4, math.nextafter(gate, 0)), (0, gate), (141, math.nextafter(gate, 1))]:
            with self.subTest(age=expected):
                rows = [(start*MS, 0), ((start+50)*MS, NS)]
                clock = [(0, start*MS), (NS, (start+200)*MS)]
                arrival, = verify.r10(rows, clock, 0, 1, gate)
                h = window.health
                measured = h.rig_timeliness([(s/NS, t/NS) for s, t in rows],
                                             [(t/NS, s/NS) for t, s in clock], 0, 1)
                self.assertEqual(measured["stale"]["in"][0][1], expected)
                with redirect_stdout(StringIO()):
                    ok = h.report_rig_timeliness(4, dict(sim_lo=0, sim_hi=1), measured,
                                                 [decl], [], 20, Path("nav2_robot4.yaml"))
                self.assertEqual(arrival["over"], not ok)
                self.assertEqual(arrival["over"], expected > gate)

    def test_previous_newest_and_interpolation(self):
        tf = [(100*MS, 0), (50*MS, 20*MS), (150*MS, 50*MS)]
        clock = [(0, 100*MS), (100*MS, 400*MS)]
        event, = verify.r10(tf, clock, .15, .15, .2)
        self.assertEqual(event["prev_newest_ns"], 100*MS)
        self.assertAlmostEqual(event["now_sim_s"], .25)
        self.assertAlmostEqual(event["age_ms"], 150)

    def test_missing_prehistory_and_zero_exposure(self):
        bounds = dict(sim_lo=.05, sim_hi=.10, sim_lo_ns=50*MS, sim_hi_ns=100*MS)
        rows = dict(clock=[(0, 0), (NS, NS)], tf4=[(50*MS, 50*MS), (100*MS, 100*MS)])
        partial = window.measure(rows, bounds)
        self.assertEqual(partial["samples"], 1)
        self.assertFalse(partial["available"])
        self.assertIsNone(partial["crossings"])
        for clocks in ([], [(0, 0), (90*MS, 90*MS)]):
            empty = window.measure(dict(rows, clock=clocks), bounds)
            self.assertEqual(empty["samples"], 0)
            self.assertIsNone(empty["maximum_age_ms"])
            self.assertIsNone(empty["crossings"])

    def test_missing_command_and_clock(self):
        for cmds, clocks in [([], []), ([(1, .001, -.001)], [(0, 0)]), ([(1, .1, 0)], []),
                             ([(1, .1, 0)], [(2*NS, 0)]), ([(1, .1, 0)], [(0, 0), (2*NS, NS)])]:
            with self.assertRaises(ValueError):
                window.window(dict(cmd=cmds, clock=clocks))

    def test_grid_corruption(self):
        bounds = dict(sim_lo_ns=0, sim_hi_ns=100*MS)
        for key in ("clock", "pose", "tf4"):
            stamps = list(window.grid(bounds, key))
            for bad in (stamps[1:], stamps[:-1], stamps[:1]+stamps[2:], stamps+[stamps[-1]],
                        stamps[::-1], [0, stamps[1]+1, *stamps[2:]]):
                with self.assertRaises(ValueError):
                    window.coverage(bad, bounds, key)

    def test_exact_publication_triples(self):
        recv = 2**54 + 1
        line = f"/clock,{recv},20,{recv-1},,\n"
        raw = struct.pack("<5sqqq", b"clock", recv, 20, recv-1)
        rows = window.decode(StringIO(line), BytesIO(raw))
        self.assertEqual(rows["timestamps"]["clock"], [(recv, 20, recv-1)])
        mismatch = struct.pack("<5sqqq", b"clock", recv, 20, recv)
        with self.assertRaisesRegex(ValueError, "extraction disagreement"):
            window.decode(StringIO(line), BytesIO(mismatch))

    def test_frame_extraction_and_receive_order(self):
        frame = "/tf,100,20,90,robot_4/odom,robot_4/base_footprint\n"
        raw = struct.pack("<5sqqq", b"tf4", 100, 20, 90)
        self.assertEqual(window.decode(StringIO(frame), BytesIO(raw))["tf4"], [(100, 20)])
        for rows, data in [(frame.replace("odom", "map"), raw), (frame, raw[:-1]),
                           (frame*2, raw*2), (frame+frame.replace("100", "99"), raw*2)]:
            with self.assertRaises(ValueError):
                window.decode(StringIO(rows), BytesIO(data))


class Container(unittest.TestCase):
    def test_disposable_mcap_and_ros_cdr(self):
        try:
            from rosbags.rosbag2 import Reader, StoragePlugin, Writer
            from rosbags.typesys import Stores, get_typestore
            from rclpy.serialization import serialize_message, deserialize_message
            from rosgraph_msgs.msg import Clock
            from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
            from tf2_msgs.msg import TFMessage
        except ImportError as exc:
            self.skipTest(str(exc))
        tr = TransformStamped()
        tr.header.frame_id, tr.child_frame_id = gen.SPEC["mcap"]["frames"]
        tr.header.stamp.nanosec = 50000000
        pose, cmd, clock = PoseStamped(), Twist(), Clock()
        clock.clock = pose.header.stamp = tr.header.stamp
        cmd.linear.x = .1
        msgs = [("/clock", "rosgraph_msgs/msg/Clock", clock),
                ("/model/robot_4/pose", "geometry_msgs/msg/PoseStamped", pose),
                ("/tf", "tf2_msgs/msg/TFMessage", TFMessage(transforms=[tr])),
                (window.COMMAND, "geometry_msgs/msg/Twist", cmd)]
        store = get_typestore(Stores.ROS2_JAZZY)
        payloads = [serialize_message(msg) for _, _, msg in msgs]
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"synthetic"
            with Writer(path, version=9, storage_plugin=StoragePlugin.MCAP) as out:
                for i, (topic, typ, msg) in enumerate(msgs):
                    connection = out.add_connection(topic, typ, typestore=store)
                    out.write(connection, NS+i, payloads[i])
            self.assertEqual(len(list(path.glob("*.mcap"))), 1)
            with Reader(path) as reader:
                for i, ((conn, t, data), (topic, typ, msg)) in enumerate(zip(reader.messages(), msgs, strict=True)):
                    self.assertEqual((conn.topic, conn.msgtype, t), (topic, typ, NS+i))
                    self.assertEqual(deserialize_message(data, type(msg)), msg)
                    self.assertEqual(data, payloads[i])
                    rebuilt = bytes(store.serialize_cdr(store.deserialize_cdr(data, typ), typ))
                    self.assertEqual(deserialize_message(rebuilt, type(msg)), msg)


class Streams(unittest.TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(TemporaryDirectory()))/RUN
        self.folder.mkdir()
        self.path = self.folder/"pose-P-12.csv"
        self.header = f"H,{RUN},pose,P,12\n"
        self.cal = (f"C,1,{gen.OFFSET+1},1\nC,100,{gen.OFFSET+100},100\n")
        self.events = "E,0,50000000,20\nE,1,100000000,70\n"
        self.payload = self.header+self.cal+self.events+"F,2,0,0\n"
        self.threads = {"12": "worker", "14": "ZMQbg/IO/0", "15": "sampler"}
        self.raw = ("pid 12\ncutoff 80\npending 0\ndrained 82\njoined 85\n"
                    "R 2 2\nD 2 2\nO 0 0\nC 2 2\nS 3 3\n")
        self.boundary = self.folder/"boundary"
        self.boundary.write_text(self.raw)
        self.limits = streams.boundary(self.boundary, 12)
        self.bounds = dict(sim_lo_ns=50*MS, sim_hi_ns=100*MS, end_receive_ns=gen.OFFSET+75)

    def test_trace_header_role_and_pid(self):
        for before, after in [(RUN, RUN+"_old"), ("P,12", "P,13"), ("pose", "clock")]:
            self.path.write_text(self.payload.replace(before, after))
            with self.assertRaisesRegex(ValueError, "identity"):
                streams.writer(self.path, "pose", "P", 12)
        with self.assertRaisesRegex(ValueError, "identity"):
            streams.writer(self.path, "pose", "P", 13)

    def test_trace_loss_sequence_and_footer(self):
        for change in ["", "F,1,0,0\n", "F,2,0,1\n", "F,3,1,0\n", "F,2,0,0\nF,2,0,0\n"]:
            self.path.write_text(self.payload.replace("F,2,0,0\n", change))
            with self.assertRaises(ValueError):
                streams.writer(self.path, "pose", "P", 12)
        for before, after in [("E,1", "E,0"), ("100000000", "50000000"), (",70", ",19")]:
            self.path.write_text(self.payload.replace(before, after))
            with self.assertRaises(ValueError):
                streams.writer(self.path, "pose", "P", 12)

    def test_calibration_discontinuity_overlap_and_coverage(self):
        for end, offset in [(60, 0), (100, NS), (1, 0)]:
            last = f"C,{end},{gen.OFFSET+end+offset},{end}\n"
            self.path.write_text(self.payload.replace(self.cal, self.cal.splitlines(True)[0]+last))
            with self.assertRaises(ValueError):
                streams.writer(self.path, "pose", "P", 12)

    def test_capacity_limits(self):
        for kind in ("pose", "calibrations"):
            self.path.write_text(self.payload)
            with patch.dict(streams.CAP, {kind: 1}), self.assertRaises(ValueError):
                streams.writer(self.path, "pose", "P", 12)
        for before, after in [("C 2 2", "C 2000001 2000001"), ("S 3 3", "S 1000001 1000001"),
                              ("R 2 2", "R 131079 131079")]:
            self.boundary.write_text(self.raw.replace(before, after))
            with self.assertRaisesRegex(ValueError, "capacity"):
                streams.boundary(self.boundary, 12)

    def test_missing_writer_and_partial_receiver(self):
        with self.assertRaises(FileNotFoundError):
            streams.writer(self.path, "pose", "P", 12)
        path = self.folder/"receiver-12.csv"
        path.with_suffix(".csv.partial").write_bytes(gen.HEADER)
        with self.assertRaises(FileNotFoundError):
            streams.receiver(path, 12, self.threads, self.limits)

    def test_receiver_rows_and_footer(self):
        path = self.folder/"receiver-12.csv"
        data = (gen.HEADER.decode()+"R,1,10,14,14,1\nR,2,10,14,14,1\n"
                "D,1,12,12,12,0\nD,2,30,30,12,0\nF,4,0,0,12,0\n")
        path.write_text(data)
        self.assertEqual(streams.receiver(path, 12, self.threads, self.limits)[1]["largest_batch"], 2)
        for before, after in [("F,4,0,0,12,0\n", ""), ("F,4,0", "F,4,1"), ("0,12,0\nF", "0,12,1\nF"),
                              (",0,0,12,0", ",0,0,13,0"), ("14,1\nR", "14,3\nR"),
                              ("R,2,10", "R,2,11"), ("30,30", "30,31"),
                              ("14,14,1", "14,15,1"), ("D,2", "D,1")]:
            with self.subTest(before=before):
                path.write_text(data.replace(before, after))
                with self.assertRaises(ValueError):
                    streams.receiver(path, 12, self.threads, self.limits)

    def test_boundary_order_and_loss(self):
        for before, after in [("pid 12", "pid 11"), ("cutoff 80", "cutoff 83"), ("pending 0", "pending 4"),
                              ("joined 85", "joined 81"), ("C 2 2", "C 2 1"), ("O 0 0", "O -1 -1")]:
            self.boundary.write_text(self.raw.replace(before, after))
            with self.assertRaises(ValueError):
                streams.boundary(self.boundary, 12)

    def test_service_topics_and_sampler_identity(self):
        path = self.folder/"footer"
        raw = ("pid 12\ncallbacks 2 2 0\nsamples 3 0\nsampler 15 1000\n"
               + "".join("topic "+s+"\n" for s in gen.SPEC["service_topics"]))
        for before, after in [("15 1000", "12 1000"), ("15 1000", "15 0"), ("samples 3 0", "samples 3 1"),
                              ("callbacks 2 2", "callbacks 2 1"), ("/robot_4/pose", "/robot_3/pose")]:
            path.write_text(raw.replace(before, after))
            with self.assertRaises(ValueError):
                streams.footer(path, 12, self.threads, self.limits, dict(reader=12, io=14))

    def test_callback_sequence_topic_and_thread(self):
        path = self.folder/"callbacks.bin"
        first = struct.pack("<5qii", 1, 20, 25, 1, 2, 12, gen.K4)
        for row in [(), (2, 26, 30, 2, 3, 12, 0), (1, 26, 30, 2, 3, 12, gen.K4),
                    (2, 24, 30, 2, 3, 12, gen.K4), (2, 26, 30, 2, 3, 14, gen.K4)]:
            path.write_bytes(first+(struct.pack("<5qii", *row) if row else b""))
            with self.assertRaises(ValueError):
                streams.callbacks(path, 12, self.limits)

    def sample_states(self, states):
        path = self.folder/"samples.bin"
        starts = range(MS, (1+11*len(states))*MS, 11*MS)
        limits = dict(self.limits, drained=NS, counts={"S": len(states)})
        path.write_bytes(b"".join(struct.pack("<5qii", t, t+1000, i, i, i, 12, state)
                                  for i, (t, state) in enumerate(zip(starts, states, strict=True))))
        with patch.object(streams, "SAMPLES", starts):
            return streams.samples(path, 12, limits)

    def test_represented_linux_task_states(self):
        self.assertEqual(self.sample_states(b"RSDTtXZPI")["median_gap_ns"], 11*MS)

    def test_invalid_task_state_encodings(self):
        for state in (-999, -1, 0, 10, 32, ord("?"), ord("s"), 128, 255, 256+ord("S"), 2**31-1):
            with self.subTest(state=state), self.assertRaisesRegex(ValueError, "invalid sampler state"):
                self.sample_states([ord("S"), state, ord("R")])

    def test_missing_interior_sample_with_consistent_counts(self):
        path = self.folder/"samples.bin"
        starts = range(MS, 70*MS, 11*MS)
        limits = dict(self.limits, drained=NS, counts={"S": len(starts)-1})
        path.write_bytes(b"".join(struct.pack("<5qii", t, t+1000, i, i, i, 12, 83)
                                  for i, t in enumerate(starts) if i != 3))
        with patch.object(streams, "SAMPLES", starts), self.assertRaisesRegex(ValueError, "grid"):
            streams.samples(path, 12, limits)

    def test_sampler_sequence_thread_and_length(self):
        path = self.folder/"samples.bin"
        limits = dict(self.limits, drained=NS)
        for step, tid, last, n in [(MS, 12, 2, 3), (11*MS, 12, 0, 3), (11*MS, 14, 2, 3), (11*MS, 12, 2, 2)]:
            path.write_bytes(b"".join(struct.pack("<5qii", i*step+1, i*step+2, i if i<2 else last,
                                                  i, i, tid, 83) for i in range(n)))
            with self.assertRaises(ValueError):
                streams.samples(path, 12, limits)

    def writers(self):
        writers = {}
        for role, keys in gen.SPEC["trace_writers"].items():
            for key in keys:
                stream, stage = key.split("-")
                pid = runtime.w1.PIDS[role]
                path = self.folder/f"{key}-{pid}.csv"
                path.write_text(self.payload.replace(self.header, f"H,{RUN},{stream},{stage},{pid}\n"))
                writers[key] = streams.writer(path, stream, stage, pid)
        return writers

    def test_publication_calibration_boundaries(self):
        writers = self.writers()
        for key in ("clock", "pose"):
            for stage, t in zip("EBP", (20, 40, 60)):
                writers[key+"-"+stage].events = [(0, 50*MS, t)]
            p = writers[key+"-P"]
            low, high = p.cal.wall(60)
            self.assertLess(low, high)
            for pub in (low-1, low, high-1, high):
                with self.subTest(key=key, pub=pub), self.assertRaisesRegex(ValueError, key+"-P"):
                    streams.publication(key, {key: [(high+10, 50*MS, pub)]}, writers)
            valid = {key: [(high+1, 50*MS, high+1)]}
            streams.publication(key, valid, writers)
            p.events = [(0, 50*MS, 101)]
            with self.assertRaisesRegex(ValueError, key+"-P"):
                streams.publication(key, valid, writers)

    def test_downstream_tf_and_untraced_command_publications(self):
        pose = self.writers()["pose-P"]
        pose.events = pose.events[:1]
        pub = gen.OFFSET+30
        rows = dict(pose=[(pub+5, 50*MS, pub)], tf4=[(pub+7, 50*MS, pub+1)])
        # TF publication may precede the recorder's receipt of pose.
        streams.publication("tf4", rows, {"pose-P": pose})
        for key, t in [(50*MS, pub-1), (50*MS, pub), (51*MS, pub+1)]:
            with self.assertRaisesRegex(ValueError, "matching pose"):
                streams.publication("tf4", dict(rows, tf4=[(pub+7, key, t)]), {"pose-P": pose})
        streams.publication("cmd", {"cmd": [(50, 0, 50)]}, {})
        for t in (-1, 0, 51):
            with self.assertRaisesRegex(ValueError, "publication"):
                streams.publication("cmd", {"cmd": [(50, 0, t)]}, {})

    def test_join_equivalence_and_causal_order(self):
        # Include every required clock-only stamp for the short test window.
        writers = self.writers()
        for stage in "EBP":
            w = writers["clock-"+stage]
            w.events = [(i, s, 20+10*i) for i, s in enumerate(range(50*MS, 101*MS, 10*MS))]
            pid = 11 if stage == "E" else 13
            path = self.folder/f"clock-{stage}-{pid}.csv"
            lines = "".join(f"E,{i},{s},{t}\n" for i,s,t in w.events)
            path.write_text(path.read_text().replace(self.events, lines).replace("F,2", "F,6"))
        prior = verify.join(self.folder)
        self.assertFalse(prior["issues"])
        self.assertTrue(all(not r["missing"] and not r["ambiguous"] and r["causal_order_ok"]
                            for r in prior["rows"]))
        rows = {k: [(gen.OFFSET+t+5, s) for _, s, t in writers[k+"-P"].events] for k in verify.STREAMS}
        rows["tf4"] = rows["pose"]

        def join():
            return streams.joined(writers, rows, self.bounds, {k: {} for k in writers})
        self.assertEqual(join(), prior["exact_pose_keys"])
        writers["clock-B"].events[1] = (1, 60*MS, 29)
        with self.assertRaisesRegex(ValueError, "causal"):
            join()
        writers["clock-B"].events.pop(1)
        with self.assertRaisesRegex(ValueError, "gap"):
            join()

    def test_shared_final_bracket_order(self):
        writers = self.writers()

        def proof(start, end, b_start, first=1):
            for key, x, y in (("pose-P", start, end), ("pose-B", b_start, b_start+1)):
                writers[key].cal = verify.Calibration([(first, gen.OFFSET+first, first),
                                                       (x, gen.OFFSET+x, y)])
            return streams.cutoff(writers, self.limits, self.bounds)

        for end in (95, 100):
            self.assertEqual(proof(85, end, 100)["shared_brackets_ns"], [[85, end], [100, 101]])
        for args, reason in [((95, 101, 100), "must finish"), ((100, 101, 95), "must finish"),
                             ((84, 90, 100), "premature"), ((95, 94, 100), "invalid calibration"),
                             ((95, 96, 100, 81), "cutoff not proven")]:
            with self.subTest(args=args), self.assertRaisesRegex(ValueError, reason):
                proof(*args)

    def test_cutoff_proof_and_shared_final_calibration(self):
        writers = self.writers()
        streams.cutoff(writers, self.limits, self.bounds)
        for limits, bounds in [(dict(self.limits, cutoff=70), self.bounds),
                               (dict(self.limits, joined=101), self.bounds),
                               (self.limits, dict(self.bounds, end_receive_ns=gen.OFFSET+79))]:
            with self.assertRaises(ValueError):
                streams.cutoff(writers, limits, bounds)

    def test_callback_join_and_sampler_coverage(self):
        writers = self.writers()
        calls = [(50*MS, 20, 21), (100*MS, 70, 71)]
        rx = {s: [(stamp, t, t) for stamp,t,_ in calls] for s in "RD"}
        for start, end in [(21, 72), (19, 70)]:
            with self.assertRaisesRegex(ValueError, "coverage"):
                streams.sequence(rx, calls, dict(first=start, last=end), writers, self.limits, self.bounds)
        rx["D"][0] = (50*MS, 22, 22)
        with self.assertRaisesRegex(ValueError, "order"):
            streams.sequence(rx, calls, dict(first=19, last=72), writers, self.limits, self.bounds)


if __name__ == "__main__":
    unittest.main()
