"""Static checkout and temporary W2 tests. No discovery, dispatch or output reservations."""
from copy import deepcopy
from itertools import count
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments.diagnostics.k4_timing.supervisor import review_plan as w2, static_inputs as src
from experiments.diagnostics.k4_timing.supervisor.writers import Writers, _Audit
from supervise import DiagnosticRuntime, supervise
from test_writers import Offline, Tree, PIDS, fixture

RUN = "b3test_room74_k4_timing_review"
OLD = "b3test_room74_k4_timing_04"
SECRET = "must-never-reach-the-review"


class Review(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.head = src.revision()
        cls.raw, cls.digest = w2.build(RUN, cls.head)
        cls.artifact = src.decode(cls.raw)
        cls.plan = cls.artifact["plan"]

    def reject(self, raw):
        # Even if the caller reseals their changes and presents that new hash.
        with self.assertRaises(ValueError):
            w2.verify(raw, src.sha(raw), RUN, self.head)

    def changes(self, *edits):
        for edit in edits:
            with self.subTest(line=edit.__code__.co_firstlineno):
                doc = deepcopy(self.artifact)
                edit(doc["plan"])
                raw = w2.canonical(doc)
                self.assertNotEqual(raw, self.raw)
                self.reject(raw)

    def test_deterministic(self):
        self.assertEqual(w2.build(RUN, self.head), (self.raw, self.digest))
        self.assertEqual(w2.canonical(self.artifact), self.raw)
        self.assertIsNone(w2.verify(self.raw, self.digest, RUN, self.head))
        self.assertIs(self.plan["review_only"], True)
        self.assertEqual(self.plan["schema"], "nsk.k4.timing.review.v1")
        self.assertEqual(self.plan["spawn"], [0.53, -0.73])
        self.assertIsNone(self.plan["attempt"])
        self.assertEqual(self.plan["revision"], self.head)
        other, digest = w2.build(RUN + "2", self.head)
        self.assertNotEqual(self.digest, digest)
        self.reject(other)

    def test_manifest(self):
        files = self.artifact["manifest"]
        self.assertEqual(len(files), 68)
        writer = src.S / "writer_proc.py"
        self.assertEqual(files[str(writer)], src.PINS[writer])
        self.assertIn(str(src.S / "static_inputs.py"), files)
        self.assertEqual(self.plan["manifest_sha256"], src.sha(w2.canonical(files)))
        self.assertEqual(len(files), len({Path(p).absolute() for p in files}))
        for path, digest in files.items():
            self.assertEqual(src.sha(Path(path).read_bytes()), digest)
        for path in (src.BUILD / "diagnostic.json", src.P / "loader.json", src.Q / "proof/link.log",
                     src.WORLD, src.TRUTH, src.ARCHIVE, src.PACKAGES):
            self.assertIn(str(path), files)

    def test_forged_manifest(self):
        for name in (str(src.TRUTH), str(src.BUILD / "diagnostic.json")):
            doc = deepcopy(self.artifact)
            del doc["manifest"][name]
            doc["plan"]["manifest_sha256"] = src.sha(w2.canonical(doc["manifest"]))
            self.reject(w2.canonical(doc))

    def test_modified_digest(self):
        with self.assertRaisesRegex(ValueError, "review digest"):
            w2.verify(self.raw, "0" * 64, RUN, self.head)
        with self.assertRaisesRegex(ValueError, "review digest"):
            w2.verify(self.raw + b" ", self.digest, RUN, self.head)

    def test_malformed(self):
        for raw in (b"{", b'{"a":NaN}', self.raw + b"\n",
                    self.raw.replace(b'"review_only":true', b'"review_only":false,"review_only":true'),
                    b'{"a":{"x":1,"\\u0078":2}}'):
            self.reject(raw)
        self.changes(lambda p: p.pop("schema"), lambda p: p.pop("role_env"),
                     lambda p: p.update(engine_seed=False), lambda p: p.update(spawn="0,0"),
                     lambda p: p.update(revision="0" * 40), lambda p: p.update(attempt=2))

    def test_repo(self):
        with self.assertRaisesRegex(ValueError, "revision"):
            w2.build(RUN, "0" * 40)
        with patch.object(w2, "revision", side_effect=[self.head, "0" * 40]):
            with self.assertRaisesRegex(ValueError, "revision changed"):
                w2.verify(self.raw, self.digest, RUN, self.head)
        with patch.object(src, "read", return_value=b"ref: refs/heads/other\n"):
            with self.assertRaisesRegex(ValueError, "main"):
                src.revision()

    def test_ambiguous_checksums(self):
        inputs = src.Inputs()
        line = b"0" * 64 + b"  test/file\n"
        for raw in (line * 2, line.replace(b"/", b"//"), line.replace(b"/", b"/../")):
            with patch.object(inputs, "get", return_value=raw), self.assertRaises(ValueError):
                inputs.include(Path("synthetic"))

    def test_historical_and_unsafe_names(self):
        self.reject((src.P / "roles.json").read_bytes())
        for suffix in ("01", "02", "03", "04", "../x", "/tmp", "a//b", "abc\0", "", "a\n",
                       "x_evidence", "x.report.json", "x scratch", "a:b", "a$HOME", "α"):
            with self.subTest(suffix=suffix), self.assertRaises(ValueError):
                w2.build(OLD[:-2] + suffix, self.head)

    def test_no_promotion(self):
        self.changes(lambda p: p.update(review_only=False), lambda p: p.pop("review_only"),
                     lambda p: p.update(authorized=True), lambda p: p.update(review_only=1),
                     lambda p: p.update(source="linux"))
        with self.assertRaises(TypeError):
            w2.build(RUN, self.head, review_only=False)

    def test_no_dispatch(self):
        rt = DiagnosticRuntime()
        with patch("subprocess.Popen", side_effect=AssertionError), patch.object(
                rt, "dispatch", side_effect=AssertionError) as dispatch:
            raw, digest = w2.build(RUN, self.head)
            w2.verify(raw, digest, RUN, self.head)
            plan = src.decode(raw)["plan"]
            with self.assertRaisesRegex(ValueError, "plan mode"):
                Writers(rt, plan)
            with self.assertRaisesRegex(ValueError, "review-only"):
                supervise(rt, [], plan, plan["spawn"], None, None)
            dispatch.assert_not_called()
        for path in w2.destinations(src.LOGS.absolute(), RUN).values():
            self.assertFalse(os.path.lexists(path))

    def test_w1_synthetic_seam(self):
        # Move only destination roots to a disposable tree. Exercise W1 against
        # actual pinned ELF bytes, fake descriptors, identity and thread records.
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "traces").mkdir()
            with patch.object(w2, "LOGS", root):
                raw, digest = w2.build(RUN, self.head)
                w2.verify(raw, digest, RUN, self.head)
            self.reject(raw)
            plan = src.decode(raw)["plan"]
            for key in ("evidence", "trace"):
                self.assertEqual(Path(plan[key]).parent, root if key == "evidence" else root / "traces")
                Path(plan[key]).mkdir()
            transport = plan["writers"]["loader"]["shared"]["resolved"]["libgz-transport13"]
            tree = Tree(root, plan)
            tree.fingerprint = src.Inputs().elf
            rt = Offline(root)
            audit = _Audit(rt, plan, tree, count(1).__next__)
            rt.children["sim"] = rt.handle(plan["commands"]["sim"])
            self.assertEqual(audit.identify(), PIDS)
            self.assertIsNone(audit.continuity())
            self.assertEqual(audit.evidence["bindings"]["transport"], transport["path"])
            self.assertEqual(audit.evidence["source"], "synthetic")
            self.assertIs(plan["review_only"], True)

    def test_synthetic_substitution(self):
        with TemporaryDirectory() as tmp:
            fake = fixture(Path(tmp))
            self.changes(lambda p: p.update(writers=fake["writers"]))

    def test_role_contract(self):
        reference = json.loads((src.P / "roles.json").read_text().replace(OLD, RUN))
        self.assertEqual(reference, {k: self.plan[k] for k in reference})
        for key, n in (("required_publishers", 25), ("topics_before_explore", 26), ("record_topics", 28)):
            self.assertEqual(len(set(self.plan[key])), n)
        self.assertEqual(self.plan["shutdown"]["prebag_abort_sha256"],
                         src.sha((src.B / "record.log").read_bytes()))
        self.assertEqual(self.plan["storage_bytes"], dict(
            floor=10000000000, active_stop=11931423488, launch=13683266304, preferred=17179869184))

    def test_protected_fields(self):
        self.changes(lambda p: p.update(world="other.sdf"), lambda p: p.update(truth_sha256="1" * 64),
                     lambda p: p.update(spawn=[0, 0]), lambda p: p.update(robot=0),
                     lambda p: p.update(registered_window_sim_s=0), lambda p: p.update(grace_s=6),
                     lambda p: p.update(goal_timeout_wall_s=301), lambda p: p.update(sampler_sleep_ms=2),
                     lambda p: p["readiness"].update(publisher_timeout_s=1),
                     lambda p: p["shutdown"]["order"].reverse(), lambda p: p["record_topics"].pop(),
                     lambda p: p["storage_bytes"].update(launch=17179869184),
                     lambda p: p.update(scratch=p["bag"]), lambda p: p.update(trace=p["trace"] + "/../x"))

    def test_commands(self):
        self.changes(lambda p: p["commands"]["sim"].insert(4, "seed:=1"),
                     lambda p: p["commands"]["record"].append("extra"),
                     lambda p: p["commands"]["explore"].pop(),
                     lambda p: p["commands"]["sim"].__setitem__(-3, "env"),
                     lambda p: p["role_env"]["sim"].update(GZ_PARTITION="other"),
                     lambda p: p["role_env"]["sim"].update(LD_LIBRARY_PATH="/tmp"),
                     lambda p: p["role_env"]["record"].update(PREFLIGHT_TRIES="1"),
                     lambda p: p["role_env"]["explore"].update(LD_PRELOAD="x"),
                     lambda p: p["bridge_trace_env"].update(SERVICE_CONTROL="1"))

    def test_routes(self):
        args = self.plan["writers"]["bridge_after_exec"]
        self.assertEqual(args, src.decode((src.P / "corrected-04.json").read_bytes())["bridge_after_exec"])
        for changed in (args[:-1], args + ["/extra"], args[:-1] + [args[1]],
                        [args[0], args[2], args[1], *args[3:]],
                        [x.replace("[gz.msgs.LaserScan", "@gz.msgs.LaserScan") for x in args],
                        [x.replace("robot_4/pose@", "robot_5/pose@") for x in args],
                        [x.replace("Twist@", "TwistStamped@") for x in args],
                        [*args[:-1], w2.writers.CLOCK_ROUTE]):
            self.changes(lambda p: p["writers"].update(bridge_after_exec=changed))
        self.changes(lambda p: p["writer_argv"]["clock_bridge"].__setitem__(1, args[1]),
                     lambda p: p["writer_argv"]["clock_bridge"].pop())

    def test_installed_route_grammar(self):
        raw = Path("install/nsk_swarm/share/nsk_swarm/launch/swarm_sim.launch.py").read_bytes()
        for old, new in ((b"NUM_ROBOTS = 5", b"NUM_ROBOTS = 6"),
                         (b"/clock@rosgraph_msgs", b"/clock@other"),
                         (b"'ros2', 'run'", b"'ros2', 'launch'")):
            with self.subTest(old=old), self.assertRaises(ValueError):
                src.routes(raw.replace(old, new))

    def test_loader(self):
        def substitute(plan):
            data = plan["writers"]
            data["loader"]["shared"] = data["loader"]["clock"]

        self.changes(substitute, lambda p: p["writers"]["sim_exe"].update(build_id="aa"),
                     lambda p: p["writers"]["passive_pair"]["bridge"].update(sha256="0" * 64),
                     lambda p: p["writers"]["loader"]["shared"]["exe"].update(path="/tmp/other"),
                     lambda p: p["writers"]["loader"]["clock"]["resolved"].pop("probe"),
                     lambda p: p["writers"].pop("passive_pair"))

    def test_changed_authorities(self):
        original = src.read
        for target in (src.WORLD, src.TRUTH, src.P / "loader.json", src.RUBY, src.P / "inputs.sha256",
                       src.S / "writer_proc.py",
                       src.BUILD / "diagnostic.json", src.Q / "proof/link.log",
                       Path("install/nsk_swarm/share/nsk_swarm/launch/swarm_sim.launch.py")):
            def changed(path):
                return original(path) + b" " if path == target else original(path)

            with self.subTest(target=target), patch.object(src, "read", changed):
                with self.assertRaisesRegex(ValueError, "changed input"):
                    w2.verify(self.raw, self.digest, RUN, self.head)

    def test_independent_pair(self):
        original = src.read
        loader = self.plan["writers"]["loader"]["shared"]
        circular = w2.canonical(dict(passive=loader["exe"], bridge=loader["resolved"]["bridge"]))
        for failure in (FileNotFoundError, PermissionError, ValueError):
            def corrupt(path):
                if path == src.BUILD / "diagnostic.json":
                    if failure is ValueError:
                        return circular
                    raise failure
                return original(path)

            with self.subTest(failure=failure), patch.object(src, "read", corrupt):
                with self.assertRaises(failure):
                    w2.build(RUN, self.head)

    def test_mismatched_independent_build(self):
        pair = deepcopy(self.plan["writers"]["passive_pair"])
        pair["bridge"] = self.plan["writers"]["loader"]["clock"]["resolved"]["bridge"]
        with patch.object(src, "passive_pair", return_value=pair):
            with self.assertRaisesRegex(ValueError, "independent passive pair"):
                w2.build(RUN, self.head)

    def test_inherited(self):
        for key in ("LD_PRELOAD", "LD_AUDIT", "LD_DEBUG", "LD_LIBRARY_PATH", "EXPLORER", "RUN",
                    "BRIDGE_CASE", "NSK_RUN_OWNER", "IGN_PARTITION", "GZ_PARTITION", "K4_TEST_INJECT",
                    "GZ_SIM_INSTALL_PREFIX", "GZ_SIM_SYSTEM_PLUGIN_PATH", "SERVICE_CONTROL",
                    "GZ_CONFIG_PATH", "GZ_SIM_RESOURCE_PATH", "ROSBAG2_STORAGE_ID",
                    "PREFLIGHT_WAIT_S", "ROS_LOG_DIR", "BASH_ENV", "SLAM_TOOLBOX_OVERLAY"):
            with self.subTest(key=key), patch.dict(os.environ, {key: SECRET}):
                with self.assertRaisesRegex(ValueError, "inherited") as caught:
                    w2.build(RUN, self.head)
                self.assertNotIn(SECRET, str(caught.exception))
        with patch.dict(os.environ, {"TOKEN": SECRET, "UNRELATED": SECRET}):
            self.assertEqual(w2.build(RUN, self.head), (self.raw, self.digest))
            self.assertNotIn(SECRET.encode(), self.raw)

    def test_storage_drift(self):
        with patch.object(w2.storage, "STOP", 0):
            with self.assertRaisesRegex(ValueError, "storage"):
                w2.schedule("")

    def test_destinations(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "traces").mkdir()
            outputs = w2.destinations(root, RUN)
            for path in map(Path, outputs.values()):
                with self.subTest(path=path):
                    path.touch()
                    with self.assertRaisesRegex(ValueError, "occupied"):
                        w2.destinations(root, RUN)
                    path.unlink()
            (root / (RUN + "_evidence")).symlink_to(root / "absent")
            with self.assertRaisesRegex(ValueError, "occupied"):
                w2.destinations(root, RUN)
            (root / "link").symlink_to(root)
            for invalid in (root / "link", root / "link/.."):
                with self.assertRaises(ValueError):
                    w2.destinations(invalid, RUN)

    def test_loader_shadow(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "early").mkdir()
            real = root / "lib.so"
            real.touch()
            shadow = root / "early/lib.so"
            shadow.symlink_to(real)
            with self.assertRaises(ValueError):
                src.selection([shadow.parent, root], real.name, str(real))
            with self.assertRaises(ValueError):
                src.read(shadow)

    def test_elf(self):
        self.assertEqual(self.plan["writers"]["sim_exe"]["build_id"],
                         "f2fe6a48de305d95556cd3adf8bd223e822bbefb")
        for raw in (b"", src.RUBY.read_bytes()[:64], bytes(100)):
            with self.assertRaises(ValueError):
                src.build_id(raw)


if __name__ == "__main__":
    unittest.main()
