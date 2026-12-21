"""Offline characterization only. Known parser blind spots are evidence, not acceptance rules."""
from io import BytesIO
from pathlib import Path
import tempfile
import unittest

from . import admission, comparison_output, static_inputs as pins
from .admission_host import Window
from .test_admission_history import DIGEST, publications
from . import w5a, writer_proc as w1, writers


class Bindings(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.lib = Path(tmp.name).resolve() / "libgz-transport13.so.13"
        self.lib.touch()
        self.exe = str(self.lib.parent / "parameter_bridge")
        self.base = b"".join(self.line(symbol) for symbol in sorted(w1.REQUIRED))
        self.prefix = self.line("read", source="other", target="libc").rstrip()

    def line(self, symbol, pid=7, source=None, target=None):
        return (f"  {pid}: binding file {source or self.lib} [0] to {target or self.exe} "
                f"[0]: normal symbol `{symbol}'\n").encode()

    def parse(self, extra):
        return w1.bindings(BytesIO(self.base+extra), 7, self.lib, self.exe)

    def test_complete_and_duplicate(self):
        good = self.line("zmq_getsockopt")
        self.assertEqual(self.parse(good+good), sorted(w1.REQUIRED | {"zmq_getsockopt"}))
        self.assertEqual(self.parse(self.line("zmq_poll")), sorted(w1.REQUIRED))

    def test_missing_required(self):
        with self.assertRaisesRegex(w1.Difference, "missing ZeroMQ"):
            w1.bindings(BytesIO(self.line("zmq_poll")), 7, self.lib, self.exe)

    def test_visible_contradictions(self):
        other = self.lib.with_suffix(".14")
        other.touch()
        for change in (dict(pid=8), dict(target="other"), dict(source=other)):
            with self.subTest(change=change), self.assertRaises(w1.Difference):
                self.parse(self.line("zmq_poll", **change))

    def test_interleaving_relevant_first(self):
        mixed = self.line("zmq_poll").rstrip()+self.line("zmq_send")
        with self.assertRaisesRegex(w1.Difference, "Transport binding"):
            self.parse(mixed)
        refs, irregular = w5a.bindings([mixed], 7, self.exe)
        self.assertEqual(len(refs), 2)
        self.assertEqual(irregular, [1, 1])

    def test_hidden_contradictions(self):
        for change in (dict(pid=8), dict(target="other")):
            mixed = self.prefix+self.line("zmq_poll", **change)
            with self.subTest(change=change):
                with self.assertRaisesRegex(w1.Difference, "Transport binding"):
                    self.parse(mixed)
                with self.assertRaisesRegex(ValueError, "binding owner/provider"):
                    w5a.bindings([mixed], 7, self.exe)

    def test_unrelated_prefix_without_first_binding(self):
        with self.assertRaisesRegex(w1.Difference, "Transport binding"):
            self.parse(b"noise "+self.line("zmq_poll"))

    def test_hidden_required_symbol_does_not_count(self):
        mixed = self.prefix+self.line("zmq_poll")
        rest = b"".join(self.line(sym) for sym in sorted(w1.REQUIRED - {"zmq_poll"}))
        with self.assertRaisesRegex(w1.Difference, "Transport binding"):
            w1.bindings(BytesIO(rest+mixed), 7, self.lib, self.exe)

    def test_partial_and_unterminated(self):
        line = self.line("zmq_poll")
        with self.assertRaisesRegex(w1.Difference, "Transport binding"):
            self.parse(line[:-2])
        for fragment in (line.split(b"zmq_")[0], line[:-1]):
            with self.assertRaisesRegex(w1.Difference, "Transport binding"):
                self.parse(fragment)
        self.assertEqual(w5a.bindings([line[:-2]], 7, self.exe), (set(), []))

    def test_sealed_mixed_line(self):
        inputs = pins.Inputs()
        gate = pins.decode(inputs.get(pins.A / "receiver-gate.json"))
        pid = gate["pid"]
        exe = gate["objects"]["parameter_bridge"]["path"]
        raw = inputs.get(pins.A / f"bindings.{pid}")
        refs, irregular = w5a.bindings(BytesIO(raw), pid, exe)
        self.assertEqual(irregular, [58130])
        self.assertTrue(set(map(tuple, gate["transport_bindings"])) <= refs)
        self.assertEqual(len(refs), 15)
        self.assertEqual({r[2] for r in refs-set(map(tuple, gate["transport_bindings"]))},
                         {"zmq_msg_init_data", "zmq_msg_send"})
        mixed = next(line for i, line in enumerate(BytesIO(raw), 1) if i == 58130)
        self.assertIn(b"symbol `read'", mixed)
        self.assertIn(b"symbol `zmq_getsockopt'", mixed)
        self.assertTrue(mixed.endswith(b" [GLIBC_2.2.5]\n"))
        with self.assertRaisesRegex(w1.Difference, "Transport binding"):
            self.parse(mixed)
        # Relocate only the Transport filename to avoid resolving any installed objects.
        source, = {r[0] for r in refs}
        relocated = raw.replace(source.encode(), bytes(self.lib))
        stream = BytesIO(relocated)
        with self.assertRaisesRegex(w1.Difference, "Transport binding"):
            w1.bindings(stream, pid, self.lib, exe)
        self.assertEqual(relocated.count(b"\n", 0, stream.tell()), 58130)


class Historical(unittest.TestCase):
    def test_static_references_and_saved_mappings(self):
        inputs = pins.Inputs()
        loader = pins.decode(inputs.get(pins.P / "loader.json"))
        gate = pins.decode(inputs.get(pins.B / "live-gate.json"))
        shared = loader["shared"]
        pair = pins.decode(inputs.get(pins.BUILD / "diagnostic.json"))
        self.assertEqual(pair["passive"], shared["exe"])
        self.assertEqual(pair["bridge"], shared["resolved"]["bridge"])
        common = {k: shared["resolved"][k] for k in writers.COMMON}
        for role, key in (("sim", None), ("pose_bridge", "shared"), ("clock_bridge", "clock")):
            expected = (loader["server_plugin_check"] if key is None else
                        dict(loader[key]["resolved"], parameter_bridge=loader[key]["exe"]))
            saved = gate["roles"][role]["objects"]
            self.assertEqual(saved.keys(), expected.keys())
            raw = inputs.get(pins.B / f"{role}.maps.txt").decode()
            stems = {writers.stem(o["path"]) for o in (common | expected).values()}
            maps = w1.mappings(raw, stems | {"libpython3.12"})
            for name, obj in (common | expected).items():
                actual = saved.get(name, gate["roles"]["pose_bridge"]["objects"].get(name))
                self.assertEqual({k: actual[k] for k in obj}, obj)
                dev = [int(x, 16) for x in actual["device"].split(":")]
                self.assertEqual(maps[writers.stem(obj["path"])],
                                 {(obj["path"], *dev, int(actual["inode"]))})
            self.assertEqual("libpython3.12" in maps, role == "sim")
        self.assertTrue(w1.REQUIRED <= set(gate["bindings"]))

    def test_archived_inventory(self):
        inputs = pins.Inputs()
        tsv = inputs.get(pins.PACKAGES)
        names = [line.split("\t")[0].removesuffix(":amd64") for line in tsv.decode().splitlines()]
        holds = inputs.get(pins.B / "holds.txt").decode().splitlines()
        self.assertEqual(len(set(names)), 523)
        self.assertCountEqual(names, [n.removesuffix(":amd64") for n in holds])
        self.assertIn(pins.sha(tsv).encode(), inputs.get(pins.P / "host-before.log"))
        self.assertFalse(any(n.startswith("libpython") for n in names))

    def test_exact_d_gaps(self):
        summary = comparison_output.verify(comparison_output.HOST, DIGEST, "linux")
        results = {}
        for w in summary["windows"]:
            if w["condition"] != "D":
                continue
            events = publications(w)
            last = events[-1]
            binding = admission.Binding(None, None, (None,)*5, None, None, summary["boot"],
                                        summary["host_pid_ns"], w["start_ns"], w["end_ns"],
                                        w["generation"], "historical")
            stream = Window(binding, w["start_ns"], events, last.at_ns, last.epoch_ns, None)
            result = admission.assess(binding, admission.Review(None, None),
                                      admission.Snapshot(binding, last.at_ns, None), stream)
            self.assertEqual((result["technical"], result["operation_binding"], result["authorization"],
                              result["launch_eligible"], result["execution"]),
                             ("UNKNOWN", "UNKNOWN", "BLOCK", False, "NOT_STARTED"))
            self.assertFalse(result["blockers"])
            rows = result["rows"]
            self.assertEqual(sum(r["required"] and r["state"] == "PASS" for r in rows.values()), 30)
            self.assertEqual(rows["storage.allocations"]["detail"]["reason"], "incomplete_walk")
            self.assertEqual(rows["maintenance.coverage"]["detail"],
                             ["init_ns", "unverified_resident", "ambiguous_marker:unattended-upgr"])
            for name in ("storage.available", "host.counter_coverage", "apt-daily.timer.horizon",
                         "apt-daily-upgrade.timer.horizon"):
                print(w["generation"], name, rows[name]["detail"])
            fixed = {k for k in result["missing"] if not k.startswith("writer.counter.")}
            self.assertEqual(len(fixed), 62)
            if results:
                self.assertEqual(fixed, results["1-D"])
            results[w["generation"]] = fixed
            counters = sorted(set(result["missing"])-fixed)
            print(w["generation"], "mandatory UNKNOWN", len(result["missing"]), counters)
            self.assertEqual(len(counters), {"1-D": 11, "2-D": 6, "3-D": 9, "4-D": 10}[w["generation"]])
        self.assertEqual(set(results), {"1-D", "2-D", "3-D", "4-D"})
        print("common mandatory UNKNOWN", sorted(results["1-D"]))


if __name__ == "__main__":
    unittest.main()
