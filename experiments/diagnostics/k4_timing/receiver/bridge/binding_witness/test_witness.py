"""Real, short-lived toy children and separately named offline contract mutations."""
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

from inventory import caller, NAMES
from qualify import build, execute
from report import summarize
from verify import EVENT, HEADER, Event, assess, digest, review


class Witness(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = Path(tempfile.mkdtemp(prefix="w5c1-", dir="/tmp"))
        cls.local = build(cls.root)["local"]
        cls.row = execute(cls.root, "on", "on", cls.local)
        cls.raw = (cls.root / "on.bin").read_bytes()
        cls.output = (cls.root / "on.out").read_bytes()

    def control(self, mode):
        row = execute(self.root, mode, mode, self.local)
        raw = (self.root / (mode + ".bin")).read_bytes()
        output = (self.root / (mode + ".out")).read_bytes()
        return row, assess(row, raw, output, self.local, mode)

    def test_real_disabled(self):
        _, result = self.control("off")
        self.assertEqual((result["failures"], result["bindings"]), ([], []))

    def test_real_concurrent_and_shutdown(self):
        r = assess(self.row, self.raw, self.output, self.local, "on")
        self.assertEqual(r["failures"], [])
        self.assertEqual(len(r["bindings"]), 20)
        self.assertEqual(set(r["bindings"]), NAMES)
        self.assertEqual(r["bindings"][-2:], ["zmq_msg_close", "zmq_msg_size"])
        self.assertEqual(len({self.event(i).tid for i in range(10, 24)}), 4)

    def test_real_late_wrong_provider(self):
        row, result = self.control("wrong")
        self.assertEqual(row["status"], 0)
        self.assertEqual(result["failures"], ["provider"])
        self.assertEqual(result["bindings"][-1], "zmq_msg_size")

    def test_real_absent(self):
        self.assertIn("activation", self.control("missing")[1]["failures"])

    def test_real_reexec(self):
        _, result = self.control("repeat")
        self.assertEqual(result["generations"], 2)
        self.assertIn("generation", result["failures"])

    def test_real_overflow(self):
        _, result = self.control("overflow")
        self.assertEqual(result["lost"], 20)
        self.assertIn("capacity", result["failures"])

    def test_real_killed(self):
        row, result = self.control("kill")
        self.assertEqual(row["code"], -9)
        self.assertTrue({"native wait", "terminal", "conditional"} <= set(result["failures"]))

    def event(self, i):
        return Event(*EVENT.unpack_from(self.raw, HEADER.size + (i-1)*EVENT.size))

    def change(self, i, **fields):
        buf = bytearray(self.raw)
        EVENT.pack_into(buf, HEADER.size + (i-1)*EVENT.size, *self.event(i)._replace(**fields))
        return bytes(buf)

    def failures(self, raw, **changes):
        row = dict(self.row, journal=digest(raw))
        row.update(changes)
        return assess(row, raw, self.output, self.local, "on")["failures"]

    def test_missing_mandatory(self):
        self.assertIn("mandatory", self.failures(self.change(6, kind=0)))

    def test_missing_conditional(self):
        self.assertIn("conditional", self.failures(self.change(15, kind=0)))

    def test_wrong_caller(self):
        self.assertIn("caller", self.failures(self.change(8, source=4)))

    def test_wrong_definition(self):
        self.assertIn("definition index", self.failures(self.change(9, index=0)))

    def test_wrong_provider(self):
        self.assertIn("provider", self.failures(self.change(9, provider=4)))

    def test_alias(self):
        self.assertIn("object identity", self.failures(self.change(3, name=b"./caller.so")))

    def test_substitution(self):
        self.assertIn("object identity", self.failures(self.change(2, ino=1)))

    def test_pid(self):
        self.assertIn("pid", self.failures(self.change(10, pid=0)))

    def test_generation(self):
        self.assertIn("generation", self.failures(self.change(7, generation=2)))

    def test_resealed_contradiction_after_quorum(self):
        raw = self.change(25, name=b"zmq_poll", provider=4)
        findings = self.failures(raw)
        self.assertNotIn("digest", findings)
        self.assertTrue({"provider", "contradiction", "duplicate", "conditional"} <= set(findings))

    def test_unsupported_version(self):
        self.assertIn("symbol", self.failures(self.change(6, name=b"zmq_ctx_new@V2")))

    def test_relocation(self):
        obj = deepcopy(self.local["caller.so"])
        obj["slots"][0][1] = "R_X86_64_GLOB_DAT"
        with self.assertRaisesRegex(ValueError, "unsupported relocation"):
            caller(obj)

    def test_incomplete(self):
        self.assertIn("sequence or incomplete", self.failures(self.change(12, seq=0)))

    def test_sequence(self):
        self.assertIn("sequence or incomplete", self.failures(self.change(7, seq=6)))

    def test_lost(self):
        self.assertIn("loss or incomplete", self.failures(self.raw[:36]+b"\x01"+self.raw[37:]))

    def test_terminal(self):
        self.assertIn("terminal", self.failures(self.change(28, kind=0)))

    def test_wait_contradiction(self):
        self.assertIn("native wait", self.failures(self.raw, status=9))

    def test_modified_bytes(self):
        raw = self.change(11, flags=8)
        findings = self.failures(raw, journal=self.row["journal"])
        self.assertEqual(findings[:2], ["digest", "unsupported flags"])

    def test_schema_or_token(self):
        self.assertIn("schema or token", self.failures(b"?" + self.raw[1:]))
        self.assertIn("schema or token", self.failures(self.raw, token=""))

    def test_truncation(self):
        self.assertIn("size", self.failures(self.raw[:-1]))

    def test_wrong_thread(self):
        self.assertIn("binding phase or thread", self.failures(self.change(10, tid=self.row["pid"])))

    def test_loader_override(self):
        self.assertIn("launch", self.failures(self.raw, env=dict(self.row["env"], LD_DEBUG="all")))

    def test_detached_digest(self):
        (self.root / "receipt.json").write_bytes(b"{}")
        with self.assertRaisesRegex(ValueError, "detached parent digest"):
            review(self.root, digest(b"other"))

    def measurement(self, cpu=None, overlap=None, **usage):
        """Mutate copies only, including the corresponding local hashes."""
        raw, output = self.raw, self.output
        if cpu is not None:
            fields = output.split()
            fields[4] = str(cpu).encode()
            output = b" ".join(fields) + b"\n"
        if overlap is not None:
            header = list(HEADER.unpack_from(raw))
            header[-2] = overlap
            raw = HEADER.pack(*header) + raw[HEADER.size:]
        row = dict(self.row, output=digest(output), journal=digest(raw), **usage)
        return assess(row, raw, output, self.local, "on")

    def test_original_measurement(self):
        r = self.measurement()
        self.assertEqual(r["failures"], [])
        self.assertEqual(r["metrics"]["cpu"], int(self.output.split()[4]))
        self.assertEqual(r["metrics"]["process_cpu"],
                         round(1e9 * (self.row["user"] + self.row["system"])))

    def test_resealed_one_second_against_38339_us(self):
        r = self.measurement(1_000_000_000, user=0.036322, system=0.0020169999999999997)
        self.assertEqual(r["metrics"]["process_cpu"], 38_339_000)
        self.assertEqual(r["failures"], ["workload CPU exceeds process CPU"])

    def test_workload_below_total(self):
        for system in (0.002017, 2017 * 1e-6):
            r = self.measurement(38_338_999, user=0.036322, system=system)
            self.assertEqual(r["failures"], [])
            self.assertEqual(r["metrics"]["process_cpu"], 38_339_000)

    def test_wait_rounding_boundary(self):
        for cpu in (38_339_000, 38_340_998, 38_341_000):
            with self.subTest(cpu=cpu):
                r = self.measurement(cpu, user=0.036322, system=0.002017)
                self.assertEqual(r["failures"], [])

    def test_excess_one_ns(self):
        r = self.measurement(38_341_001, user=0.036322, system=0.002017)
        self.assertEqual(r["failures"], ["workload CPU exceeds process CPU"])

    def test_wait_cpu_can_exceed_wall(self):
        r = self.measurement(user=1.75, system=0.25, cpu=1_900_000_000)
        self.assertEqual(r["failures"], [])
        self.assertEqual(r["metrics"]["process_cpu"], 2_000_000_000)

    def test_unsupported_wait_usage(self):
        for value in (True, 1, None, "0.01", -0.01, float("nan"), float("inf"),
                      float("-inf"), 1e308, 0.0000005, 0.0000011, 2.000001):
            for key in ("user", "system"):
                with self.subTest(key=key, value=value):
                    r = self.measurement(**{key: value})
                    self.assertIn("usage", r["failures"])
                    self.assertEqual(r["metrics"], {})
        for user, system in ((0.0, 0.0), (1.75, 0.250001)):
            self.assertIn("usage", self.measurement(user=user, system=system)["failures"])

    def test_invalid_workload_cpu(self):
        for cpu in (0, -1, 1.5, "NaN", "inf", 2**64):
            with self.subTest(cpu=cpu):
                self.assertTrue(self.measurement(cpu)["failures"])

    def test_no_overlaps(self):
        self.assertEqual(self.measurement(overlap=0)["failures"], [])

    def test_positive_overlaps(self):
        self.assertEqual(self.measurement(overlap=7)["failures"], [])

    def test_last_possible_overlap(self):
        self.assertEqual(self.measurement(overlap=13)["failures"], [])

    def test_first_impossible_overlap(self):
        self.assertEqual(self.measurement(overlap=14)["failures"], ["worker overlap"])

    def test_resealed_overlap_27(self):
        self.assertEqual(self.measurement(overlap=27)["failures"], ["worker overlap"])

    def test_both_contradictions_retained(self):
        r = self.measurement(1_000_000_000, 27, user=0.036322, system=0.002017)
        self.assertEqual(r["failures"], ["workload CPU exceeds process CPU", "worker overlap"])

    def test_summary_rejects_bad_measurement_before_statistics(self):
        # The first pair must stop summary construction before any later label is read.
        for changes, reason in ((dict(cpu=1_000_000_000, user=0.038, system=0.0), "workload CPU"),
                                (dict(overlap=27), "worker overlap"),
                                (dict(user=float("inf")), "usage")):
            with self.subTest(reason=reason), self.assertRaisesRegex(ValueError, reason):
                summarize({"00-off": {"failures": []}, "00-on": self.measurement(**changes)})


if __name__ == "__main__":
    unittest.main()
