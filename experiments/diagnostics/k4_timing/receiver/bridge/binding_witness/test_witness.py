"""Real, short-lived toy children and separately named offline contract mutations."""
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

from inventory import caller, NAMES
from qualify import build, execute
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


if __name__ == "__main__":
    unittest.main()
