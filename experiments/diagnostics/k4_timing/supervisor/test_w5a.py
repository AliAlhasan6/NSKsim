"""Small offline records only. No acquisition inputs or runtime."""
from io import BytesIO, StringIO
from types import SimpleNamespace as Obj
import unittest

from . import w5a as audit, w5a_recorder as bag


class Recorder(unittest.TestCase):
    def test_integer_fields(self):
        head = bag.MESSAGE.pack(3, 0, 2**60+7, 2**60+1)
        record = bag.RECORD.pack(5, len(head)+1) + head + b"x"
        self.assertEqual(list(bag.messages(record)), [(3, 2**60+7, 2**60+1, b"x")])

    def test_bad_record(self):
        for data in (b"x", bag.RECORD.pack(5, 0), bag.RECORD.pack(5, 1),
                     bag.RECORD.pack(7, 0), bag.RECORD.pack(5, 21)+bytes(21)):
            with self.subTest(data=data), self.assertRaises(ValueError):
                list(bag.messages(data))

    def test_multi_transform(self):
        def tr(n, parent="robot_4/odom", child="robot_4/base_footprint"):
            time = Obj(sec=2, nanosec=n)
            return Obj(header=Obj(frame_id=parent, stamp=time), child_frame_id=child)
        data = [tr(1, "/robot_4/odom"), tr(3), tr(5, child="base_footprint"), tr(7)]
        self.assertEqual(list(bag.transforms(Obj(transforms=data))),
                         [("tf4", 2000000003), ("tf4", 2000000007)])
        with self.assertRaises(ValueError):
            list(bag.transforms(Obj(transforms=[tr(10**9)])))

    def test_commands(self):
        self.assertFalse(bag.moving(1, -.001, .001))
        self.assertTrue(bag.moving(2, 0, -.00101))
        self.assertTrue(bag.moving(3, .00101, 0))
        with self.assertRaises(ValueError):
            bag.moving(4, float("nan"), 0)

    def test_stable_ties_and_multiplicity(self):
        a, b, c = (3, 0, 5), (1, 0, 0), (1, 0, 1)
        self.assertEqual(bag.compare([a, b, c], [b, c, a])["mismatches"], 0)
        self.assertEqual(bag.compare([a, b, c], [c, b, a])["mismatches"], 2)
        self.assertEqual(bag.compare([a, b, b], [c, a]),
                         dict(n=3, duplicates=1, missing=1, extra=2, moved=3, mismatches=3))
        d = bag.distribution([a, b, c])
        self.assertEqual((d["zero"], d["after"], d["equal"]), (1, 1, 1))
        self.assertEqual(d["log"], dict(reversals=1, ties=1))


class Correspondence(unittest.TestCase):
    def test_ambiguity(self):
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            audit.unique([(1, 2), (1, 2)])

    def test_calibration(self):
        self.assertEqual(audit.chronology(3, None), "unbounded")
        self.assertEqual([audit.chronology(i, (2, 3)) for i in range(1, 5)],
                         ["before", "overlap", "overlap", "after"])

    def test_overlap(self):
        d = audit.intervals(10, 12, 16, 15, 17, 18)
        self.assertEqual((d["ER_hi"], d["RD_lo"], d["RD_hi"]), (5, 0, 3))
        with self.assertRaises(ValueError):
            audit.intervals(10, 12, 16, 11, 17, 18)

    def test_missing_or_conflicting_receiver(self):
        header = "stage,stamp_ns,lo_ns,hi_ns,tid,batch\n"
        r, d, f = "R,1,1,2,7,1\n", "D,1,2,2,8,0\n", "F,2,0,0,9,0\n"
        for body in (r+d, r+r+f, r+"D,2,2,2,8,0\n"+f, d+r+f+"x", r+d+"F,3,1,0,9,0\n"):
            with self.subTest(body=body), self.assertRaises(ValueError):
                audit.receiver(StringIO(header+body), 9, {"7": "ZMQbg/IO/0", "8": "bridge"})

    def test_embedded_reference(self):
        line = b"9: binding file /a/libgz-transport13.so.13 [0] to /b [0]: normal symbol `zmq_poll'\n"
        refs, irregular = audit.bindings(BytesIO(b"other "+line), 9, "/b")
        self.assertEqual(irregular, [1])
        self.assertEqual(refs, {("/a/libgz-transport13.so.13", "/b", "zmq_poll")})
        with self.assertRaises(ValueError):
            audit.bindings(BytesIO(line), 8, "/b")
