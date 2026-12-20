"""Fixed, read-only Acquisition 03 MCAP audit. Run from the repository root."""
from collections import Counter
from hashlib import file_digest, sha256
from itertools import pairwise, zip_longest
import math
from pathlib import Path
import struct

import numpy as np
from rosbags.rosbag2.storage_mcap import McapReader
from rosbags.typesys import Stores, get_typestore
import yaml

from . import w4c_window as window

RUN = "b3test_room74_k4_timing_03"
BASE = Path("experiments/logs/b3test")
BAG = BASE / RUN
EVIDENCE = BASE / (RUN + "_evidence")
TRACE = BASE / "traces" / RUN
MCAP = BAG / (RUN + "_0.mcap")
SEALS = {
    "SHA256SUMS": "c31d52009f3c426292e794d8a7da55c299e5a2a337d4e98ae216cb9210acc67d",
    "inputs.sha256": "9f2de6656d75588c9499b91ebb6df8af091b8b5140b527154cf64f19010a15ec",
}
TYPES = dict(clock="rosgraph_msgs/msg/Clock", pose="geometry_msgs/msg/PoseStamped",
             tf4="tf2_msgs/msg/TFMessage", cmd="geometry_msgs/msg/Twist")
EDGES = {(f"robot_{i}/odom", f"robot_{i}/base_footprint"): f"tf{i}" for i in range(5)}
RECORD = struct.Struct("<BQ")
MESSAGE = struct.Struct("<HIQQ")
CHUNK = struct.Struct("<QQQIIQ")  # empty compression name in this recording


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def seals():
    for name, digest in SEALS.items():
        data = (EVIDENCE / name).read_bytes()
        check(sha256(data).hexdigest() == digest, name)
        lines = data.decode().splitlines()
        for line in lines:
            expected, path = line.split("  ", 1)
            with open(path, "rb") as f:
                check(file_digest(f, "sha256").hexdigest() == expected, path)
        print(name, len(lines), digest)


def messages(data):
    """Walk physical chunk records. Skip unselected payloads by length."""
    view = memoryview(data)
    pos = 0
    while pos < len(view):
        check(len(view)-pos >= RECORD.size, "short record")
        op, size = RECORD.unpack_from(view, pos)
        pos += RECORD.size
        end = pos + size
        check(end <= len(view) and op in (3, 4, 5), "invalid chunk record")
        if op == 5:
            check(size >= MESSAGE.size, "short message")
            channel, _, log, pub = MESSAGE.unpack_from(view, pos)
            yield channel, log, pub, view[pos+MESSAGE.size:end]
        pos = end


def physical(reader):
    counts = Counter()
    for chunk in sorted(reader.chunks, key=lambda c: c.chunk_start_offset):
        reader.bio.seek(chunk.chunk_start_offset)
        op, size = RECORD.unpack(reader.bio.read(RECORD.size))
        check(op == 6 and size < (2 << 20), "unexpected chunk")
        _, _, raw, _, compression, size_on_disk = CHUNK.unpack(reader.bio.read(CHUNK.size))
        check(not compression and raw == size_on_disk == size-CHUNK.size, "chunk encoding")
        data = reader.bio.read(raw)
        check(len(data) == raw, "truncated chunk")
        for channel, log, pub, payload in messages(data):
            counts[channel] += 1
            topic = reader.channels[channel].topic
            if topic in window.TOPICS:
                yield topic, log, pub, payload
    check(counts == reader.statistics.channel_message_counts, "MCAP channel totals")


def metadata(reader):
    info = yaml.safe_load((BAG / "metadata.yaml").read_bytes())["rosbag2_bagfile_information"]
    stats = reader.statistics
    check(info["relative_file_paths"] == [MCAP.name] and info["storage_identifier"] == "mcap"
          and stats.message_count == info["message_count"]
          and stats.start_time == info["starting_time"]["nanoseconds_since_epoch"]
          and stats.end_time-stats.start_time == info["duration"]["nanoseconds"], "bag identity")
    topics = {}
    for entry in info["topics_with_message_count"]:
        t = entry["topic_metadata"]
        topics[t["name"]] = (t["type"], t["serialization_format"], entry["message_count"])
    actual = {c.topic: (c.schema, c.message_encoding, stats.channel_message_counts[c.id])
              for c in reader.channels.values()}
    check(topics == actual and len(topics) == stats.channel_count, "metadata channels")
    for topic, key in window.TOPICS.items():
        check(topics[topic][:2] == (TYPES[key], "cdr"), topic)
    check(all(s.encoding == "ros2msg" and s.data for s in reader.schemas.values()), "schemas")
    print("metadata", info["version"], info["ros_distro"], stats, topics)


def stamp(t):
    check(t.sec >= 0 and 0 <= t.nanosec < window.NS, "invalid sim time")
    return t.sec*window.NS + t.nanosec


def transforms(msg):
    for tr in msg.transforms:
        key = EDGES.get((tr.header.frame_id, tr.child_frame_id))
        if key:
            yield key, stamp(tr.header.stamp)


def moving(log, v, w):
    check(math.isfinite(v) and math.isfinite(w), "invalid velocity")
    return window.health.first_nonzero_cmd([(log/1e9, v, w)]) is not None


def order(times):
    return dict(reversals=sum(a > b for a, b in pairwise(times)), ties=len(times)-len(set(times)))


def distribution(rows):
    logs, pubs = [r[0] for r in rows], [r[2] for r in rows]
    delays = sorted(r-p for r, p in zip(logs, pubs))
    return dict(n=len(rows), zero=pubs.count(0), equal=delays.count(0),
                after=sum(d < 0 for d in delays), log=order(logs), pub=order(pubs),
                delay_ns=[delays[(len(rows)-1)*q//100] for q in (0, 50, 90, 99, 100)])


def compare(raw, archived):
    positions = sorted(range(len(raw)), key=lambda i: raw[i][0])
    stable = [raw[i] for i in positions]
    delta = Counter(stable)
    duplicates = len(stable)-len(delta)
    delta.subtract(archived)
    return dict(n=len(raw), duplicates=duplicates, missing=(-delta).total(), extra=(+delta).total(),
                moved=sum(i != j for i, j in enumerate(positions)),
                mismatches=sum(a != b for a, b in zip_longest(stable, archived)))


def native_order(records):
    """Compare every selected serialized message including non-K4 /tf traffic."""
    import rosbag2_py as ros
    rd = ros.SequentialReader()
    rd.open(ros.StorageOptions(uri=str(BAG), storage_id="mcap"), ros.ConverterOptions("", ""))
    try:
        rd.set_filter(ros.StorageFilter(topics=list(window.TOPICS)))
        records.sort(key=lambda r: r[0])
        mismatches = 0
        for expected in records:
            topic, data, log = rd.read_next()
            mismatches += expected != (log, topic, sha256(data).digest())
        check(not rd.has_next(), "extra native messages")
        print("native vs stable", len(records), mismatches)
        check(not mismatches, "native traversal differs")
    finally:
        rd.close()


def extract():
    store = get_typestore(Stores.ROS2_JAZZY)
    raw = {key: [] for key in ("clock", "pose", "cmd", *EDGES.values())}
    commands, records, tf, selected = [], [], [], []
    sizes = Counter()
    rd = McapReader(MCAP)
    rd.open()
    try:
        metadata(rd)
        for topic, log, pub, payload in physical(rd):
            key = window.TOPICS[topic]
            check(payload[:2] == b"\0\1", "expected little-endian CDR")
            records.append((log, topic, sha256(payload).digest()))
            msg = store.deserialize_cdr(payload, TYPES[key])
            if key != "tf4":
                selected.append(log)
            if key == "tf4":
                sizes[len(msg.transforms)] += 1
                tf.append((log, 0, pub))
                for edge, sim in transforms(msg):
                    if edge == "tf4":
                        selected.append(log)
                    raw[edge].append((log, sim, pub))
            elif key == "cmd":
                v, w = msg.linear.x, msg.angular.z
                commands.append((log, v, w, pub))
                if moving(log, v, w):
                    raw[key].append((log, 0, pub))
            else:
                sim = stamp(msg.clock if key == "clock" else msg.header.stamp)
                raw[key].append((log, sim, pub))
    finally:
        rd.close()
    print("physical selected log", order([r[0] for r in records]), "TF sizes", sizes)
    print("physical after K4 filtering", order(selected),
          "moved", sum(a != b for a, b in zip(selected, sorted(selected))))
    print("physical commands", order([r[0] for r in commands]))
    native_order(records)
    del records, selected
    print("/tf physical", distribution(tf))
    print("/tf stable", distribution(sorted(tf, key=lambda r: r[0])))
    del tf
    with np.load(EVIDENCE / (RUN + ".npz"), allow_pickle=False) as archive:
        check(set(archive.files) == set(raw), "NPZ members")
        for key, data in raw.items():
            saved = archive[key]
            check(saved.dtype == np.int64 and saved.shape[1:] == (3,), "NPZ triples")
            diff = compare(data, list(map(tuple, saved.tolist())))
            print(key, diff, "physical", order([r[0] for r in data]))
            check(not diff["mismatches"], "NPZ disagreement " + key)
            data.sort(key=lambda r: r[0])
    commands.sort(key=lambda r: r[0])
    print("K4 items", sum(len(raw[k]) for k in ("clock", "pose", "tf4"))+len(commands))
    print("active commands", distribution(raw["cmd"]))
    raw["cmd"] = [(r, 0, p) for r, _, _, p in commands]
    stamps = {key: raw[key] for key in TYPES}
    for key, rows in stamps.items():
        print(key, distribution(rows), "sim", order([s for _, s, _ in rows]) if key != "cmd" else "-")
    rows = {key: [(r, s) for r, s, _ in stamps[key]] for key in ("clock", "pose", "tf4")}
    rows["cmd"] = [(r/1e9, v, w) for r, v, w, _ in commands]
    anchor = next(c for c in commands if moving(*c[:3]))
    print("first active", anchor, "anchor clock", max(c for c in rows["clock"] if c[0] <= anchor[0]))
    return rows, stamps
