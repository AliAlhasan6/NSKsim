"""Offline header statistics only. No recorded payloads enter the fixture."""
from collections import Counter
import csv
import json
from pathlib import Path
import struct
import sys

import numpy as np
from rosbags.rosbag2.storage_mcap import McapReader, DECOMPRESSORS

out = Path(sys.argv[1])
logs = Path("experiments/logs/b3test")
run = "b3test_room74_k4_timing_03"
evidence = logs / (run + "_evidence")
gate = json.loads((evidence / "receiver-gate.json").read_text())
names = [a.split("@")[0] for a in gate["topics"]]
k4 = names.index("/model/robot_4/pose")
tf = names.index("/tf")
base = 37760000000
length = 8000000000
end = base + 150 * length


def emissions(key):
    path, = (logs / "traces" / run).glob(key + "-E-*.csv")
    return {int(s): int(t) for kind, _, s, t in
            (line.strip().split(",") for line in path.open() if line.startswith("E,"))}


clock, pose = emissions("clock"), emissions("pose")
# Retain stamp and DDS publication time of each bridged sensor message.
reader = McapReader(logs / run / (run + "_0.mcap"))
reader.open()
channels = {c.id: names.index(c.topic) for c in reader.channels.values()
            if c.topic in names and not c.topic.endswith(("/cmd_vel", "/tf"))}
records = {i: [] for i in channels.values()}
for chunk in reader.chunks:
    reader.bio.seek(chunk.chunk_start_offset + 49 + len(chunk.compression))
    data = DECOMPRESSORS[chunk.compression](reader.bio.read(chunk.compressed_size), chunk.uncompressed_size)
    p = 0
    while p < len(data):
        op, size = struct.unpack_from("<BQ", data, p)
        h = p + 9
        p = h + size
        if op != 5:
            continue
        ch, _, _, pub = struct.unpack_from("<HIQQ", data, h)
        if ch in channels:
            assert data[h+22:h+24] == b"\x00\x01"
            sec, ns = struct.unpack_from("<iI", data, h+26)
            records[channels[ch]].append((sec*10**9 + ns, pub))
for ch, i in channels.items():
    assert len(records[i]) == reader.statistics.channel_message_counts[ch]
reader.close()
# Only four odom -> base_footprint streams, as in the original fixture.
arr = np.load(evidence / (run + ".npz"))
for robot in range(4):
    records[tf+robot] = arr[f"tf{robot}"][:, 1:].tolist()

windows = [[] for _ in range(150)]
for i, events in sorted(records.items()):
    sample = [(s, pub) for s, pub in events if base <= s < end]
    steps = Counter(np.diff([s for s, _ in sample]).tolist())
    print(names[min(i, tf)], i, len(sample), steps.most_common(5))
    for stamp, pub in sample:
        # Clock tick as a phase proxy. Use actual K4 E for the five pose streams.
        e = (pose if i < tf and names[i].endswith("/pose") else clock)[stamp]
        windows[(stamp-base)//length].append((e, i, stamp, pub))


def peak(times):
    t = np.sort(times)
    return int(np.max(np.searchsorted(t, t+50000000) - np.arange(len(t))))


stats = []
for j, events in enumerate(windows):
    start = base + length*j
    rows = sorted(events)
    assert len({(i, s) for _, i, s, _ in rows}) == len(rows)
    competing = [(e, p) for e, i, _, p in rows if i != k4]
    et, pt = zip(*competing)
    stats.append([start, len(rows), clock[start+length]-clock[start], peak(et), peak(pt)])
with (out / "windows.csv").open("x") as f:
    w = csv.writer(f)
    w.writerow(["start_stamp", "events", "duration_ns", "proxy_peak50", "DDS_peak50"])
    w.writerows(stats)
print("min, median, p95, max", np.percentile(stats, [0,50,95,100], axis=0))
for i in [3,4]:
    print("top", sorted(stats, key=lambda a:a[i])[-5:])
print("episode", stats[48:50])

# Interpolate monotonic K4 E to the realtime axis of the recorded DDS stamps.
cal = [(int(a), int(r), int(b)) for k, a, r, b in
       (line.strip().split(",") for line in next((logs / "traces" / run).glob("pose-E-*.csv")).open()
        if line.startswith("C,"))]
mid = [(a+b)//2 for a, _, b in cal]
offset = [r-m for m, (_, r, _) in zip(mid, cal)]
assert max(np.abs(np.diff(offset))) < 1000000
median = np.median(stats, axis=0)
ordinary = min(range(150), key=lambda j: (abs(stats[j][4]-median[4]), abs(stats[j][2]-median[2])))
burst = max(range(150), key=lambda j: stats[j][4])
for label, j in [("ordinary", ordinary), ("burst", burst)]:
    schedule = sorted((e + round(np.interp(e, mid, offset)) if i == k4 else pub,
                       i, stamp) for e, i, stamp, pub in windows[j])
    origin = schedule[0][0]
    other = np.array([t for t, i, _ in schedule if i != k4])
    start = int(other[np.argmax(np.searchsorted(other, other+50000000)-np.arange(len(other)))])
    print(label, stats[j], "origin", origin, "peak offset", start-origin,
          "K4 offsets from peak", [(s,t-start) for t,i,s in schedule if i==k4 and abs(t-start)<100000000])
    with (out / (label + ".csv")).open("x") as f:
        w = csv.writer(f)
        w.writerow(["offset_ns", "stream", "stamp_ns"])
        w.writerows((t-origin, i, stamp) for t, i, stamp in schedule)
