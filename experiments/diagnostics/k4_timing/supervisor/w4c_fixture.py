"""Fixed W4c producers. Only the W4b fixture supplies a destination and operation."""
import hashlib
from heapq import merge
import os
from pathlib import Path
import struct

from ..verify import ROOT, NS
from . import evidence, review_plan, static_inputs
from .reservation_fs import CREATE, RUN, require
from .wrapper_files import ACQ, JOURNAL, MCAP, PARTIAL, RECEIVER, TRACES

ROUTES = static_inputs.routes((ROOT / "ros2_ws/src/nsk_swarm/launch/swarm_sim.launch.py").read_bytes())
SPEC = review_plan.verification(RUN, ROUTES)
HEADER = b"stage,stamp_ns,lo_ns,hi_ns,tid,batch\n"
SERVICE = tuple("service/" + name for name in SPEC["service_files"])
DECODED, EXTRACT = "scratch/decoded.csv", "scratch/extracted.bin"
STREAMS = (*TRACES, RECEIVER, *SERVICE, DECODED, EXTRACT)
# Fixture byte budget per stream, independent of W4b journal and native row capacities.
LIMIT = 16 << 20
MS = 10**6
START, OFFSET = 10 * NS, 10000 * NS  # Runtime.monotonic() and now() - monotonic()
CUT = START + round(1230/.90 * NS) + MS
LAST = 1366600 * MS
POSE = range(50 * MS, LAST + 1, 50 * MS)
CLOCK = range(10 * MS, LAST + 1, 10 * MS)
SAMPLES = range(START + 54 * MS, CUT - MS, 11 * MS)
IO, READER, SAMPLER = 14, 12, 15
K4 = SPEC["service_topics"].index("/model/robot_4/pose")


def trace(name):
    stream, stage, pid = Path(name).stem.split("-")
    stamps = CLOCK if stream == "clock" else POSE
    delay = dict(E=0, B=1, P=2)[stage] * MS
    yield f"H,{RUN},{stream},{stage},{pid}\n".encode()
    # Setup, periodic and final calibration. Shared P exports before B.
    for t in range(START, START + LAST, NS):
        yield f"C,{t},{t+OFFSET+5},{t+10}\n".encode()
    t = CUT + (3 if stage == "P" else 4) * MS
    yield f"C,{t},{t+OFFSET+5},{t+10}\n".encode()
    for seq, stamp in enumerate(stamps):
        yield f"E,{seq},{stamp},{START+stamp+delay}\n".encode()
    yield f"F,{len(stamps)},0,0\n".encode()


def receiver():
    for batch, stamp in enumerate(POSE, 1):
        t = START + stamp
        yield f"R,{stamp},{t+100000},{t+200000},{IO},{batch}\n".encode()
        yield f"D,{stamp},{t+300000},{t+300000},{READER},0\n".encode()
    yield f"F,{2*len(POSE)},0,0,{READER},0\n".encode()


def service(name):
    n, m = len(POSE), len(SAMPLES)
    if name == "boundary":
        yield (f"pid {READER}\ncutoff {CUT}\npending 0\ndrained {CUT+MS}\njoined {CUT+2*MS}\n"
               f"R {n} {n}\nD {n} {n}\nO 0 0\nC {n} {n}\nS {m} {m}\n").encode()
    elif name == "footer":
        yield (f"pid {READER}\ncallbacks {n} {n} 0\nsamples {m} 0\nsampler {SAMPLER} {m*1000}\n"
               + "".join(f"topic {topic}\n" for topic in SPEC["service_topics"])).encode()
    elif name == "callbacks.bin":
        for i, stamp in enumerate(POSE):
            t = START + stamp
            yield struct.pack("<5qii", stamp, t+400000, t+2500000, i*10000, i*10000+5000, READER, K4)
    elif name == "samples.bin":
        for i, t in enumerate(SAMPLES):
            yield struct.pack("<5qii", t, t+1000, (t-START)//(50*MS)*10000, i, i, READER, ord("S"))


def observations(crossing):
    """Simulated recorder traversal. Delay four TF arrivals, then catch up in order."""
    base = START + OFFSET

    def transforms():
        for stamp in POSE:
            recv = stamp + 5*MS
            if crossing and 7*NS <= stamp < 7200*MS:
                recv = 7160*MS + 100000 + (stamp-7*NS)//50
            yield base+recv, "tf4", stamp
    anchor = NS if crossing else NS+10*MS
    return merge(((base+s+3*MS, "clock", s) for s in CLOCK),
                 ((base+s+4*MS, "pose", s) for s in POSE), transforms(),
                 [(base+100*MS, "idle", 0), (base+anchor+6*MS, "cmd", 0)])


def records(crossing, extracted):
    topics = dict(clock="/clock", tf4="/tf", pose="/model/robot_4/pose",
                  cmd="/robot_4/cmd_vel", idle="/robot_4/cmd_vel")
    for recv, key, stamp in observations(crossing):
        pub = recv - 1000
        if extracted:
            if key != "idle":
                yield struct.pack("<5sqqq", key.encode(), recv, stamp, pub)
        else:
            fields = {"tf4": "robot_4/odom,robot_4/base_footprint",
                      "cmd": "0.1,0", "idle": "0,0"}.get(key, ",")
            yield f"{topics[key]},{recv},{stamp},{pub},{fields}\n".encode()


def stream_digest(files, key):
    lease = files.lease
    info = lease.verify(key)
    require(key in (*STREAMS, PARTIAL) and 0 < info.st_size <= LIMIT
            and info.st_ctime_ns == lease.pins[key].st_ctime_ns, "changed stream " + key)
    digest = hashlib.sha256()
    for offset in range(0, info.st_size, 1 << 18):
        data = os.pread(lease.fds[key], 1 << 18, offset)
        require(len(data) == min(1 << 18, info.st_size-offset), "short stream " + key)
        digest.update(data)
    require(lease.verify(key).st_ctime_ns == info.st_ctime_ns, "unstable stream")
    return digest.hexdigest()


def _write(files, key, chunks):
    lease = files.lease
    require(files.streams in ("ordinary", "crossing") and files.stopping and not files.supervising
            and key in (*TRACES, PARTIAL, *SERVICE, DECODED, EXTRACT)
            and key not in files.bulk, "stream collision")
    if key == PARTIAL:
        require(files.read(key) == HEADER, "receiver prefix")
        prefix = HEADER
    else:
        require(key not in files.locations, "occupied stream")
        files._register(key)
        lease.retain(key, CREATE)
        lease.record.paths.append(key)
        prefix = b""
    fd = lease.fds[key]
    digest = hashlib.sha256(prefix)
    size = len(prefix)
    require(os.lseek(fd, 0, os.SEEK_END) == size, "stream offset")
    with os.fdopen(fd, "ab", buffering=1 << 18, closefd=False) as out:
        for chunk in chunks:
            size += len(chunk)
            require(size <= LIMIT and out.write(chunk) == len(chunk), "fixture stream capacity")
            digest.update(chunk)
    os.fsync(fd)
    os.fsync(lease.fds[files.locations[key][0]])
    lease.pins[key] = lease.verify(key)
    files.bulk[key] = files.hashes[key] = digest.hexdigest()
    files.digest(key)


def export(files):
    files.check()
    require(files.streams in ("ordinary", "crossing") and files.stopping and not files.supervising
            and files.roles == ["sim", "record", "explore"] and MCAP in files.hashes
            and static_inputs.decode(files.read(ACQ))["stages"]["stop"]["status"] == "passed",
            "no full synthetic recording")
    for key in TRACES:
        _write(files, key, trace(key))
    for key in SERVICE:
        _write(files, key, service(Path(key).name))
    _write(files, PARTIAL, receiver())
    files._move(PARTIAL, RECEIVER)
    # The scratch pair carries the launch and terminal W1 receipts independently
    # of the surrounding final index. Never infer an operation from RUN alone.
    last = max(key for key in JOURNAL if key in files.hashes)
    header = f"{RUN},{files.hashes[evidence.SPENT]},{files.hashes[last]}\n".encode()

    def payload(key):
        yield header
        yield from records(files.streams == "crossing", key == EXTRACT)

    for key in DECODED, EXTRACT:
        _write(files, key, payload(key))
    files.check()
