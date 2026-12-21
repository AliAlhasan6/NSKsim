"""Offline inspection only. No target execution."""
from hashlib import sha256
import json
import re
from struct import Struct
from typing import NamedTuple

from inventory import ENV, MANDATORY, OPTIONAL, NAMES, inventory, require, stamp

MAGIC = b"NSKW5C1\0"
HEADER = Struct("<8s16s8I")
EVENT = Struct("<8I6Q112s")
SIZE = HEADER.size + 64 * EVENT.size
SCHEMA = "nsk.k4.w5c1.toy.v1"
ACTIVATE, OPEN, READY, BIND, CLOSE = range(1, 6)
PAIRS = 24
# Two truncated timeval fields and one 1 ns tick per process-clock read.
CPU_ALLOWANCE_NS = 2 * 999 + 2
WORKER_BINDINGS = len(OPTIONAL) - 2  # Last two calls run at exit after all joins.


def digest(raw):
    return sha256(raw).hexdigest()


class Event(NamedTuple):
    seq: int
    kind: int
    pid: int
    tid: int
    generation: int
    source: int
    provider: int
    index: int
    ns: int
    dev: int
    ino: int
    size: int
    ctime: int
    flags: int
    name: bytes


def schedule():
    for i in range(PAIRS):
        for mode in (("off", "on") if i % 2 == 0 else ("on", "off")):
            yield f"{i:02}-{mode}", mode
    for i in range(6):
        yield f"{i:02}-wrong", "wrong"
    for mode in ("missing", "overflow", "kill", "repeat"):
        yield mode, mode


def canonical(obj):
    return json.dumps(obj, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()


def read(path, limit):
    before = stamp(path)
    require(before[2] <= limit, "evidence size")
    data = path.read_bytes()
    require(stamp(path) == before, "evidence changed")
    return data


def wait_cpu_ns(user, system):
    """Recover whole timeval microseconds within the toy's two-second CPU budget."""
    total = 0
    for value in (user, system):
        if type(value) is not float or not 0 <= value <= 2:
            return None
        us = round(value * 1_000_000)
        seconds, fraction = divmod(us, 1_000_000)
        # CPython can multiply the fractional field by 1e-6. Division can
        # round differently. Neither representation permits fractional us.
        if value not in (seconds + fraction * 1e-6, us / 1_000_000):
            return None
        total += us
    return total * 1000 if 0 < total <= 2_000_000 else None


def assess(row, raw, output, local, mode):
    """row is the separate parent's launch/wait receipt. Never infer wait from CLOSE."""
    failures = []

    def check(ok, reason):
        if not ok and reason not in failures:
            failures.append(reason)

    pid, start, end = row["pid"], row["start"], row["end"]
    exe = "negative" if mode == "wrong" else "toy"
    argv = [local[exe]["path"]] + ([mode] if mode in ("kill", "repeat") else [])
    expected = ENV if mode == "off" else dict(ENV, LD_AUDIT=local["observer.so"]["path"])
    check(row["mode"] == mode and row["argv"] == argv and row["env"] == expected, "launch")
    check(all(type(row[k]) is int for k in ("pid", "waited", "code", "status", "start", "end"))
          and 0 < start < end and 0 < pid == row["waited"], "pid or receipt fields")
    process_cpu = wait_cpu_ns(row["user"], row["system"])
    check(process_cpu is not None, "usage")
    check(row["timeout"] is False and row["status"] == row["code"] == 0, "native wait")
    check(digest(raw) == row["journal"] and digest(output) == row["output"], "digest")
    check(len(raw) == SIZE, "size")
    metrics = {}
    timing = re.fullmatch(rb"(?:[0-9]{1,20} ){12}[0-9]{1,20}\n", output)
    check(timing, "application output")
    if timing:
        child, entered, quorum, warm, cpu, wall, shutdown, finished, *tids, result = map(int, output.split())
        check(child == pid and len({child, *tids}) == 5 and min(tids) > 0, "application identity")
        check(result == 20250000, "application result")
        check(start < entered <= quorum <= warm < warm + wall <= shutdown <= finished <= end
              and cpu > 0, "application timing")
        if process_cpu is not None:
            check(cpu <= process_cpu + CPU_ALLOWANCE_NS, "workload CPU exceeds process CPU")
            metrics = dict(startup=entered-start, quorum=quorum-start, full=end-start, cpu=cpu,
                           wall=wall, process_cpu=process_cpu)

    data = raw[:SIZE].ljust(SIZE, b"\0")
    magic, token, cap, gen, used, lost, fault, active, overlap, abi = HEADER.unpack_from(data)
    check(magic == MAGIC and token.hex() == row["token"], "schema or token")
    check(cap == 64 and used <= cap, "capacity")
    if mode == "off":
        check(not any(data[28:]), "unexpected activation")
        return dict(failures=failures, metrics=metrics, bindings=[])
    check(gen > 0 and abi == 2 and used > 0 and EVENT.unpack_from(data, HEADER.size)[1] == ACTIVATE,
          "activation")
    check(gen == 1, "generation")
    check(lost == fault == active == 0, "loss or incomplete")
    check(used == 28 and overlap < used and lost == max(0, used-cap), "count")
    # Only worker records can overlap. Their first atomic entry sees zero.
    check(overlap < WORKER_BINDINGS, "worker overlap")
    count = min(used, cap, 64)
    check(not any(data[HEADER.size + count * EVENT.size:]), "unreserved data")
    events = [Event(*e) for e in EVENT.iter_unpack(data[HEADER.size:])][:count]
    check([e.kind for e in events] == [ACTIVATE, OPEN, OPEN, OPEN, READY] +
          [BIND]*20 + [CLOSE]*3, "lifecycle")
    check([(e.kind, e.source) for e in events[-3:]] ==
          [(CLOSE, 2), (CLOSE, 3), (CLOSE, 4)], "terminal")
    objects = {2: local[exe], 3: local["caller.so"], 4: local["other.so"]}
    seen, names, prior = {}, [], {}
    for i, e in enumerate(events, 1):
        check(e.seq == i, "sequence or incomplete")
        check(e.pid == pid and e.tid > 0, "pid")
        check(e.generation == 1, "generation")
        check(start <= prior.get(e.tid, start) <= e.ns <= end, "event time")
        prior[e.tid] = e.ns
        check(e.flags == 0, "unsupported flags")
        if e.kind != BIND:
            check(e.tid == pid and e.provider == e.index == 0, "lifecycle fields")
            if e.kind != CLOSE:
                check(e.source == (2 if e.kind == READY else 0), "lifecycle source")
            if timing:
                check(e.ns >= finished if e.kind == CLOSE else e.ns <= entered, "startup or shutdown")
        if e.kind != OPEN:
            check(not any(e[9:13]), "unexpected identity")
        if e.kind == OPEN:
            obj = objects.get(i)
            check(obj and e.name == obj["path"].encode().ljust(112, b"\0")
                  and list(e[9:13]) == obj["identity"], "object identity")
        elif e.kind == BIND:
            name = e.name.rstrip(b"\0").decode("ascii", "replace")
            names.append(name)
            check(e.source == 3, "caller")
            check(e.provider == 2, "provider")
            if mode == "wrong":
                check(e.provider == (4 if name == OPTIONAL[-1] else 2), "control provider")
            target = objects.get(e.provider, {})
            check(name in NAMES and name in local["caller.so"]["imports"], "symbol")
            check(target.get("exports", {}).get(name) == e.index, "definition index")
            identity = (e.source, e.provider, e.index)
            if name in seen:
                check(seen[name] == identity, "contradiction")
                check(False, "duplicate")
            seen[name] = identity
            if timing and name in NAMES:
                if name in MANDATORY:
                    ok = e.tid == pid and entered <= e.ns <= quorum
                elif name in OPTIONAL[-2:]:
                    ok = e.tid == pid and shutdown <= e.ns <= finished
                else:
                    ok = e.tid == tids[OPTIONAL.index(name) % 4] and quorum <= e.ns <= warm
                check(ok, "binding phase or thread")
        else:
            check(not any(e.name), "unexpected name")
    check(set(MANDATORY) <= seen.keys(), "mandatory")
    check(set(OPTIONAL) <= seen.keys(), "conditional")
    check(tuple(names[:4]) == MANDATORY and tuple(names[-2:]) == OPTIONAL[-2:], "phase order")
    for lane in range(4):
        order = OPTIONAL[lane:WORKER_BINDINGS:4]
        check(tuple(n for n in names if n in order) == order, "worker order")
    return dict(failures=failures, metrics=metrics, bindings=names, reserved=used,
                lost=lost, overlap=overlap, generations=gen)


def review(root, expected_digest):
    """External digest anchors the parent record, including each immutable binary receipt."""
    require(re.fullmatch(r"/tmp/w5c1-[a-z0-9_]{8}", str(root)) and
            root.resolve(strict=True) == root, "fixture directory")
    raw = read(root / "receipt.json", 1 << 20)
    require(digest(raw) == expected_digest, "detached parent digest")
    doc = json.loads(raw)
    require(canonical(doc) == raw and set(doc) == {"schema", "inventory", "runs"} and
            doc["schema"] == SCHEMA, "receipt schema")
    require(read(root / "native.jsonl", 1 << 20) ==
            b"".join(canonical(row) + b"\n" for row in doc["runs"]), "native receipt mismatch")
    current = inventory(root)
    require(canonical(current) == canonical(doc["inventory"]), "fixture inventory")
    results, tokens, previous = {}, set(), 0
    for (label, mode), row in zip(schedule(), doc["runs"], strict=True):
        require(set(row) == set("label mode argv env token pid waited status code timeout start end "
                                "user system journal output".split()) and row["label"] == label
                and row["token"] not in tokens and row["start"] > previous, "receipt identity")
        previous = row["end"]
        if mode == "kill":
            require(row["status"] == 9 and row["code"] == -9 and row["timeout"] is False,
                    "kill control")
        tokens.add(row["token"])
        results[label] = assess(row, read(root / (label + ".bin"), SIZE + 4096),
                                read(root / (label + ".out"), 4096), current["local"], mode)
    return results
