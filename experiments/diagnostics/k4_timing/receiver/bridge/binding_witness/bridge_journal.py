"""Independent fixed-slot decoder. Only the parent reads the shared channel."""
from collections import Counter
import fcntl
import os
from struct import Struct

from .bridge_contract import SYMBOLS, SONAME, elf, require

HEADER = Struct("<8s16s30I")
EVENT = Struct("<8I5Q184s")
LIMIT = 2048
REAL = b"W5BRG02\0"
TOY = b"W5TOY02\0"
ACTIVATE, OPEN, PREINIT, BIND, CLOSE = range(1, 6)


def initial(key, parent, pid, capacity=LIMIT, magic=REAL):
    return HEADER.pack(magic, bytes.fromhex(key), parent, pid, capacity, *([0]*27))


def channel(capacity=LIMIT):
    fd = os.memfd_create("w5c2", os.MFD_ALLOW_SEALING)
    os.ftruncate(fd, HEADER.size + EVENT.size*capacity)
    fcntl.fcntl(fd, fcntl.F_ADD_SEALS, fcntl.F_SEAL_SHRINK | fcntl.F_SEAL_GROW)
    return fd


def snapshot(fd, final=False):
    if final:
        fcntl.fcntl(fd, fcntl.F_ADD_SEALS, fcntl.F_SEAL_WRITE | fcntl.F_SEAL_SEAL)
    size = os.fstat(fd).st_size
    return os.pread(fd, size, 0)


def expected(m):
    return {1: (m["objects"]["bridge_exe"], m["real"][str(elf.PASSIVE)]["exports"]),
            2: (m["objects"]["libgz-transport13"], {})}


def decode(raw, start, end, header, objects, *, enabled=True, final=True):
    magic, key, parent, pid, capacity, *_ = HEADER.unpack(header)
    require(len(raw) == HEADER.size + capacity*EVENT.size, "snapshot length")
    if not enabled:
        require(raw == header + bytes(capacity*EVENT.size), "baseline activation")
        return {"coverage": "unobserved"}
    fields = HEADER.unpack_from(raw)
    require(fields[:5] == (magic, key, parent, pid, capacity), "operation or process")
    generation, count, lost, fault, active, abi = fields[5:11]
    require(generation == 1 and abi == 2, "missing activation or wrong generation")
    require(not lost and count <= capacity, "overflow or loss")
    require(not fault and not active and not fields[-1], "observer fault, active or unexpected")
    require(not any(raw[HEADER.size + count*EVENT.size:]), "nonempty tail")
    opened, closed, threads, calls, first = set(), set(), {}, Counter(), {}
    preinit = first_close = None
    latest = caller_open = start
    issues = []
    for i in range(count):
        fields_event = EVENT.unpack_from(raw, HEADER.size+i*EVENT.size)
        seq, kind, owner, tid, src, dst, index, flags, t, *data = fields_event
        name, nul, tail = data.pop().partition(b"\0")
        name = name.decode("ascii")
        require(nul and not any(tail) and seq == i+1, "hole or torn publication")
        require(owner == pid and tid > 0 and threads.get(tid, start) <= t <= end,
                "PID or thread time")
        threads[tid] = t
        require(not flags and (kind == BIND or not (dst or index)) and
                (kind == OPEN or not any(data)) and (kind in (OPEN, BIND) or not name),
                "event metadata")
        require((i == 0) == (kind == ACTIVATE), "activation sequence")
        if kind == ACTIVATE:
            require(not src and tid == pid, "activation identity")
            activated = t
        elif kind == OPEN:
            require(src in objects and src not in opened and tid == pid and
                    (src == 1 or 1 in opened) and not preinit, "object lifecycle")
            obj = objects[src][0]
            paths = {obj["path"]}
            if src == 2 and magic == REAL:
                paths.add(str(SONAME))
            require(name in paths and data == obj["identity"], "object identity or alias")
            if src == 2:
                caller_open = t
            opened.add(src)
        elif kind == PREINIT:
            require(src == 1 and tid == pid and opened == {1, 2} and preinit is None, "preinit")
            preinit = t
        elif kind == BIND:
            # Check every definition, including late repetitions, before reducing coverage.
            if (src != 2 or opened != {1, 2} or closed or name not in SYMBOLS or t < caller_open or
                    dst != 1 or index != objects[1][1].get(name)):
                issues.append(f"{seq} unexpected caller, symbol, provider or lifetime {name}")
            calls[name] += 1
            first[name] = min(first.get(name, t), t)
        elif kind == CLOSE:
            require(src in opened-closed and preinit is not None and tid == pid and t >= latest, "close")
            first_close = first_close or t
            closed.add(src)
        else:
            raise ValueError("unknown event")
        latest = max(latest, t)
    require(not issues, ", ".join(issues))
    require(tuple(calls[n] for n in SYMBOLS) == fields[11:-1], "activity loss")
    require(preinit is not None, "missing preinit")
    require(closed == ({1, 2} if final else set()), "terminal coverage")
    missing = sorted(set(elf.MANDATORY)-calls.keys())
    require(not final or not missing, f"missing mandatory {missing}")
    return dict(coverage="complete" if final else "prefix", records=count, activation=activated,
                preinit=preinit, first_close=first_close, first=first, observed=dict(calls), missing=missing,
                unresolved=sorted(set(elf.OPTIONAL)-calls.keys()),
                quorum=None if missing else max(first[n] for n in elf.MANDATORY))


def checkpoints(snapshots, header, objects, enabled, start, ready):
    """Validate all available copies, including the live gate before traffic."""
    require(1 <= len(snapshots) <= 3, "checkpoint count")
    prefix = b""
    floor, previous = start, ready
    issues = []
    for tag, (begin, end, raw) in zip(("before", "drain", "final"), snapshots):
        require(type(begin) is type(end) is int and start <= previous <= begin <= end,
                f"{tag} checkpoint chronology")
        if not raw[HEADER.size:].startswith(prefix):
            issues.append(f"{tag}: prefix continuity")
        try:
            row = decode(raw, start, end, header, objects, enabled=enabled, final=tag == "final")
        except ValueError as exc:
            issues.append(f"{tag}: {exc}")
            # A corrupt copy cannot establish a new prefix or time floor.
        else:
            committed = raw[HEADER.size:HEADER.size + row.get("records", 0)*EVENT.size]
            # Reservation precedes timestamping. An unseen reservation can
            # race the previous copy, but cannot predate its lower bound.
            for event in EVENT.iter_unpack(committed[len(prefix):]):
                if event[8] < floor:
                    issues.append(f"{tag}: retrospective record {event[0]}")
                    break
            prefix, floor = committed, begin
            if enabled and tag == "before" and row["preinit"] > ready:
                issues.append("preinit after readiness")
            if enabled and tag == "drain" and row["missing"]:
                issues.append(f"drain: missing mandatory {row['missing']}")
        previous = end
    require(not issues, ", ".join(issues))
    return row


def reconcile(snapshots, header, objects, enabled, start, wait, ready):
    require(len(snapshots) == 3, "checkpoint count")
    require(wait["pid"] == wait["waited"] == HEADER.unpack(header)[3] and
            wait["status"] == wait["code"] == 0 and snapshots[-1][:2] == (wait["end"],)*2,
            "native wait")
    return checkpoints(snapshots, header, objects, enabled, start, ready)
