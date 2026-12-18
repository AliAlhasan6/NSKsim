"""Private calibration fixture and exclusive, size-limited evidence files."""
import hashlib
import json
from pathlib import Path
import re
import stat

from . import storage

MIB = 1 << 20
LIMIT = 128 * MIB
RESERVE = 8 * MIB
MARGIN = 2 * MIB  # directory and block rounding allowance
MAX_ROW = 2 * MIB


class Stop(Exception):
    """Fixed reason safe to persist."""


def encode(value, limit=RESERVE):
    data = bytearray()
    encoder = json.JSONEncoder(sort_keys=True, separators=(",", ":"), allow_nan=False)
    for piece in encoder.iterencode(value):
        if len(data) + len(piece) >= limit:
            raise Stop("oversized_record")
        data.extend(piece.encode("ascii"))
    data.append(10)
    return data


def validate(parent, name):
    if not re.fullmatch(r"[a-z0-9][a-z0-9_-]{0,47}", name):
        raise ValueError("invalid calibration name")
    if ".." in parent.parts or parent.absolute() != parent.resolve(strict=True):
        raise ValueError("unsafe calibration parent")
    if not stat.S_ISDIR(parent.lstat().st_mode):
        raise ValueError("invalid calibration parent")


class TimedRoot:
    """Path protocol used by storage.allocations for one fresh directory."""

    def __init__(self, path, clock):
        self.path = path
        self.clock = clock
        self.duration = None
        self.identity = path.lstat()
        if not stat.S_ISDIR(self.identity.st_mode):
            raise ValueError("unsafe fixture")

    def lstat(self):
        self.begin = self.clock()
        info = self.path.lstat()
        if (info.st_dev, info.st_ino) != (self.identity.st_dev, self.identity.st_ino):
            raise ValueError("changed fixture")
        return info

    def iterdir(self):
        yield from self.path.iterdir()
        self.duration = self.clock() - self.begin


class Evidence:
    def __init__(self, parent, name, free, check_time=lambda: None):
        validate(parent, name)
        self.check_time = check_time
        self.free = free
        self.entry = free(parent)
        if self.entry < storage.LAUNCH:
            raise Stop("entry_space")
        self.check_time()
        self.path = parent / ("w3b-calibration-" + name)
        self.path.mkdir(mode=0o700)
        self.used = 0
        self.hashes = {}
        self.final = False

    def space(self):
        available = self.free(self.path)
        if available <= storage.STOP:
            raise Stop("hard_floor" if available <= storage.FLOOR else "active_space")
        return available

    def write(self, name, data):
        rel = Path(name)
        if rel.is_absolute() or ".." in rel.parts or name == ".":
            raise ValueError("invalid output")
        path = self.path / rel
        if path.parent.absolute() != path.parent.resolve(strict=True):
            raise ValueError("unsafe output")
        cap = LIMIT - MARGIN - (0 if self.final else RESERVE)
        if self.used + len(data) > cap:
            raise Stop("evidence_budget")
        if self.final:
            if self.free(self.path) < storage.FLOOR + MARGIN + len(data):
                raise Stop("unsafe_to_finalize")
        else:
            self.space()
        self.check_time()
        with path.open("xb", buffering=0) as out:
            digest = self.hashes[name] = hashlib.sha256()
            remaining = memoryview(data)
            while remaining:
                n = out.write(remaining)
                if not n:
                    raise OSError("short write")
                self.used += n
                digest.update(remaining[:n])
                remaining = remaining[n:]

    def fixture(self, clock, check):
        root = self.path / "fixture"
        root.mkdir()
        for category in ("trace", "receiver", "native", "evidence"):
            (root / category).mkdir()
            for index in range(16):
                check()
                self.write(f"fixture/{category}/{index:02}.bin", bytes([index+1]) * 16384)
        return TimedRoot(root, clock)

    def seal(self):
        data = "".join(f"{h.hexdigest()}  {name}\n" for name, h in sorted(self.hashes.items()))
        self.write("SHA256SUMS", data.encode("ascii"))
