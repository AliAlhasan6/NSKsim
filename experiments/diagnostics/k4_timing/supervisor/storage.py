"""Provisional timing 04 reserves and paired SSD measurements."""
import json
import stat
import time

FLOOR = 10_000_000_000
LAUNCH = 13_683_266_304
STOP = 11_931_423_488


def decision(free, phase):
    if free < FLOOR:
        return "breach"
    if phase in ("locked", "prelaunch"):
        return "refuse" if free < LAUNCH else "launch"
    if phase == "active" and free <= STOP:
        return "stop"
    return "monitor" if phase == "teardown" else "continue"


def allocations(outputs, device):
    seen = set()

    def size(path):
        try:
            info = path.lstat()
        except FileNotFoundError:
            return 0
        if info.st_dev != device or info.st_ino in seen:
            return 0
        seen.add(info.st_ino)
        total = info.st_blocks * 512
        if stat.S_ISDIR(info.st_mode):
            total += sum(size(child) for child in path.iterdir())
        return total

    return {name: size(path) for name, path in outputs.items()}


class Monitor:
    def __init__(self, outputs, read_free):
        self.outputs = outputs
        self.directory = outputs["evidence"]
        self.device = self.directory.stat().st_dev
        self.read_free = read_free
        self.baseline = self.minimum = None
        self.errors = []

    def sample(self, phase):
        begin = time.monotonic_ns()
        epoch = time.time_ns()
        allocated = None
        try:
            allocated = allocations(self.outputs, self.device)
        except OSError as exc:
            self.errors.append(str(exc))
        # Read free bytes last so the directory walk cannot stale the guard.
        free = self.read_free(self.directory)
        end = time.monotonic_ns()
        self.minimum = free if self.minimum is None else min(self.minimum, free)
        residual = None
        if allocated is not None:
            accounted = free + sum(allocated.values())
            if phase == "locked":
                self.baseline = accounted
            if self.baseline is not None:
                residual = self.baseline - accounted
        action = decision(free, phase)
        row = dict(phase=phase, start_ns=begin, epoch_ns=epoch, end_ns=end, free=free,
                   allocated=allocated, unattributed=residual, action=action)
        with (self.directory / "space.jsonl").open("a") as out:
            print(json.dumps(row), file=out)
        if phase != "teardown" and (self.errors or action in ("refuse", "stop", "breach")):
            reason = str(self.errors) if self.errors else f"{action} at {free} bytes"
            raise ValueError(f"SSD {phase} {reason}")
        return free

    def teardown(self):
        # A failed measurement must never prevent a shutdown signal.
        try:
            self.sample("teardown")
        except OSError as exc:
            self.errors.append(str(exc))
