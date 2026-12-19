"""Private comparison evidence, independent free-space guard and detached verification."""
import hashlib
import json
import os
from pathlib import Path
import stat

from . import storage
from .calibration_output import Evidence, LIMIT, MAX_ROW, MIB, Stop, validate
from .calibration_stats import ORDER, SECOND
from .candidate_replay import decode, normalize, require, validate_nested
from .candidate_space import natural
from .comparison_adapter import Adapter, COMPONENTS, FULL, check_record, frozen_view, tiers
from .comparison_stats import analysis, report
from .host_observer import interpret

SCHEMA = "nsk.k4.comparison.v1"
RESERVE = 24 * MIB
MARGIN = 4 * MIB
PREFERRED = 17_179_869_184
HOST = Path("experiments/logs/w3b-comparison-host01")
CATEGORIES = ("trace", "receiver", "native", "evidence")


def paired(before, after):
    if not before or not after:
        return dict(reason="missing_endpoint")
    loss = before["available"] - after["available"]
    if (before["fixture"] is None or after["fixture"] is None or
            before["walk_end_ns"] > after["walk_start_ns"]):
        return dict(available_loss=loss, reason="missing_or_unordered_walk")
    fixture = after["fixture"] - before["fixture"]
    observer = after["observer"] - before["observer"]
    return dict(available_loss=loss, fixture_growth=fixture, observer_growth=observer,
                residual=loss-fixture-observer)


class Output(Evidence):
    """Reuse the frozen fixture and incremental seal. All writes are exclusive."""

    def __init__(self, path, free, check_time):
        validate(path.parent, path.name)
        if path != HOST and path.name != "synthetic":
            raise ValueError("unsafe destination")
        self.free, self.check_time = free, check_time
        self.entry = free(path.parent)
        if not natural(self.entry) or self.entry < storage.LAUNCH:
            raise Stop("entry_space")
        check_time()
        self.path = path
        path.mkdir(mode=0o700)
        self.root = path.lstat()
        self.used = self.bundles = 0
        self.hashes = {}
        self.final = False
        self.minimum = self.entry
        self.identities = {}

    def space(self):
        value = self.free(self.path)
        if not natural(value):
            raise Stop("unavailable_space")
        self.minimum = min(self.minimum, value)
        if value <= storage.STOP:
            raise Stop("hard_floor" if value <= storage.FLOOR else "active_space")
        return value

    def write(self, name, data):
        if not os.path.samestat(self.path.lstat(), self.root):
            raise Stop("output_replaced")
        if self.used + len(data) > LIMIT - MARGIN - (0 if self.final else RESERVE):
            raise Stop("evidence_budget")
        if self.final:
            free = self.free(self.path)
            if not natural(free) or free < storage.FLOOR + MARGIN + len(data):
                raise Stop("unsafe_to_finalize")
            self.minimum = min(self.minimum, free)
        if name.startswith("slot-"):
            if self.bundles >= 240 or len(data) > MAX_ROW or self.final:
                raise Stop("slot_budget")
            self.bundles += 1
        super().write(name, data)
        self.identities[name] = (self.path / name).lstat()

    def allocation(self, name):
        path = self.path / name
        if path.parent != self.path and path.parent.resolve(strict=True) != path.parent.absolute():
            raise Stop("unsafe_member")
        info = path.lstat()
        if (not stat.S_ISREG(info.st_mode) or info.st_nlink != 1
                or info.st_dev != self.root.st_dev
                or not os.path.samestat(info, self.identities[name])
                or info.st_size != self.identities[name].st_size):
            raise Stop("invalid_allocation")
        return info.st_blocks * 512

    def endpoint(self, job):
        # Exclude the fixture subtree. Include root directory allocation exactly once.
        observer = sum(self.allocation(name) for name in self.hashes if name.startswith("slot-"))
        root = self.path.lstat()
        if not os.path.samestat(root, self.root):
            raise Stop("output_replaced")
        walk = job.get("calls", {}).get("filesystem", {})
        return dict(observer=observer + root.st_blocks * 512, fixture=job.get("fixture"),
                    walk_start_ns=walk.get("start_ns"), walk_end_ns=walk.get("end_ns"),
                    available=self.space())

    def audit(self):
        """Detect changed members before sealing, including modified fixture contents."""
        members = set()
        for path in self.path.rglob("*"):
            name = path.relative_to(self.path).as_posix()
            if stat.S_ISDIR(path.lstat().st_mode):
                if name not in {"fixture", *("fixture/" + c for c in CATEGORIES)}:
                    raise Stop("unexpected_directory")
            else:
                members.add(name)
        if members != self.hashes.keys():
            raise Stop("changed_file_set")
        allocated = 0
        for name, digest in self.hashes.items():
            allocated += self.allocation(name)
            if hashlib.sha256((self.path / name).read_bytes()).digest() != digest.digest():
                raise Stop("changed_member")
        return allocated


def files_at(root):
    require(".." not in root.parts and root.absolute() == root.resolve(strict=True),
            "unsafe root")
    files = {}
    total = 0
    directories = {"fixture", *("fixture/" + c for c in CATEGORIES)}
    for path in root.rglob("*"):
        info = path.lstat()
        name = path.relative_to(root).as_posix()
        if stat.S_ISDIR(info.st_mode):
            require(name in directories, "unexpected directory")
            continue
        total += info.st_size
        require(len(files) < 308 and stat.S_ISREG(info.st_mode) and info.st_nlink == 1
                and info.st_dev == root.stat().st_dev and total <= LIMIT, "unsafe member")
        files[name] = path.read_bytes()
    return files


def check_publications(window, events, ns):
    """Reconstruct the asynchronous D stream or frozen C baselines in memory."""
    adapter = Adapter(window["generation"], window["start_ns"], ns)
    previous = None
    for index, (order, slot, tier, record) in enumerate(sorted(events, key=lambda e: e[0]), 1):
        require(order == index, "missing or duplicate publication")
        if tier is None:
            if window["condition"] == "D":
                decision = adapter.tick(slot["wake_ns"], slot["epoch_ns"])
                require(decision.items() <= slot.items(), "decision mismatch")
            continue
        job = dict(slot["jobs"][tier])
        raw = record["raw"]
        if "inventory" in raw:
            raw["inventory"] = normalize(raw["inventory"])
        if tier == FULL:
            validate_nested(raw)
            findings = interpret(raw, previous, ns, record["epoch_ns"])
            require(json.loads(json.dumps(findings)) == record["findings"], "frozen findings")
            previous = dict(raw=raw, gaps=findings["maintenance"]["current"]["gaps"])
            view = frozen_view(record)
        else:
            view = adapter.publish(job, raw, job["receipt_ns"], job["receipt_epoch_ns"])
            require(not job["invalidated"], "invalidated reply")
        require(view == job["view"], "publication mismatch")


def verify(root, digest, source):
    """Require the independently retained CLI digest and a complete run."""
    require(source in ("linux", "synthetic") and (root == HOST if source == "linux"
            else root.name == "synthetic"), "source or destination")
    files = files_at(root)
    manifest = files.pop("SHA256SUMS")
    require(hashlib.sha256(manifest).hexdigest() == digest, "manifest digest")
    expected = "".join(f"{hashlib.sha256(data).hexdigest()}  {name}\n"
                       for name, data in sorted(files.items()))
    require(manifest == expected.encode("ascii"), "manifest coverage")
    summary, receipt = [decode(files[k + ".json"]) for k in ("summary", "receipt")]
    require(summary["schema"] == SCHEMA and summary["source"] == receipt["source"] == source
            and receipt["status"] == "collected" and not summary["failures"]
            and not receipt["failures"] and len(summary["windows"]) == 16
            and len(summary["warmup"]) == 2, "incomplete comparison")
    require(report(summary) == files["report.md"] and
            analysis(summary["windows"]).items() <= summary.items(), "summary reduction")
    names = {"summary.json", "receipt.json", "report.md"}
    for category in CATEGORIES:
        for i in range(16):
            name = f"fixture/{category}/{i:02}.bin"
            require(files[name] == bytes([i+1]) * 16384, "fixture mismatch")
            names.add(name)
    for index, window in enumerate(summary["windows"]):
        c = ORDER[index//4][index % 4]
        events = []
        require(window["condition"] == c and window["rep"] == index//4+1 and
                window["generation"] == f"{index//4+1}-{c}" and window["finished"]
                and len(window["slots"]) == 30 and window["usage"]["cpu_ns"] is not None
                and window["end_ns"] >= window["start_ns"] + 30*SECOND, "window order")
        for i, slot in enumerate(window["slots"]):
            require(slot["scheduled_ns"] == window["start_ns"] + i*SECOND
                    and set(slot["decisions"]) == set(tiers(c)), "wrong slot")
            dispatched = set()
            for tier, decision in slot["decisions"].items():
                if decision == "unsampled" and tier == "expensive" and i % 10:
                    continue
                require(decision == "started" and slot["jobs"][tier]["status"] == "completed",
                        "missing job")
                job = slot["jobs"][tier]
                require(job["token"] == [window["generation"], tier, slot["scheduled_ns"]]
                        and slot["scheduled_ns"] <= slot["wake_ns"] <= job["dispatch_ns"]
                        <= job["start_ns"] < slot["scheduled_ns"]+SECOND
                        and job["start_ns"] <= job["begin_ns"] <= job["end_ns"]
                        <= job["sent_ns"] <= job["receipt_ns"] <= window["end_ns"],
                        "job binding or timing")
                dispatched.add(tier)
            require(set(slot["jobs"]) == dispatched, "job count")
            if c in "AB":
                require("file" not in slot, "collection only")
                continue
            name = f"slot-{window['rep']}-{c}-{i:02}.json"
            names.add(name)
            require(slot["file"] == name and len(files[name]) == slot["bytes"] <= MAX_ROW,
                    "slot size")
            bundle = decode(files[name])
            events.append((slot["sequence"], slot, None, None))
            require(bundle["source"] == source and bundle["generation"] == window["generation"]
                    and bundle["scheduled_ns"] == slot["scheduled_ns"]
                    and set(bundle["records"]) == dispatched, "bundle binding")
            for tier, record in bundle["records"].items():
                job = slot["jobs"][tier]
                check_record(record, tier, source, summary["host_pid_ns"],
                             job["begin_ns"], job["end_ns"])
                events.append((job["sequence"], slot, tier, record))
                require(record["source"] == source and record["observation_only"] is True
                        and record["host_pid_ns"] == summary["host_pid_ns"]
                        and set(record["raw"]) == set(COMPONENTS[tier])
                        and record["costs"] == slot["jobs"][tier]["calls"], "record binding")
        if events:
            check_publications(window, events, summary["host_pid_ns"])
    require(names == set(files), "unexpected or absent evidence")
    return summary
