"""Read-only W3b.2 audit. All returned records are derived, in memory only."""
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import re
import stat

from .calibration_stats import ORDER, SECOND, reduce_record
from .candidate_model import FAST, GROUPS, Model
from .candidate_policy import identified, recognized, valid_holder
from .candidate_space import filesystem_pair, natural
from .host_observer import failed, interpret, timing

ROOT = Path("experiments/logs/w3b-calibration-host01")
DIGEST = "1ef330dc5f0447a367a5fd5983726babe9aa09003985853487ade6c32a6267b0"


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sealed(root, digest, count):
    """Trusted stationary checkout. Check each component before opening any member."""
    require(not root.is_absolute() and ".." not in root.parts and
            root.resolve(strict=True) == root.absolute(), "unsafe root")
    files, metadata = {}, {}

    def member(name):
        require(re.fullmatch(r"[a-zA-Z0-9._/-]+", name) and
                not {"", ".", ".."}.intersection(name.split("/")), "unsafe member")
        path = root
        for part in name.split("/"):
            path = path / part
            require(not path.is_symlink(), "symlink")
        info = path.lstat()
        require(stat.S_ISREG(info.st_mode), "non-file")
        return path.read_bytes(), info

    manifest, _ = member("SHA256SUMS")
    require(hashlib.sha256(manifest).hexdigest() == digest, "manifest digest")
    for line in manifest.decode("ascii").splitlines():
        expected, name = line.split("  ")
        require(name not in files and name != "SHA256SUMS", "duplicate or recursive member")
        data, info = member(name)
        require(hashlib.sha256(data).hexdigest() == expected, "member digest")
        files[name], metadata[name] = data, info
    require(len(files) == count, "incomplete manifest")
    return files, metadata


def decode(data):
    def unique(items):
        result = dict(items)
        require(len(result) == len(items), "duplicate JSON key")
        return result

    return json.loads(data, object_pairs_hook=unique)


def normalize(rows):
    require(isinstance(rows, dict), "inventory shape")
    if failed(rows):
        return rows
    result = {}
    for key, row in rows.items():
        require(isinstance(key, str) and re.fullmatch("[1-9][0-9]*", key)
                and (failed(row) or identified(int(key), row)), "invalid PID or birth")
        result[int(key)] = row
    return result


def validate_nested(raw):
    """Reject broken v1 inputs before invoking the frozen interpreter."""
    for name in ("database", "locks", "units", "devices"):
        group = raw[name]
        require(failed(group) or all(isinstance(row, dict) for row in group.values()), name)
    if not failed(raw["locks"]):
        for lock in raw["locks"].values():
            if failed(lock):
                continue
            require(isinstance(lock.get("holders"), list), "lock holders")
            for holder in lock["holders"]:
                require(valid_holder(holder) and "mode" in holder
                        and isinstance(holder.get("birth", {}), dict), "lock holder")
    if not failed(raw["units"]):
        for unit in raw["units"].values():
            require(failed(unit) or (all(isinstance(unit.get(k), str) for k in
                                        ("LoadState", "ActiveState", "SubState"))
                                     and natural(unit.get("next_epoch_ns", 0))), "unit fields")
    if not failed(raw["inventory"]):
        for row in raw["inventory"].values():
            require(failed(row) or (
                (recognized(row.get("marker")) or failed(row.get("marker")))
                and (natural(row.get("write_bytes")) or failed(row.get("write_bytes")))
                and natural(row.get("start_ns")) and natural(row.get("end_ns"))
                and isinstance(row.get("owner"), str)), "process fields")
    data = raw["visibility"]
    if not failed(data):
        for key in ("observer_ns", "init_ns"):
            require(failed(data.get(key)) or natural(data.get(key)), "namespace")
        depth, mount = data.get("nspid"), data.get("mount")
        require(failed(depth) or isinstance(depth, list), "namespace depth")
        require(failed(mount) or (isinstance(mount, dict) and "root" in mount and "procfs" in mount
                                 and isinstance(mount.get("limits"), list)
                                 and all(isinstance(v, str) for v in mount["limits"])), "proc mount")


def observation(data, window, slot, reference, previous):
    wrapper = decode(data)
    require(isinstance(wrapper, dict) and isinstance(wrapper.get("observation"), dict)
            and {"rep", "condition", "scheduled_ns"} <= wrapper.keys(), "observation envelope")
    record = wrapper["observation"]
    require({"source", "host_pid_ns", "observation_only", "costs", "raw", "findings"}
            <= record.keys() and isinstance(record["costs"], dict)
            and all(natural(record.get(k)) for k in ("start_ns", "end_ns", "epoch_ns")),
            "observation fields")
    start, end = record["start_ns"], record["end_ns"]
    require(wrapper["rep"] == window["rep"] and wrapper["condition"] == window["condition"]
            and wrapper["scheduled_ns"] == slot["scheduled_ns"]
            and slot["bytes"] == len(data) and record["source"] == "linux"
            and record["host_pid_ns"] == reference and record["observation_only"] is True
            and slot["scheduled_ns"] <= slot["start_ns"] <= start <= end <= slot["end_ns"]
            and start < slot["scheduled_ns"] + SECOND
            and (not previous or previous["end_ns"] <= slot["scheduled_ns"])
            and record["epoch_ns"] == slot["epoch_ns"], "record binding")
    raw = record["raw"]
    require(isinstance(raw, dict) and set(raw) == set(FAST) | {"inventory", "units"}
            and all(isinstance(component, dict) for component in raw.values()), "component set")
    raw["inventory"] = normalize(raw["inventory"])
    validate_nested(raw)
    cursor = start
    for name in ("visibility", "inventory", "locks", "database", "units", "filesystem", "devices"):
        cost = record["costs"].get(name)
        require(isinstance(cost, dict) and natural(cost.get("start_ns"))
                and natural(cost.get("end_ns")), "component timestamps")
        begin, finish = cost["start_ns"], cost["end_ns"]
        require(cursor <= begin <= finish <= end and cost == timing(
            begin, finish, previous["costs"][name] if previous else None), "component clock")
        cursor = finish
    require(timing(start, end, previous).items() <= record.items()
            and raw["filesystem"].get("available") == slot["available"], "poll timing or space")
    prior = None
    if previous:
        prior = dict(raw=previous["raw"], gaps=previous["findings"]["maintenance"]["current"]["gaps"])
    # Round-trip integer event keys and tuples to compare with the untouched v1 JSON.
    expected = interpret(raw, prior, reference, record["epoch_ns"])
    require(json.loads(json.dumps(expected)) == record["findings"]
            and reduce_record(record) == slot["coverage"], "v1 findings or coverage")
    return record


def interval(earlier, later, info, directory):
    """Only the earlier file is emitted between these two free readings."""
    a, b = (r["raw"]["filesystem"] for r in (earlier, later))
    pair = filesystem_pair(a, b, (earlier["start_ns"], earlier["end_ns"]),
                           (later["start_ns"], later["end_ns"]))
    if "available_loss" not in pair:
        return pair
    loss = pair["available_loss"]
    if (a["identity"]["directory"] != directory or info.st_nlink != 1
            or [os.major(info.st_dev), os.minor(info.st_dev)] != directory[:2]
            or not natural(getattr(info, "st_blocks", None))):
        return dict(state="UNKNOWN", reason="allocation_metadata", available_loss=loss)
    if any(set(fs["allocated"]) != {"fixture"} or not natural(fs["allocated"]["fixture"])
           for fs in (a, b)):
        return dict(state="UNKNOWN", reason="fixture_walk", available_loss=loss)
    fixture = b["allocated"]["fixture"] - a["allocated"]["fixture"]
    observer = info.st_blocks * 512
    return dict(state="derived", available_loss=loss, fixture=fixture, observer=observer,
                logical=info.st_size, residual=loss - observer - fixture)


def replay_window(window, files, metadata, reference, directory):
    """One new model per window. Dispatch by deadline, publish only on completion."""
    require(isinstance(window, dict) and natural(window.get("start_ns"))
            and natural(window.get("rep")) and window.get("condition") in ("C", "D")
            and isinstance(window.get("slots"), list), "window shape")
    start = window["start_ns"]
    results, pairs = [], []
    previous = previous_info = None

    def select(tier, deadline, now):
        require(deadline == slot["scheduled_ns"] and now == record["start_ns"], "wrong slot")
        raw = record["raw"]
        return record["end_ns"], {k: raw[k] for k in GROUPS[tier] if k in raw}

    model = Model(start, reference, select)
    for i, slot in enumerate(window["slots"]):
        name = f'{window["rep"]}-{window["condition"]}-{i:02}.json'
        require(isinstance(slot, dict) and {"status", "index", "file", "coverage", "available"}
                <= slot.keys() and all(natural(slot.get(k)) for k in
                                       ("scheduled_ns", "start_ns", "end_ns", "epoch_ns", "bytes"))
                and name in files and name in metadata, "missing slot fields or file")
        require(slot["status"] == "completed" and slot["index"] == i
                and slot["scheduled_ns"] == start + i * SECOND and slot["file"] == name,
                "incomplete or misplaced slot")
        record = observation(files[name], window, slot, reference, previous)
        epoch = record["epoch_ns"]
        tick = model.tick(record["start_ns"], epoch, "derived-linux")
        ready = model.view(record["end_ns"], epoch + record["duration_ns"])
        results.append(dict(file=name, costs=record["costs"], gap_ns=record["gap_ns"],
                            interval_ns=record["interval_ns"], epoch_ns=epoch,
                            tick=tick, completed=ready))
        if previous and window["condition"] == "D":
            pairs.append(dict(interval(previous, record, previous_info, directory),
                              earlier=results[-2]["file"], later=name))
        previous, previous_info = record, metadata[name]
    return results, pairs


def replay():
    require(Path.cwd() == Path(__file__).resolve().parents[4], "run from repository root")
    files, metadata = sealed(ROOT, DIGEST, 307)
    summary, receipt = (decode(files[k + ".json"]) for k in ("summary", "receipt"))
    require(summary["schema"] == "nsk.k4.calibration.v1" and summary["source"] == "linux"
            and summary["termination"] == receipt["termination"] == "complete"
            and summary["clock_consistent"] is True and len(summary["windows"]) == 16,
            "incomplete calibration")
    info = ROOT.stat()
    directory = [os.major(info.st_dev), os.minor(info.st_dev), info.st_ino]
    rows, pairs, coverage, errors = [], [], Counter(), Counter()
    windows = []
    for i, window in enumerate(summary["windows"]):
        condition = ORDER[i // 4][i % 4]
        require(window["condition"] == condition and window["rep"] == i // 4 + 1
                and window["finished"] and len(window["slots"]) == (0 if condition == "A" else 30),
                "window layout")
        for slot in window["slots"]:
            require(slot["status"] == "completed", "incomplete slot")
            coverage.update(slot["coverage"]["counts"])
            errors.update(slot["coverage"]["errors"])
        windows.append(dict(rep=window["rep"], condition=condition,
                            evidence={"A": "unobserved", "B": "summary"}.get(condition, "raw"),
                            slots=len(window["slots"]), start_ns=window["start_ns"],
                            end_ns=window["end_ns"],
                            boundary_loss=window["free_start"] - window["free_end"]))
        if condition in "CD":
            derived, intervals = replay_window(window, files, metadata, summary["host_pid_ns"],
                                                directory)
            rows.extend(derived)
            pairs.extend(intervals)
    paired = [p for p in pairs if p["state"] == "derived"]
    totals = {k: sum(p[k] for p in paired) if paired else None for k in
              ("available_loss", "fixture", "observer", "logical", "residual")}
    return dict(source="derived", windows=windows, rows=rows, intervals=pairs, totals=totals,
                residuals=Counter(p["residual"] for p in paired),
                missing=Counter(p["reason"] for p in pairs if "reason" in p),
                coverage=coverage, errors=errors,
                maintenance=Counter(r["completed"]["maintenance"]["state"] for r in rows),
                expensive=Counter(r["tick"]["decisions"]["expensive"] for r in rows))
