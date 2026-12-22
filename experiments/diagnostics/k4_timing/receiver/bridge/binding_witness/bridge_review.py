"""Reconstruct the experiment from external anchors, parent observations and raw bytes."""
import os
from pathlib import Path
import re
import stat

from ....supervisor.writer_proc import mappings
from . import bridge_contract as c, bridge_journal as j, bridge_measure as measure
from .bridge_contract import NS, ORDER, canonical, require, sha, si


def load(path):
    raw = si.read(path)
    value = si.decode(raw)
    require(canonical(value) == raw, "noncanonical evidence")
    return value


def inventory(folder, exclude=()):
    si.directory(folder)
    files = {}
    total = 0
    for p in sorted(folder.rglob("*")):
        name = str(p.relative_to(folder))
        s = p.lstat()
        require(s.st_uid == os.getuid() and s.st_dev == folder.stat().st_dev, "ownership")
        if stat.S_ISDIR(s.st_mode):
            files[name+"/"] = None
            continue
        require(stat.S_ISREG(s.st_mode) and s.st_nlink == 1 and s.st_size <= 8 << 20, "file type/size")
        total += s.st_size
        require(total <= c.TOTAL_BYTES, "pilot size")
        if name not in exclude:
            files[name] = [s.st_size, sha(si.read(p))]
    return files


def membership(files, pid, trace):
    ros, = [name for name in files if re.fullmatch(rf"roslogs/parameter_bridge_{pid}_\d+\.log", name)]
    want = {ros, "roslogs/", "service/", trace+"/", "spec.json", "native.json", "emissions.csv",
            "bridge.log", "publish.log", "before.bin", "drain.bin", "final.bin",
            "ready.maps", "active.maps", "publisher.maps", "stop.maps",
            f"{trace}/pose-B-{pid}.csv", f"{trace}/pose-P-{pid}.csv", f"{trace}/receiver-{pid}.csv"}
    want.update("service/"+s for s in ("boundary", "footer", "callbacks.bin", "samples.bin"))
    require(files.keys() == want, "unexpected or missing files")
    size = sum(v[0] for v in files.values() if v)
    require(size <= c.ARM_BYTES, "arm budget")
    return size, ros


def routes(log, argv):
    expected = []
    for arg in argv[1:]:
        topic, ros, gz = re.split(r"[@\[]", arg)
        left = f"{topic} ({gz})"
        right = f"{topic} ({ros})"
        expected.append(f"Creating GZ->ROS Bridge: [{left} -> {right}] (Lazy 0)")
        if arg.count("@") == 2:
            expected.append(f"Creating ROS->GZ Bridge: [{right} -> {left}] (Lazy 0)")
    return [s[s.index("Creating "):] for s in log.splitlines() if "Creating " in s] == expected


def maps(raw, objects):
    def stem(path):
        return Path(path).name.split(".so")[0]

    names = {stem(obj["path"]) for obj in objects}
    observed = mappings(raw, names | {"bridge_audit", "parameter_bridge", "publish",
                                      "libros_gz_bridge", "libk4_timing"})
    require(observed.keys() == names, "loaded object membership")
    for obj in objects:
        dev, ino = obj["identity"][:2]
        path = obj["path"]
        require(observed[stem(path)] == {(path, os.major(dev), os.minor(dev), ino)}, "mapped identity")
        segments = []
        for line in raw.splitlines():
            parts = line.split(maxsplit=5)
            if len(parts) != 6:
                continue
            if (int(parts[4]) == ino and tuple(int(x, 16) for x in parts[3].split(":")) ==
                    (os.major(dev), os.minor(dev))):
                require(parts[5] == path, "mapped alias")
                segments.append(parts)
        require(sum(int(f[2], 16) == 0 for f in segments) == 1 and
                sum("x" in f[1] for f in segments) == 1, "duplicate or incomplete mapping")


def process(m, role, spec, owner, obs, pid, raw):
    require(set(obs) == {"pid", "parent", "birth", "exe", "env", "threads", "children",
                         "argv", "affinity", "policy", "nice", "at"} and
            all(type(obs[k]) is int for k in ("pid", "parent", "birth", "policy", "nice", "at"))
            and obs["pid"] == pid and obs["parent"] == owner["parent"] and obs["birth"] > 0 and
            obs["exe"] == spec[role]["argv"][0] and obs["argv"] == spec[role]["argv"] and
            obs["env"] == spec[role]["env"] and str(pid) in obs["threads"] and
            0 < len(obs["threads"]) <= c.MAX_TASKS and not obs["children"] and
            obs["affinity"] == owner["affinity"] and obs["policy"] == obs["nice"] == 0,
            "owned process or launch configuration")
    maps(raw, c.identities(m, role, spec["label"].endswith("B")))


def wait(row, seconds, signals):
    require(set(row) == {"pid", "waited", "start", "end", "status", "code", "signals",
                         "user_us", "system_us", "cpu_us"} and
            all(type(v) is int for k, v in row.items() if k != "signals") and
            row["pid"] == row["waited"] > 0 and row["status"] == row["code"] == 0 and
            0 < row["start"] < row["end"] <= row["start"]+seconds*NS and
            min(row["user_us"], row["system_us"]) >= 0 and
            0 < row["cpu_us"] == row["user_us"]+row["system_us"] <= 60_000_000 and
            canonical(row["signals"]) == canonical(signals), "native wait, CPU, deadline or signal")


def resource_check(phase, free, tasks, size, total):
    require(all(type(n) is int and n >= 0 for n in (free, tasks, size, total)) and
            phase in ("prelaunch", "active", "teardown") and
            c.storage.decision(free, phase) in ("launch", "continue", "monitor") and
            tasks <= c.MAX_TASKS and size <= c.ARM_BYTES and size <= total <= c.TOTAL_BYTES,
            "resource or storage refusal")


def resources(row):
    samples = row["resources"]
    last = 0
    for t, phase, free, tasks, size, total in samples:
        resource_check(phase, free, tasks, size, total)
        require(type(t) is int and t >= last and
                (tasks == 0 if phase != "active" else tasks > 0), "resource history")
        last = t
    phases = [p for _, p, *_ in samples]
    releases = [s for s in samples if row["before"] <= s[0] <= row["publish"]["start"]]
    require(phases[0] == "prelaunch" and phases[-1] == "teardown" and
            set(phases[1:-1]) == {"active"} and samples[0][0] <= row["bridge"]["start"] and
            samples[-1][0] >= row["bridge"]["end"] and
            releases and releases[-1][2] >= c.storage.LAUNCH and
            any(row["publish"]["start"] < s[0] < row["publish"]["end"] for s in samples) and
            any(row["sigint"] <= s[0] <= row["bridge"]["end"] for s in samples), "resource coverage")


def assess(folder, label, m, owner):
    spec = c.spec(m, label)
    require(canonical(load(folder/"spec.json")) == canonical(spec), "arm configuration")
    row = load(folder/"native.json")
    result = dict(findings={}, metrics={})
    issues = result["findings"]
    metrics = result["metrics"]

    def check(category, fn):
        try:
            return fn()
        except Exception as exc:
            issues[category] = f"{type(exc).__name__} {exc}"
            return None

    def files():
        size, ros = membership(inventory(folder), row["bridge"]["pid"], spec["trace"])
        metrics["bytes"] = size
        argv = spec["bridge"]["argv"]
        raw = si.read(folder/"bridge.log")
        prefix = raw[:row["ready_size"]]
        require(len(prefix) == row["ready_size"] and sha(prefix) == row["ready_hash"] and
                routes(prefix.decode(), argv) and routes(raw.decode(), argv) and
                routes((folder/ros).read_text(), argv) and b"[ERROR]" not in raw and
                b"cannot be loaded" not in raw and raw.count(b"signal_handler(SIGINT/SIGTERM)") == 1,
                "routes, readiness prefix or bridge log")

    def native():
        b, p = row["bridge"], row["publish"]
        require(all(type(row[k]) is int for k in
                    ("startup", "before_begin", "before", "drain_begin", "drain", "sigint")),
                "native clocks")
        wait(b, 60, [[row["sigint"], 2]])
        wait(p, 20, [])
        require(len({b["pid"], p["pid"], owner["parent"]}) == 3 and
                b["start"] <= row["startup"] <= row["ready"]["at"] <= row["before_begin"] <= row["before"] <=
                b["start"]+15*NS and row["before"] <= p["start"] and
                p["start"]+NS <= row["publisher"]["at"] <=
                row["active"]["at"] < p["end"] <= row["stop"]["at"] <= row["drain_begin"] <= row["drain"] <=
                row["sigint"] < b["end"] <= row["sigint"]+15*NS, "native chronology")
        metrics.update(startup=row["startup"]-b["start"], readiness=row["ready"]["at"]-b["start"],
                       shutdown=b["end"]-row["sigint"], wall=b["end"]-b["start"],
                       cpu=b["cpu_us"]*1000, publisher_wall=p["end"]-p["start"],
                       publisher_cpu=p["cpu_us"]*1000)
        result["interval"] = [row["resources"][0][0], row["resources"][-1][0]]

    def identity():
        for tag in ("ready", "publisher", "active", "stop"):
            role = "publish" if tag == "publisher" else "bridge"
            process(m, role, spec, owner, row[tag], row[role]["pid"], (folder/(tag+".maps")).read_text())
        require(row["ready"]["birth"] == row["active"]["birth"] == row["stop"]["birth"],
                "changed process generation")

    def journal():
        b = row["bridge"]
        header = j.initial(spec["token"], owner["parent"], b["pid"])
        snaps = [(row[tag+"_begin"], row[tag], si.read(folder/(tag+".bin")))
                 for tag in ("before", "drain")]
        snaps.append((b["end"], b["end"], si.read(folder/"final.bin")))
        witness = j.reconcile(snaps, header, j.expected(m), label.endswith("B"), b["start"], b,
                              row["ready"]["at"])
        if label.endswith("B"):
            require(witness["first_close"] >= row["sigint"], "witness lifetime")
            witness["quorum_latency"] = witness["quorum"] - b["start"]
            witness["after_release"] = witness["quorum"] >= row["publish"]["start"]
        return witness

    if set(row) != {"errors", "resources", "exports", "bridge", "publish", "startup", "ready_size",
                    "ready_hash", "ready", "before_begin", "before", "publisher", "active", "stop",
                    "drain_begin", "drain", "sigint"}:
        issues["history"] = "missing or unexpected native fields"
    if row.get("errors") != []:
        issues["supervision"] = row.get("errors", "missing status")
    check("verification", files)
    check("teardown", native)
    check("resources", lambda: resources(row))
    check("identity", identity)
    result["witness"] = check("binding", journal)
    if not label.endswith("B"):
        result["provider"] = "unobserved"
    elif any(k in issues for k in ("identity", "binding", "teardown", "verification", "history")):
        result["provider"] = "unverified"
    else:
        result["provider"] = m["objects"]["bridge_exe"]
    emitted = check("communication", lambda: measure.emissions(folder, row["publish"]))
    calls = check("callback_delivery", lambda: measure.callbacks(folder))
    instruments = check("instrumentation", lambda: measure.instrumentation(folder, spec, row))
    if instruments and result["witness"] and label.endswith("B"):
        first_read = instruments[3]["D"][0][1]
        if result["witness"]["first"]["zmq_msg_recv"] > first_read:
            issues["binding"] = "first receive binding after receiver D"
            result["provider"] = "unverified"
    if emitted:
        result["emissions"] = len(emitted)
    if calls:
        result["callbacks"] = len(calls)
    if emitted and calls and instruments:
        data = check("timing", lambda: measure.timing(row, emitted, calls, instruments))
        if data:
            metrics.update(data.pop("metrics"))
            result["service"] = data
            if label.endswith("B") and result["witness"]:
                witness = result["witness"]
                witness["relative_to_first_K4"] = witness["quorum"]-emitted[0]
                witness["later_K4_after_quorum"] = sum(t > witness["quorum"] for t in emitted[1:])
    else:
        issues["timing"] = "incomplete emission, callback or instrumentation evidence"
    return result


def verify(root, manifest, receipt_sha):
    path = root/"receipt.json"
    require(sha(si.read(path)) == receipt_sha, "external receipt")
    receipt = load(path)
    require(set(receipt) == {"inventory", "error", "reports"} and
            receipt["inventory"] == inventory(root, {"receipt.json"}), "receipt disagreement")
    op = load(root/"operation.json")
    require(set(op) == {"manifest", "parent", "affinity"} and type(op["parent"]) is int and
            op["parent"] > 0 and op["affinity"] and op["affinity"] == sorted(set(op["affinity"])) and
            canonical(op["manifest"]) == canonical(manifest), "operation mismatch")
    labels = [label for label in ORDER if (root/label).exists()]
    require({p.name for p in root.iterdir()} == {*labels, "operation.json", "receipt.json"} and
            labels == ORDER[:len(labels)], "experiment membership")
    arms = {}
    last = 0
    for label in labels:
        arm = arms[label] = assess(root/label, label, manifest, op)
        require(canonical(arm) == canonical(receipt["reports"][label]), "contradictory report")
        if arm["findings"]:
            require(label == labels[-1], "continued after failure")
        else:
            require(last <= arm["interval"][0], "overlapping arms")
            last = arm["interval"][1]
    require(receipt["reports"].keys() == arms.keys() and
            inventory(root, {"receipt.json"}) == receipt["inventory"] and
            sha(si.read(path)) == receipt_sha, "unstable evidence")
    complete = receipt["error"] is None and labels == ORDER and all(not a["findings"] for a in arms.values())
    result = dict(complete=complete, error=receipt["error"], arms=arms, r10_available=False)
    if complete:
        result["paired"] = measure.paired(arms)
        result["quorum_latency"] = measure.distribution(
            arms[label]["witness"]["quorum_latency"] for label in ORDER if label.endswith("B"))
    return result
