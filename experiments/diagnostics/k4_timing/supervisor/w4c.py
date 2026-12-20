"""W4c review of one serialized synthetic rehearsal, under its retained W4b custody."""
from io import BytesIO
from pathlib import Path

from .. import shutdown
from . import admission, evidence, wrapper, wrapper_files as wf, writer_proc
from . import w4c_streams as streams, w4c_window as window
from .reservation_fs import LOCKS, RUN, require
from .review_plan import canonical
from .static_inputs import decode, sha
from .w4c_fixture import DECODED, EXTRACT, OFFSET, ROUTES, SPEC, STREAMS
from .wrapper_runtime import ORDER, Runtime, w1

TAPS = tuple(s+"-"+k for s in ("pose", "clock") for k in "EBP")
PUBLICATIONS = {name: name+"_publication" for name in window.TOPICS.values()}
DOMAINS = ("custody", "integrity", "acquisition", "recorder", "processes", "bindings", "shutdown",
           "decoded", "window", "timeline", "r10", *PUBLICATIONS.values(), *TAPS, "traces",
           "boundary", "receiver", "footer", "callbacks", "samples", "sequence", "cutoff", "terminal")


def provenance(rt, journal):
    require(type(rt) is Runtime and type(journal) is wrapper.Journal
            and journal.files is rt.files and journal.result is rt.result, "fixture only")
    rt.validate(rt.plan)
    handle = rt.files.handle
    require(rt.plan["operation"] == handle._operation == journal.launch["consumption"]["operation"]
            and rt.plan["run"] == RUN and journal.marker == handle._consumption()
            and rt.files.read(evidence.SPENT) == canonical(evidence._reference(journal.marker))
            and rt.result.source == "synthetic" and rt.result.authorization == admission.BLOCK
            and rt.result.launch_eligible is False and rt.result.execution == "NOT_STARTED",
            "operation or authority drift")


def integrity(rt, journal):
    files, r = rt.files, rt.result
    raw = files.read(evidence.FINAL)
    require(sha(raw) == r.digest == r.durable[evidence.FINAL], "detached final digest")
    index = decode(raw)["data"]
    journal.check_bundle(index)
    expected = {key: files.digest(key) for key in files.hashes if key != evidence.FINAL}
    require(raw == wrapper.envelope(journal.ref, evidence.FINAL, index)
            and index["members"] == expected, "wrapper index")
    require(files.bulk.keys() == set(STREAMS) and files.bulk.items() <= expected.items(),
            "missing substantive streams")
    require(files.read(evidence.TEARDOWN) == wrapper.envelope(journal.ref, evidence.TEARDOWN, r.teardown)
            and r.teardown["operation"] == rt.plan["operation"] and r.teardown["run"] == RUN,
            "teardown identity")


def acquisition(rt):
    record = decode(rt.files.read(wf.ACQ))
    require(canonical(record) == canonical(rt.result.record)
            and all(record[k] == rt.plan[k] for k in
                    ("run", "trace", "bag", "commands", "role_env", "topics_before_explore"))
            and record["attempt"] is None and record["robot"] == 4 and record["engine_seed"] == 0
            and record["subscriptions_before_explore"] == len(record["topics_before_explore"]) == 26
            and record["stop_epoch"] == record["goal1_epoch"] + 1230/.90
            and record["status"] == "complete" and record["exit_code"] == 0
            and not record.get("acquisition_error"), "incomplete or contradictory acquisition")


def recorder(rt):
    r = rt.result
    flush = wrapper.recorder(r.record, rt.files)
    require(flush == r.teardown["recorder"] and flush["consistent"] and flush["flush"] is True
            and flush["started"] and flush["log"] and flush["metadata"] and not flush["prebag"]
            and flush["open_mcap"] == [str(Path(rt.plan["bag"]) / Path(wf.MCAP).name)],
            "recording or flush unverified")


def processes(rt, journal):
    w, projection = journal.prefix()
    r = rt.result
    require(w and not w["failure"] and canonical(w) == canonical(r.writer) ==
            canonical(journal.audit.evidence) and r.record["pids"] == w1.PIDS
            and w["leader"]["pid"] == r.record["leaders"]["sim"] == w1.LEADER,
            "writer disagreement")
    require(rt.files.read(evidence.PROCESSES) == canonical(dict(
        projection, schema=wrapper.SCHEMA, launch_sha256=journal.ref)), "process projection")
    for role, pid in w1.PIDS.items():
        row = w["roles"][role]
        require(w["births"][role]["pid"] == pid and row["ppid"] == w1.LEADER, "writer parent")
        for key, expected in journal.audit.objects[role].items():
            path = Path(expected["path"])
            require(path.is_relative_to(rt.model) and row["objects"][key] ==
                    dict(expected, **writer_proc.stamp(writer_proc.regular(path)))
                    and w1.fingerprint(path) == expected, "final object " + key)
    pose = w["roles"]["pose_bridge"]
    require(pose["receiver"]["file_id"] == writer_proc.file_id(rt.files.lease.verify(wf.RECEIVER))
            and pose["receiver"]["path"] == str(Path(rt.plan["trace"]) / Path(wf.PARTIAL).name),
            "receiver substitution")
    require(pose["argv"] == rt.plan["writers"]["bridge_after_exec"]
            and (not rt.files.streams or pose["argv"][1:] == ROUTES), "shared route identity")


def bindings(rt, journal):
    files, w = rt.files, rt.result.writer
    raw = files.read(wf.BINDINGS)
    pose = w["roles"]["pose_bridge"]
    transport = pose["objects"]["libgz-transport13"]["path"]
    trusted = journal.audit.objects["pose_bridge"]
    require(transport == trusted["libgz-transport13"]["path"] and pose["exe"] == trusted["exe"]["path"]
            and pose["pid"] == w1.PIDS["pose_bridge"], "binding objects")
    require(writer_proc.stamp(files.lease.verify(wf.BINDINGS)) == w["bindings"]["stat"],
            "final binding identity")
    for line in raw.splitlines():
        match = writer_proc.BINDING.fullmatch(line)
        require(match and match[2].decode() == transport, "unexpected Transport source")
        require(int(match[1]) == pose["pid"] and match[3].decode() == pose["exe"],
                "binding PID or provider")
    for entry in w["binding_history"]:
        obs = entry["observation"]
        prefix = raw[:obs["stat"]["size"]]
        symbols = writer_proc.bindings(BytesIO(prefix), pose["pid"], Path(transport), pose["exe"])
        require(prefix.endswith(b"\n") and symbols == obs["symbols"]
                and obs["provider"] == pose["exe"] and obs["transport"] == transport
                and set(SPEC["bindings"]) <= set(symbols), "binding history")


def waits(rt):
    r = rt.result
    require(not r.shutdown.get("diagnostic_only") and r.teardown["shutdown_verifier"] == "passed"
            and decode(rt.files.read(wf.ACQ))["trace"] == rt.plan["trace"], "native waits unavailable")
    report = shutdown.audit(Path(rt.plan["evidence"]))
    require(report == r.shutdown and not report["issues"] and
            rt.files.read(wf.NATIVE) == wrapper.native_log(set()), "native starts or waits")
    for role, child in report["children"].items():
        birth = r.writer["births"][role]
        require(child["action"] == role and child["pid"] == birth["pid"]
                and child["ppid"] == birth["ppid"] == report["leader"]
                and r.teardown["native"][role] == dict(pid=birth["pid"],
                    started_ticks=birth["started_ticks"], returncode=0), "unbound native child")
    require(r.record["leader_exit"] == r.after_stop["leader_exit"] == dict.fromkeys(ORDER, 0)
            and r.after_stop["remaining"] == r.record["remaining"] == {k: [] for k in ORDER}
            and not r.after_stop["unresolved"] and not r.after_stop["conflicts"]
            and not r.record["teardown_errors"] and r.stops == list(ORDER)
            and r.record["observed_nonleaders"] == dict(sim=list(w1.PIDS.values()), record=[], explore=[]),
            "leader exit or remaining process")


def timeline(r, rows, limits, writers):
    start = round(r.record["goal1_epoch"] * window.NS)
    stop = round(r.record["stop_epoch"] * window.NS)
    require(all(start <= data[0][0] <= data[-1][0] <= stop for data in rows["timestamps"].values()),
            "outside recorder interval")
    final = r.space[-1]
    require(final["phase"] == "teardown" and final["epoch_ns"] - final["start_ns"] == OFFSET
            and stop-OFFSET <= limits["cutoff"] <= limits["joined"] <= final["end_ns"]
            and all(stop-OFFSET <= w.cal.pairs[-1][0] <= w.cal.pairs[-1][2] <= final["end_ns"]
                    for w in writers.values()), "outside virtual teardown")
    return dict(stop_epoch_ns=stop, teardown_end_ns=final["end_ns"], epoch_offset_ns=OFFSET)


def inspect(rt, journal):
    """Snapshot observations while W1 objects, private descriptors and both locks still exist."""
    checks, details = {}, {}

    def check(name, fn, *args):
        try:
            result = fn(*args)
        except (FileNotFoundError, KeyError, StopIteration) as error:
            checks[name] = ["MISSING", str(error) or "missing row"]
        except (OSError, SystemExit) as error:
            checks[name] = ["UNKNOWN", str(error)]
        except Exception as error:
            checks[name] = ["FAIL", f"{type(error).__name__}: {error}"]
        else:
            checks[name] = ["PASS"]
            return result

    report = dict(checks=checks, observations=details)
    check("custody", provenance, rt, journal)
    if checks["custody"] != ["PASS"]:
        return report
    r, files = rt.result, rt.files
    report.update(operation=rt.plan["operation"], launch_sha256=journal.ref,
                  final_sha256=r.digest, stream_bytes={k: files.lease.pins[k].st_size for k in files.bulk})
    check("integrity", integrity, rt, journal)
    check("acquisition", acquisition, rt)
    check("recorder", recorder, rt)
    check("processes", processes, rt, journal)
    check("bindings", bindings, rt, journal)
    check("shutdown", waits, rt)

    trace, evidence_dir = (Path(rt.plan[k]) for k in ("trace", "evidence"))
    directory = evidence_dir / "service"
    scratch = files.lease.arena.root / (RUN + "_scratch")

    def decoded():
        with (scratch / Path(DECODED).name).open() as source, (scratch / Path(EXTRACT).name).open("rb") as data:
            last = wf.JOURNAL[len(r.writer["samples"])-1]
            header = f"{RUN},{journal.ref},{r.durable[last]}\n"
            require(source.readline(len(header)+1) == header and data.read(len(header)) == header.encode(),
                    "decoded launch or W1 binding")
            return window.decode(source, data)

    rows = check("decoded", decoded)
    bounds = check("window", window.window, rows) if rows else None
    if bounds:
        details["window"] = bounds
        details["r10"] = check("r10", window.measure, rows, bounds)
        if details["r10"] and not details["r10"]["available"]:
            checks["r10"] = ["UNKNOWN", "incomplete interpolation or TF prehistory"]

    writers, counts = {}, {}
    details["writers"] = counts
    for role, keys in SPEC["trace_writers"].items():
        pid = w1.PIDS[role]
        for key in keys:
            w = check(key, streams.writer, trace / f"{key}-{pid}.csv", *key.split("-"), pid)
            if w:
                writers[key] = w
                counts[key] = dict(events=w.attempted, pairs=len(w.cal.pairs), drops=w.dropped,
                                   calibration_drops=w.cal_dropped)
    if rows:
        for key, domain in PUBLICATIONS.items():
            check(domain, streams.publication, key, rows["timestamps"], writers)
    if bounds and len(writers) == 6:
        details["six_tap_joins"] = check("traces", streams.joined, writers, rows, bounds, counts)
        if details["six_tap_joins"] and details["r10"]:
            streams.attach(writers, details["r10"])

    pid = w1.PIDS["pose_bridge"]
    threads = (r.writer or {}).get("roles", {}).get("pose_bridge", {}).get("threads", {})
    limits = check("boundary", streams.boundary, directory/"boundary", pid)
    if limits:
        details["boundary"] = limits
        if bounds and len(writers) == 6:
            details["timeline"] = check("timeline", timeline, r, rows, limits, writers)
        result = check("receiver", streams.receiver, evidence_dir/wf.RECEIVER, pid, threads, limits)
        if result:
            rx, ids = result
            details["threads"] = ids
            ids["sampler"] = check("footer", streams.footer, directory/"footer", pid, threads, limits, ids)
            calls = check("callbacks", streams.callbacks, directory/"callbacks.bin", ids["reader"], limits)
            sample = check("samples", streams.samples, directory/"samples.bin", ids["reader"], limits)
            details["samples"] = sample
            if calls and sample and bounds and all("pose-"+s in writers for s in "EBP"):
                details["sequence"] = check("sequence", streams.sequence, rx, calls, sample,
                                            writers, limits, bounds)
        if bounds and all(k in writers for k in ("clock-E", "pose-B", "pose-P")):
            details["cutoff"] = check("cutoff", streams.cutoff, writers, limits, bounds)
    check("terminal", files.check)
    return report


def finish(r, report):
    """Release can still veto qualification. Never erase observed ages or unknown exits."""
    checks = report.setdefault("checks", {})
    for key in DOMAINS:
        checks.setdefault(key, ["UNKNOWN", "prerequisite unavailable"])
    record = r.reservation
    released = (record.continuity == "verified" and not record.pending_release
                and all(ok for _, _, ok in record.release)
                and [k for k, action, _ in record.release if action == "unlock"] == list(reversed(LOCKS)))
    checks["release"] = ["PASS"] if released else ["UNKNOWN", "release or continuity unverified"]
    checks["lifecycle"] = ["PASS"] if r.complete else ["FAIL", "incomplete W4b"]
    details = report.setdefault("observations", {})
    details.update(births=(r.writer or {}).get("births", {}),
                   leader_exit=r.record.get("leader_exit", {}), native=r.shutdown,
                   after_stop=r.after_stop, recorder=r.teardown.get("recorder"))
    if not details.get("r10"):
        prebag = r.teardown.get("recorder", {}).get("prebag") is True
        details["r10"] = dict(available=False, samples=0 if prebag else None,
                              crossings=None, maximum_age_ms=None,
                              recv_exposure_ns=[])
    valid = all(value == ["PASS"] for value in checks.values()) and details["r10"]["available"]
    report.update(schema="nsk.k4.diagnostic.synthetic.v1", run=RUN, source="synthetic",
                  policy=admission.VERSION, authorization=admission.BLOCK, launch_eligible=False,
                  execution="NOT_STARTED", container_verified=False, serialization_verified=False,
                  failures=[vars(item) for item in r.failures], qualified=valid,
                  tail_cause="unassigned")
    return report
