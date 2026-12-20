"""Offline Acquisition 03 correspondence. No output files or runtime entry points."""
from bisect import bisect_left
from collections import Counter
import csv
import json

from .. import shutdown, verify
from . import w4c_window as window, writer_proc
from .w5a_recorder import BAG, EVIDENCE, RUN, TRACE, check, extract, seals


def unique(items):
    result = {}
    for key, value in items:
        check(key not in result, f"ambiguous key {key}")
        result[key] = value
    return result


def chronology(epoch, bounds):
    if bounds is None:
        return "unbounded"
    lo, hi = bounds
    if epoch > hi:
        return "after"
    if epoch < lo:
        return "before"
    return "overlap"


def registered(rows):
    bounds = window.window(rows)
    print("window", bounds)
    gate, decl = window.tolerance()
    tf = [(s, r) for r, s in rows["tf4"]]
    arrivals = verify.r10(tf, rows["clock"], bounds["sim_lo"], bounds["sim_hi"], gate)
    native, clock = verify.read_bag(BAG)
    check(clock == rows["clock"] and native == arrivals, "native reader R10 disagreement")
    check([a["stamp_ns"] for a in arrivals] == list(window.grid(bounds, "pose")), "R10 exposure")
    with (EVIDENCE / "arrivals.csv").open() as f:
        for a, saved in zip(arrivals, csv.DictReader(f), strict=True):
            check(all(str(v) == saved[k] for k, v in a.items()), f"arrival {a['stamp_ns']}")
    crossed = [a for a in arrivals if a["over"]]
    report = json.loads(TRACE.with_suffix(".report.json").read_bytes())
    check(report["run"] == RUN and report["simulation_resets"] == 0
          and report["r10"]["samples"] == len(arrivals)
          and report["r10"]["crossings"] == len(crossed), "sealed trace report")
    print("original issues", report["issues"])
    for a, event in zip(crossed, report["r10"]["windows"], strict=True):
        check(all(event["crossing"][k] == v for k, v in a.items()), "reported crossing")
        i = bisect_left(clock, (a["recv_ns"],))
        bracket = clock[i-1:i+1]
        check([list(c) for c in bracket] == event["clock_bracket_ns"], "clock bracket")
        print("bracket", a["stamp_ns"], bracket)
    print("R10", gate, decl, len(arrivals), "first", arrivals[0], "crossings", crossed)
    return bounds, unique((a["stamp_ns"], a) for a in arrivals)


def writers(bounds):
    acq = json.loads((EVIDENCE / "acquisition.json").read_bytes())
    check(acq["trace"] == str(TRACE.resolve()), "unexpected archived trace path")
    report = shutdown.audit(EVIDENCE)
    check(not report["issues"] and report == json.loads((EVIDENCE / "shutdown.json").read_bytes()),
          "shutdown discrepancy")
    print("leaders", acq["leaders"], acq["leader_exit"])
    events, cals = {}, {}
    for role, labels in shutdown.WRITERS.items():
        pid = report["children"][role]["pid"]
        check(pid == acq["pids"][role], role)
        for label in labels:
            w = verify.read_writer(TRACE / f"{label}-{pid}.csv", RUN)
            key = w.stream+w.stage
            data = events[key] = unique((s, t) for _, s, t in w.events)
            cals[key] = w.cal
            counts = window.coverage(list(data), bounds, w.stream)
            print(label, pid, len(data), counts, "attempts/loss/cal loss", w.attempted, w.dropped,
                  w.cal_dropped, "pairs", len(w.cal.pairs), "steps", w.cal.steps,
                  "unbounded", sum(w.cal.wall(t) is None for t in data.values()),
                  "final", w.cal.pairs[-1])
    print("next B after last pose P calibration ns",
          events["poseB"][max(events["poseB"])]-cals["poseP"].pairs[-1][2])
    for stream in verify.STREAMS:
        e, b, p = (events[stream+k] for k in verify.STAGES)
        print(stream, "E without B", sorted(e.keys()-b.keys()), "E without P", sorted(e.keys()-p.keys()))
        check(p.keys() <= b.keys() <= e.keys() and all(e[s] <= b[s] for s in b)
              and all(b[s] <= p[s] for s in p), stream + " chronology")
    return events, cals, acq


def publications(stamps, taps, cals, arrivals, bounds):
    pose = unique((s, p) for _, s, p in stamps["pose"])
    tf = {s for _, s, _ in stamps["tf4"]}
    print("pose without TF", sorted(pose.keys()-tf), "TF without pose", sorted(tf-pose.keys()))
    commands = stamps["cmd"]
    for key in ("clock", "pose", "tf4"):
        prefix = "pose" if key == "tf4" else key
        totals, registered_counts = Counter(), Counter()
        for log, sim, pub in stamps[key]:
            statuses = {}
            limits = {}
            for stage in verify.STAGES:
                name = prefix+stage
                if sim not in taps[name]:
                    statuses[stage] = "missing"
                    continue
                wall = cals[name].wall(taps[name][sim])
                statuses[stage] = chronology(pub, wall)
                if wall:
                    limits[stage] = (pub-wall[1], pub-wall[0])
                if stage == "P":
                    statuses["log_vs_P"] = chronology(log, wall)
            if key == "tf4":
                statuses["pose_pub"] = ("missing" if sim not in pose else
                                        chronology(pub, (pose[sim], pose[sim])))
            statuses["all_after"] = all(statuses[k] == "after" for k in verify.STAGES)
            totals.update(statuses.items())
            if bounds["sim_lo_ns"] <= sim <= bounds["sim_hi_ns"]:
                registered_counts.update(statuses.items())
            if sim in arrivals and arrivals[sim]["over"]:
                print(key, sim, "log/pub", log, pub, "lag", log-pub, "pub minus taps", limits)
                if key == "tf4":
                    cmd, _, sent = min(commands, key=lambda x: abs(log-x[0]))
                    print("TF minus pose pub", pub-pose[sim], "nearest cmd log offset/lag", cmd-log, cmd-sent)
        print(key, "all", totals, "registered", registered_counts)
        print(key, "stamp range", stamps[key][0][1], stamps[key][-1][1])


def receiver(stream, pid, threads):
    rows = csv.reader(stream)
    check(next(rows, []) == "stage stamp_ns lo_ns hi_ns tid batch".split(), "receiver header")
    data = {"R": {}, "D": {}}
    tids, last = {}, Counter()
    for kind, *fields in rows:
        check(len(fields) == 5, "receiver width")
        if kind == "F":
            attempted, lost, other, owner, reserved = map(int, fields)
            check(owner == pid and lost == reserved == 0 and other >= 0
                  and attempted == sum(map(len, data.values())) and next(rows, None) is None,
                  "receiver footer")
            check(data["R"] and list(data["R"]) == list(data["D"]), "receiver correspondence")
            print("receiver", tids, attempted, lost, other)
            return data
        s, lo, hi, tid, batch = map(int, fields)
        check(kind in data and tid == tids.setdefault(kind, tid) and str(tid) in threads
              and (threads[str(tid)] == "ZMQbg/IO/0") == (kind == "R"), "receiver thread")
        series = data[kind]
        check((not series or s > next(reversed(series))) and last[kind] <= lo <= hi,
              "ambiguous or reversed receiver event")
        # A03 has one K4 item per flush. Never apply the single-item cap to shared batches.
        check(batch == len(series)+1 if kind == "R" else batch == 0 and lo == hi, "batch or D")
        series[s] = (lo, hi, batch)
        last[kind] = hi
    raise ValueError("missing receiver footer")


def bindings(lines, pid, provider):
    # The historical gate searched within LD_DEBUG text. Retain the distinction
    # between a visible reference and a whole line matching the W1 grammar.
    refs, irregular = set(), []
    for i, line in enumerate(lines, 1):
        for match in writer_proc.BINDING.finditer(line):
            owner, source, target, symbol = match.groups()
            if not source.endswith(b"/libgz-transport13.so.13"):
                continue
            check(int(owner) == pid and target.decode() == provider, "binding owner/provider")
            refs.add((source.decode(), target.decode(), symbol.decode()))
            if not writer_proc.BINDING.fullmatch(line.rstrip()):
                irregular.append(i)
    return refs, irregular


def passive(acq):
    gate = json.loads((EVIDENCE / "receiver-gate.json").read_bytes())
    pid = gate["pid"]
    check(pid == acq["pids"]["pose_bridge"] and gate["parent"] == acq["leaders"]["sim"]
          and not gate["injection"] and not gate["scheduler_sampler"], "receiver identity")
    snapshot = json.loads((EVIDENCE / "processes.json").read_bytes())
    bridge, = (r for r in snapshot["processes"] if r["pid"] == pid)
    provider = gate["objects"]["parameter_bridge"]["path"]
    check(bridge["argv"] == [provider, *gate["topics"]], "bridge routes")
    with (EVIDENCE / f"bindings.{pid}").open("rb") as f:
        refs, irregular = bindings(f, pid, provider)
    expected = set(map(tuple, gate["transport_bindings"]))
    check(expected <= refs and writer_proc.REQUIRED <= {r[2] for r in refs}, "binding evidence")
    print("bindings gate/final", len(expected), len(refs), "additional",
          sorted(r[2] for r in refs-expected), "noncanonical lines", irregular)
    path = EVIDENCE / "receiver" / f"receiver-{pid}.csv"
    check(list(path.parent.iterdir()) == [path], "receiver file set")
    with path.open() as f:
        return receiver(f, pid, gate["threads"])


def intervals(e, lo, hi, d, b, p):
    check(e <= lo <= hi and lo <= d <= b <= p and e < b, "receiver causality")
    cap = min(hi, d)
    return dict(ER_lo=lo-e, ER_hi=cap-e, RD_lo=d-cap, RD_hi=d-lo, DB=b-d, EB=b-e, BP=p-b)


def correspondence(taps, rd, arrivals):
    keys = list(taps["poseE"])
    check(keys == list(rd["R"]) and arrivals.keys() <= rd["R"].keys(), "missing receiver keys")
    overlaps = joined = previous = 0
    episodes = []
    was_over = False
    shares = []
    with (EVIDENCE / "receiver-all.csv").open() as f:
        for s, saved in zip(keys, csv.DictReader(f), strict=True):
            check(int(saved["stamp_ns"]) == s and saved["in_window"] == str(s in arrivals), "membership")
            missing = [k for k in taps if s not in taps[k]]
            if missing:
                check(s not in arrivals and saved["status"].startswith("indeterminate"), "incomplete join")
                print("incomplete", s, missing)
                continue
            e, b, p = (taps["pose"+stage][s] for stage in verify.STAGES)
            lo, hi, batch = rd["R"][s]
            d = rd["D"][s][0]
            check(previous <= d, "dispatch order")
            previous = p
            delta = intervals(e, lo, hi, d, b, p)
            delta["clockEB"] = taps["clockB"][s]-taps["clockE"][s]
            for k in verify.STAGES:
                delta["sep"+k] = taps["pose"+k][s]-taps["clock"+k][s]
            actual = dict(E=e, R_lo=lo, R_hi=hi, visibility_hi=min(d, hi), D=d, B=b, P=p,
                          overlap=hi >= d, batch=batch, batch_n=1, status="joined")
            actual.update({k+"_ms": v/1e6 for k, v in delta.items()})
            if s in arrivals:
                a = arrivals[s]
                overlaps += hi >= d
                actual.update(age_sim_ms=a["age_ms"], over=a["over"])
                if a["over"]:
                    if not was_over:
                        episodes.append([])
                    episodes[-1].append(s)
                    shares.append(delta["RD_lo"]/delta["EB"])
                    print("crossing", s, delta, "minimum fraction", shares[-1])
                was_over = a["over"]
            check(all(saved[k] == str(v) for k, v in actual.items()), f"receiver disagreement {s}")
            joined += 1
    audit = json.loads((EVIDENCE / "receiver-audit.json").read_bytes())
    check(audit["episodes"] == episodes and audit["all"]["status"]["joined"] == joined
          and audit["registered"]["status"] == {"joined": len(arrivals)}
          and audit["registered"]["overlaps"] == overlaps, "receiver summary")
    print("episodes", episodes)
    print("joined", joined, "registered overlaps", overlaps, "minimum", min(shares, default=None))


def main():
    seals()
    rows, stamps = extract()
    bounds, arrivals = registered(rows)
    taps, cals, acq = writers(bounds)
    publications(stamps, taps, cals, arrivals, bounds)
    correspondence(taps, passive(acq), arrivals)
    print("authorization=BLOCK launch_eligible=False execution=NOT_STARTED")


if __name__ == "__main__":
    main()
