"""Bounded W3b.4 comparison. Injectable entry points produce synthetic evidence only."""
from pathlib import Path

from . import storage
from .calibration import LIMIT_NS, reference
from .calibration_output import MAX_ROW, MIB, Stop, encode
from .calibration_stats import ORDER, SECOND
from .candidate_policy import visibility as assess_visibility
from .candidate_space import natural
from .comparison_adapter import Adapter, FULL, FREQUENT, check_record, frozen_view, tiers
from .comparison_output import HOST, Output, PREFERRED, RESERVE, SCHEMA, paired
from .comparison_stats import analysis, difference, report, usage, worker_costs
from .host_observer import failed, unit_signals

JOB_LIMIT = 5 * SECOND
GUARD = SECOND // 4
FINAL = 30 * SECOND


def reason(exc):
    return str(exc) if isinstance(exc, Stop) else type(exc).__name__


class Window:
    def __init__(self, run, generation, rep, condition):
        self.run, self.rt, self.out = run, run.rt, run.out
        self.names = tiers(condition)
        self.persist = condition in "CD"
        self.generation = generation
        self.warm = rep == 0
        self.length = 1 if self.warm else 30
        self.row = dict(generation=generation, rep=rep, condition=condition, finished=False,
                        slots=[dict(index=i, jobs={}) for i in range(self.length)])
        self.active, self.records, self.previous = {}, {}, {}
        self.sequence = 0
        self.last_endpoint = self.last_write = self.last_wake = None
        self.pool = run.pool()

    def schedule(self, slot, wake):
        due = slot["scheduled_ns"]
        self.sequence += 1
        slot["sequence"] = self.sequence
        if self.adapter:
            slot.update(self.adapter.tick(wake, self.rt.wall()))
        else:
            busy = FULL in self.active or self.previous.get(FULL, {}).get("receipt_ns", 0) > due
            decision = "missed" if busy or wake >= due + SECOND else "started"
            slot.update(wake_ns=wake, decisions={FULL: decision})
        slot.update(scheduler_gap_ns=difference(wake, self.last_wake), wake_lag_ns=wake-due)
        self.last_wake = wake
        self.records[due] = {}
        for tier, decision in slot["decisions"].items():
            if decision == "missed":
                self.run.fail("missed_slot")
            if decision != "started":
                continue
            dispatch = self.run.now()
            if tier in self.active or dispatch >= due + SECOND:
                raise Stop("dispatch_expired")
            token = [self.generation, tier, due]
            job = dict(tier=tier, generation=self.generation, scheduled_ns=due,
                       token=token, dispatch_ns=dispatch, status="dispatched")
            slot["jobs"][tier] = job
            self.active[tier] = slot
            self.pool.dispatch(tier, token, self.persist)
        self.flush(slot)

    def event(self, event):
        tier = event["tier"]
        slot = self.active.get(tier)
        if not slot or event["token"] != slot["jobs"][tier]["token"]:
            raise Stop("stale_reply")
        job = slot["jobs"][tier]
        due = job["scheduled_ns"]
        if event["event"] == "start" and job["status"] == "dispatched":
            start = event["start_ns"]
            if not job["dispatch_ns"] <= start <= self.run.now():
                raise Stop("clock_regression")
            previous = self.previous.get(tier, {})
            job.update(status="started", start_ns=start, jitter_ns=start-due,
                       dispatch_delay_ns=start-job["dispatch_ns"],
                       interval_ns=difference(start, previous.get("start_ns")),
                       gap_ns=difference(start, previous.get("end_ns")))
            if start >= due + SECOND:
                job.update(invalidated=True, status="late_start")
                raise Stop("late_start")
            return
        if event["event"] != "done" or job["status"] != "started":
            raise Stop("worker_protocol")
        begin, end, encoded, sent, receipt = (event[k+"_ns"] for k in
                                              ("begin", "end", "encoded", "sent", "receipt"))
        packet = event["packet_ns"]
        if not job["start_ns"] <= begin <= end <= encoded <= sent <= packet <= receipt <= self.run.now():
            raise Stop("clock_regression")
        if receipt - job["dispatch_ns"] >= JOB_LIMIT:
            job.update(timeout=True, status="timeout", invalidated=True)
            raise Stop("worker_timeout")
        record = event["record"]
        check_record(record, tier, self.run.source, self.run.ns, begin, end)
        self.sequence += 1
        job["sequence"] = self.sequence
        raw = record["raw"]
        job.update(begin_ns=begin, end_ns=end, receipt_ns=receipt, sent_ns=sent,
                   collection_ns=end-begin, end_to_end_ns=receipt-due,
                   encode_ns=encoded-end, handoff_ns=sent-encoded, ipc_ns=packet-sent,
                   packet_ns=packet, decode_ns=receipt-packet,
                   ipc_bytes=event["size"], calls=record["costs"], epoch_ns=record["epoch_ns"],
                   walk_ns=record["walk_ns"], timeout=raw.get("units", {}).get("error") == "timeout")
        if job["timeout"]:
            self.run.fail("query_timeout")
        # Count actual expensive reads once, independently of the order of
        # publication, the inference policy and the lifetime of cached views.
        if "inventory" in raw:
            scope = assess_visibility(raw, self.run.ns)
            if scope["listed"] is not None:
                job["inventory_counts"] = {k: scope[k] for k in
                                           ("listed", "identities", "markers", "counters")}
            if not failed(raw["units"]):
                job["unit_indicators"] = unit_signals(raw["units"], record["epoch_ns"])[0]
        job["errors"] = {k: v["error"] for k, v in raw.items() if failed(v)}
        if job["errors"]:
            self.run.fail("component_unavailable")
        if "role_proof" in record:
            job["role_proof"] = record["role_proof"]
        if self.adapter:
            job["receipt_epoch_ns"] = self.rt.wall()
            job["view"] = self.adapter.publish(job, raw, receipt, job["receipt_epoch_ns"])
        else:
            job["view"] = frozen_view(record)
        job["status"] = "invalidated" if job.get("invalidated") else "completed"
        self.previous[tier] = job
        del self.active[tier]
        if self.persist:
            self.records[due][tier] = record
        if "visibility" in raw:
            visibility = raw["visibility"]
            depth = visibility.get("nspid")
            observer = visibility.get("observer_ns")
            init = visibility.get("init_ns")
            if (observer != self.run.ns or (natural(init) and init != self.run.ns)
                    or (isinstance(depth, list) and len(depth) != 1)):
                raise Stop("host_identity")
            fs = raw["filesystem"]
            available = fs.get("available")
            job["available"] = available
            if natural(available) and available <= storage.STOP:
                raise Stop("active_space")
            if not natural(available):
                self.run.fail("unavailable_space")
            if self.persist:
                fixture = fs.get("allocated", {}).get("fixture")
                if not natural(fixture) or not natural(record["walk_ns"]):
                    self.run.fail("missing_walk")
                else:
                    job["fixture"] = fixture
        self.flush(slot)

    def flush(self, slot):
        if any(s is slot for s in self.active.values()):
            return
        due = slot["scheduled_ns"]
        records = self.records.pop(due)
        if not self.persist:
            return
        job = slot["jobs"].get(FULL) or slot["jobs"].get(FREQUENT, {})
        start = self.run.now()
        endpoint = self.out.endpoint(job)
        endpoint.update(start_ns=start, end_ns=self.run.now())
        slot["endpoint"] = endpoint
        if self.last_write is not None:
            slot["pair"] = paired(self.last_endpoint, endpoint)
            slot["pair"]["earlier"] = self.last_write["file"]
            if "residual" in slot["pair"]:
                self.last_write["unpaired"] = False
        name = f"slot-{self.row['rep']}-{self.row['condition']}-{slot['index']:02}.json"
        before = self.run.now()
        cpu = self.rt.cpu()[0]
        try:
            data = encode(dict(source=self.run.source, generation=self.generation,
                               scheduled_ns=due, records=records), MAX_ROW)
        finally:
            slot["serialization_ns"] = self.run.now()-before
            slot["serialization_cpu_ns"] = difference(self.rt.cpu()[0], cpu)
        self.run.check()
        before = self.run.now()
        cpu = self.rt.cpu()[0]
        try:
            self.out.write(name, data)
            slot.update(file=name, bytes=len(data), allocated=self.out.allocation(name),
                        unpaired=True, write_start_ns=before)
        finally:
            slot["write_ns"] = self.run.now()-before
            slot["write_cpu_ns"] = difference(self.rt.cpu()[0], cpu)
        self.last_write, self.last_endpoint = slot, endpoint

    def loop(self):
        origin = self.run.now()
        self.adapter = None if FULL in self.names else Adapter(self.generation, origin, self.run.ns)
        target = origin + self.length * SECOND
        self.row.update(start_ns=origin, target_ns=target)
        for i, slot in enumerate(self.row["slots"]):
            slot["scheduled_ns"] = origin + i*SECOND
        index = 0
        guard = origin
        while True:
            self.run.check()
            now = self.run.now()
            if now >= guard:
                self.out.space()
                guard = now + GUARD
            # Drain ready replies before deciding a coincident deadline. There are
            # only two control messages per outstanding job, never a backlog.
            events = self.pool.poll(0)
            if events:
                for event in events:
                    self.event(event)
                continue
            now = self.run.now()
            wake = guard
            for tier, slot in self.active.items():
                job = slot["jobs"][tier]
                expires = job["dispatch_ns"] + JOB_LIMIT
                if now >= expires:
                    job.update(timeout=True, status="timeout", invalidated=True)
                    raise Stop("worker_timeout")
                wake = min(wake, expires)
            if index < self.length:
                due = origin + index*SECOND
                if now >= due:
                    self.schedule(self.row["slots"][index], now)
                    index += 1
                    continue
                wake = min(wake, due)
            elif now < target:
                wake = min(wake, target)
            elif not self.active:
                break
            for event in self.pool.poll(max(0, wake-now)):
                self.event(event)
        self.row["free_end"] = self.out.space()
        self.row["finished"] = True

    def execute(self):
        row = self.row
        before = self.run.now()
        initial = self.rt.cpu()[0]
        main = None
        try:
            self.pool.open(self.names)
            row["free_start"] = self.out.space()
            row["startup_ns"] = self.run.now() - before
            main = self.rt.cpu()[0]
            row["startup_main_cpu_ns"] = difference(main, initial)
            self.loop()
        finally:
            # Even a failed clock, allocation, or output write cannot veto close.
            try:
                end = self.rt.mono()
                last_cpu = self.rt.cpu()[0]
            finally:
                workers = self.pool.close()
            for tier, slot in self.active.items():
                job = slot["jobs"][tier]
                job["invalidated"] = True
                if job["status"] in ("started", "dispatched"):
                    job["status"] = "unavailable"
            row.update(workers=workers, shutdown_ns=self.rt.mono()-end,
                       shutdown_main_cpu_ns=difference(self.rt.cpu()[0], last_cpu))
            costs = worker_costs(workers)
            if set(workers) != set(self.names) or any(
                    not w["reaped"] or w.get("forced") or len(w.get("waits", [])) != 1
                    or w["waits"][0]["exit"] for w in workers.values()):
                self.run.fail("worker_shutdown")
            if self.rt.mono() < end or end < self.run.last:
                self.run.fail("clock_regression")
            if "start_ns" in row:
                elapsed = end-row["start_ns"]
                row.update(end_ns=end, overrun_ns=max(0, end-row["target_ns"]),
                           usage=usage(elapsed, difference(last_cpu, main), costs))
                if row["usage"]["cpu_ns"] is None:
                    self.run.fail("cpu_unavailable")
        if "worker_shutdown" in self.run.failures:
            raise Stop("worker_shutdown")
        if "clock_regression" in self.run.failures:
            raise Stop("clock_regression")


class _Run:
    def __init__(self, boot, namespace, synthetic=None):
        self.synthetic = synthetic
        if synthetic is None:
            from .comparison_host import Host
            self.rt = Host()
            self.source = "linux"
        else:
            self.rt = synthetic
            self.source = "synthetic"
        self.start = self.last = self.rt.mono()
        self.cpu = self.rt.cpu()
        self.boot, self.ns = boot, namespace
        self.failures, self.windows, self.warmup, self.transitions = [], [], [], []

    def pool(self):
        if self.synthetic is not None:
            return self.synthetic.pool(self.out.path, self.fixture, self.ns)
        from .comparison_workers import Pool
        return Pool(self.out.path, self.fixture, self.ns)

    def now(self):
        value = self.rt.mono()
        if value < self.last:
            raise Stop("clock_regression")
        self.last = value
        return value

    def fail(self, why):
        if why not in self.failures:
            self.failures.append(why)

    def hard_limit(self):
        if self.rt.mono() - self.start >= LIMIT_NS:
            raise Stop("elapsed_budget")

    def check(self):
        if self.rt.interrupt:
            raise Stop(self.rt.interrupt)
        if self.now() - self.start >= LIMIT_NS - FINAL:
            raise Stop("elapsed_budget")

    def window(self, rep, condition):
        begin = self.now()
        cpu = self.rt.cpu()[0]
        self.check()
        if self.rt.boot() != self.boot:
            raise Stop("boot_changed")
        self.out.space()
        w = Window(self, f"{rep}-{condition}", rep, condition)
        self.transitions.append(dict(start_ns=begin, end_ns=self.now(),
                                     main_ns=difference(self.rt.cpu()[0], cpu)))
        (self.windows if rep else self.warmup).append(w.row)
        w.execute()

    def overall(self):
        own, waited = self.rt.cpu()
        if any(not worker["reaped"] for w in self.windows + self.warmup
               for worker in w.get("workers", {}).values()):
            waited = None
        return usage(self.rt.mono()-self.start, difference(own, self.cpu[0]),
                     {"waited_inclusive": difference(waited, self.cpu[1])})

    def execute(self, parent=None):
        reference(self.boot, self.ns, self.rt.boot())
        self.check()
        if self.synthetic is not None:
            path = Path(parent) / "synthetic"
            if HOST.parent.resolve() in path.resolve().parents:
                raise ValueError("synthetic evidence in host logs")
        else:
            if parent is not None:
                raise ValueError("fixed host destination")
            path = HOST
        self.out = Output(path, self.rt.free, self.hard_limit)
        initialization = None
        try:
            self.fixture = self.out.fixture(self.rt.mono, self.check)
            initialization = self.overall()
            for condition in "AB":
                self.window(0, condition)
            for rep, order in enumerate(ORDER, 1):
                for condition in order:
                    self.window(rep, condition)
            self.check()
            if self.rt.boot() != self.boot:
                raise Stop("boot_changed")
        except (KeyboardInterrupt, Exception) as exc:
            self.fail(reason(exc))
        self.out.final = True
        try:
            return self.finish(initialization)
        except (KeyboardInterrupt, Exception) as exc:
            self.fail("finalization:" + reason(exc))
            failure = dict(source=self.source, failures=self.failures, windows=len(self.windows),
                           bytes_written=self.out.used)
            self.out.write("failure.json", encode(failure))
            if "SHA256SUMS" not in self.out.hashes:
                self.out.seal()
            return dict(status="incomplete", **failure)

    def finish(self, initialization):
        out = self.out
        begin = self.rt.mono()
        cpu = self.rt.cpu()[0]
        stats = analysis(self.windows)
        analyzed = self.rt.mono()
        analysis_cpu = difference(self.rt.cpu()[0], cpu)
        final_cpu = self.rt.cpu()[0]
        if self.rt.interrupt:
            self.fail(self.rt.interrupt)
        if analyzed < self.last or analyzed < begin:
            self.fail("clock_regression")
        if len(self.windows) != 16 or out.bundles != 240:
            self.fail("incomplete_schedule")
        summary = dict(schema=SCHEMA, source=self.source, boot=self.boot, host_pid_ns=self.ns,
                       start_ns=self.start, initialization=initialization, warmup=self.warmup,
                       transitions=self.transitions, windows=self.windows, failures=self.failures,
                       analysis_ns=analyzed-begin, analysis_cpu_ns=analysis_cpu,
                       logical_before_summary=out.used, entry_free=out.entry,
                       below_preferred=out.entry < PREFERRED, minimum_guard_free=out.minimum, **stats)
        data = encode(summary, RESERVE-2*MIB)
        encoded = self.rt.mono()
        out.write("summary.json", data)
        out.write("report.md", report(summary))
        allocated = out.audit()
        written = self.rt.mono()
        if out.minimum <= storage.STOP:
            self.fail("active_space")
        if self.rt.interrupt:
            self.fail(self.rt.interrupt)
        if written < encoded or encoded < analyzed:
            self.fail("clock_regression")
        subtotal = self.overall()
        if subtotal["cpu_ns"] is None:
            self.fail("cpu_unavailable")
        receipt = dict(source=self.source, status="incomplete" if self.failures else "collected",
                       failures=self.failures, overall_before_receipt=subtotal,
                       allocated_files_before_receipt=allocated, logical_before_receipt=out.used,
                       summary_encode_ns=encoded-analyzed, writes_report_audit_ns=written-encoded)
        out.write("receipt.json", encode(receipt))
        sealing = self.rt.mono()
        seal_cpu = self.rt.cpu()[0]
        out.seal()
        end = self.rt.mono()
        self.hard_limit()
        if out.minimum <= storage.STOP:
            self.fail("active_space")
        if self.rt.interrupt:
            self.fail(self.rt.interrupt)
        if end < sealing or sealing < written:
            self.fail("clock_regression")
        seal_cpu_ns = difference(self.rt.cpu()[0], seal_cpu)
        final_cpu_ns = difference(self.rt.cpu()[0], final_cpu)
        overall = self.overall()
        if overall["cpu_ns"] is None:
            self.fail("cpu_unavailable")
        return dict(status="incomplete" if self.failures else "complete", source=self.source,
                    failures=self.failures, overall=overall, logical=out.used, minimum_free=out.minimum,
                    seal_cpu_ns=seal_cpu_ns, finalization_cpu_ns=final_cpu_ns,
                    seal_ns=end-sealing, finalization_ns=end-analyzed,
                    manifest_sha256=out.hashes["SHA256SUMS"].hexdigest())


def synthetic(parent, boot, namespace, runtime):
    if runtime is None:
        raise ValueError("fixture runtime required")
    return _Run(boot, namespace, runtime).execute(parent)
