"""Fixed W3b.1 schedule. The public injectable runner is always synthetic."""
from contextlib import contextmanager
import re

from . import storage
from .calibration_output import Evidence, MAX_ROW, RESERVE, Stop, encode
from .calibration_stats import ORDER, SECOND, analysis, reduce_record, report, usage
from .host_observer import HostObserver, failed

LIMIT_NS = 900 * SECOND
FINAL_NS = 15 * SECOND
# Leave room for W3a's 3 s systemctl timeout, kill and wait before finalization.
POLL_NS = 5 * SECOND


def reference(boot, namespace, current):
    if (not isinstance(boot, str) or
            not re.fullmatch(r"[a-f0-9]{8}(?:-[a-f0-9]{4}){3}-[a-f0-9]{12}", boot)
            or boot != current or type(namespace) is not int or namespace <= 0):
        raise ValueError("missing, invalid or stale host reference")


def validate_record(record, source, namespace):
    if (record["source"] != source or record["host_pid_ns"] != namespace
            or record["observation_only"] is not True):
        raise Stop("invalid_provenance")
    if record["findings"].get("reason") == "inconsistent_monotonic_clock":
        raise Stop("clock_regression")


class _Run:
    def __init__(self, runtime, boot, namespace, synthetic=None):
        self.runtime = runtime
        self.boot, self.namespace = boot, namespace
        self.synthetic = synthetic
        self.source = "synthetic" if synthetic is not None else "linux"
        self.start = self.last = runtime.mono()
        self.initial_cpu = runtime.cpu()
        self.phases = []
        self.windows = []
        self.visibility = "unobserved"
        self.reason = "complete"
        self.warmup = None

    def now(self):
        value = self.runtime.mono()
        if value < self.last:
            raise Stop("clock_regression")
        self.last = value
        return value

    def check(self, reserve=0):
        elapsed = self.now() - self.start
        if self.runtime.interrupt:
            raise Stop(self.runtime.interrupt)
        if elapsed + reserve >= LIMIT_NS - FINAL_NS:
            raise Stop("elapsed_budget")

    def hard_limit(self):
        if self.runtime.mono() - self.start >= LIMIT_NS:
            raise Stop("elapsed_budget")

    def wait(self, target):
        while True:
            self.check()
            delay = target - self.last
            if delay <= 0:
                return
            self.runtime.sleep(min(delay, SECOND))

    def cost(self, start, cpu, end):
        delta = [b-a for a, b in zip(cpu, self.runtime.cpu())]
        if min(delta) < 0:
            raise Stop("cpu_regression")
        return usage(end-start, delta)

    @contextmanager
    def phase(self, name):
        start, cpu = self.now(), self.runtime.cpu()
        try:
            yield
        finally:
            end = self.now()
            self.phases.append(dict(phase=name, start_ns=start, end_ns=end,
                                    usage=self.cost(start, cpu, end)))

    def observer(self):
        with self.phase("initialization"):
            outputs = {"fixture": self.fixture}
            if self.synthetic is not None:
                source = self.synthetic(self.out.path, outputs)
                return HostObserver.synthetic(source, host_pid_ns=self.namespace)
            return HostObserver(self.out.path, outputs, host_pid_ns=self.namespace)

    def inspect(self, record):
        scope = record["findings"]["visibility"]
        if "pid_namespace" in scope["signals"]:
            self.visibility = "isolated"
            raise Stop("isolated_namespace")
        if not scope["complete"]:
            self.visibility = "partial"
        elif self.visibility == "unobserved":
            self.visibility = "namespace_and_inventory_observed"
        available = record["raw"]["filesystem"].get("available")
        if isinstance(available, int) and available <= storage.STOP:
            raise Stop("hard_floor" if available <= storage.FLOOR else "active_space")

    def warm(self):
        observer = self.observer()
        with self.phase("warmup"):
            self.check(POLL_NS)
            self.out.space()
            owned = self.runtime.owned()
            self.check(POLL_NS)
            record = observer.sample(verified_owned=owned)
            validate_record(record, self.source, self.namespace)
            self.warmup = dict(visibility=record["raw"]["visibility"], **reduce_record(record))
            self.inspect(record)

    def poll(self, observer, window, slot, previous):
        walk = window["condition"] == "D"
        self.fixture.duration = None
        owned = self.runtime.owned()
        self.check(POLL_NS)
        start = self.now()
        if start >= slot["scheduled_ns"] + SECOND:
            slot["status"] = "missed"
            return
        slot.update(status="dropped", start_ns=start, lateness_ns=start-slot["scheduled_ns"])
        if previous:
            slot.update(interval_ns=start-previous["start_ns"], gap_ns=start-previous["end_ns"])
        try:
            record = observer.sample(walk=walk, verified_owned=owned)
        finally:
            end = self.now()
            slot.update(end_ns=end, latency_ns=end-start)
        validate_record(record, self.source, self.namespace)
        if not start <= record["start_ns"] <= record["end_ns"] <= end:
            raise Stop("clock_regression")
        coverage = reduce_record(record)
        fs = record["raw"]["filesystem"]
        expected = set() if walk else {"filesystem.unpaired_allocations"}
        if not previous:
            expected.update({"transitions.no_baseline", "process_interval.no_baseline",
                             "filesystem.no_baseline", "disk.no_matching_device",
                             "partition.no_matching_device"})
        incomplete = bool(coverage["errors"].keys() - expected)
        if walk and (failed(fs.get("allocated")) or self.fixture.duration is None):
            incomplete = True
        if self.fixture.duration is not None and self.fixture.duration < 0:
            raise Stop("clock_regression")
        slot.update(status="completed", coverage=coverage, incomplete=incomplete,
                    epoch_ns=record["epoch_ns"], available=fs.get("available"),
                    collection_ns=record["duration_ns"], walk_ns=self.fixture.duration,
                    filesystem_ns=record["costs"]["filesystem"]["duration_ns"])
        self.inspect(record)
        if window["condition"] in "CD":
            self.check()
            before = self.now()
            try:
                data = encode(dict(rep=window["rep"], condition=window["condition"],
                                   scheduled_ns=slot["scheduled_ns"], observation=record), MAX_ROW)
            finally:
                slot["serialization_ns"] = self.now()-before
            self.check()
            name = f'{window["rep"]}-{window["condition"]}-{slot["index"]:02}.json'
            before = self.now()
            try:
                self.out.write(name, data)
                slot.update(file=name, bytes=len(data))
            finally:
                slot["write_ns"] = self.now()-before

    def measure(self, rep, condition):
        observer = self.observer() if condition != "A" else None
        with self.phase("transition"):
            self.check()
            free = self.out.space()
            slots = [dict(index=i, status="cancelled") for i in range(30 if observer else 0)]
        cpu = self.runtime.cpu()
        start = self.now()
        target = start + 30*SECOND
        window = dict(rep=rep, condition=condition, start_ns=start, target_ns=target,
                      free_start=free, slots=slots, finished=False)
        self.windows.append(window)
        for slot in slots:
            slot["scheduled_ns"] = start + slot["index"]*SECOND
        previous = None
        try:
            for slot in slots:
                deadline = slot["scheduled_ns"]
                # A deadline crossed while busy is lost, even within its second.
                self.check()
                if slot["index"] and self.last > deadline:
                    slot["status"] = "missed"
                    continue
                self.wait(deadline)
                self.check(POLL_NS)
                self.out.space()
                self.check(POLL_NS)
                self.poll(observer, window, slot, previous)
                if slot["status"] == "completed":
                    previous = slot
            self.wait(target)
            window["finished"] = True
        finally:
            end = max(self.last, self.runtime.mono())
            window.update(end_ns=end, overrun_ns=max(0, end-target),
                          usage=self.cost(start, cpu, end))
            window["free_end"] = self.runtime.free(self.out.path)
        if window["free_end"] <= storage.STOP:
            raise Stop("hard_floor" if window["free_end"] <= storage.FLOOR else "active_space")

    def execute(self, parent, name):
        reference(self.boot, self.namespace, self.runtime.boot())
        self.check()
        self.out = Evidence(parent, name, self.runtime.free, self.hard_limit)
        try:
            end = self.now()
            self.phases.append(dict(phase="entry", start_ns=self.start, end_ns=end,
                                    usage=self.cost(self.start, self.initial_cpu, end)))
            with self.phase("setup"):
                self.fixture = self.out.fixture(self.runtime.mono, self.check)
            self.warm()
            for rep, order in enumerate(ORDER, 1):
                for condition in order:
                    self.measure(rep, condition)
            self.check()
        except Stop as exc:
            self.reason = str(exc)
        except Exception as exc:
            self.reason = type(exc).__name__
        self.out.final = True
        try:
            summary = self.finish()
        except Exception as exc:
            # Use the remaining reserve even if the primary summary failed.
            failure = str(exc) if isinstance(exc, Stop) else type(exc).__name__
            summary = dict(source=self.source, termination=failure, collection=self.reason,
                           started_windows=len(self.windows), bytes_written=self.out.used)
            self.out.write("failure.json", encode(summary))
        self.out.seal()
        self.hard_limit()
        return summary

    def finish(self):
        # Never resume polling, even if an interrupted clock recovers.
        out = self.out
        begin, cpu = self.runtime.mono(), self.runtime.cpu()
        stats = analysis(self.windows)
        analyzed = self.runtime.mono()
        if analyzed-self.start >= LIMIT_NS - FINAL_NS and self.reason == "complete":
            self.reason = "elapsed_budget"
        if self.runtime.interrupt:
            self.reason = self.runtime.interrupt
        summary = dict(schema="nsk.k4.calibration.v1", source=self.source, boot=self.boot,
                       host_pid_ns=self.namespace, termination=self.reason,
                       clock_consistent=self.reason != "clock_regression",
                       start_ns=self.start, entry_free=out.entry, visibility=self.visibility,
                       warmup=self.warmup, phases=self.phases, windows=self.windows,
                       analysis_ns=analyzed-begin, bytes_before_summary=out.used, **stats)
        data = encode(summary, RESERVE - (1 << 20))
        out.write("summary.json", data)
        out.write("report.md", report(summary))
        end = self.runtime.mono()
        receipt = dict(termination=self.runtime.interrupt or self.reason,
                       finalization=self.cost(begin, cpu, end),
                       overall=self.cost(self.start, self.initial_cpu, end),
                       bytes_before_receipt=out.used, end_ns=end)
        out.write("receipt.json", encode(receipt))
        return summary


def synthetic(parent, name, boot, namespace, runtime, factory):
    """Fixture-only entry. No access to the Linux observer constructor."""
    if not callable(factory):
        raise ValueError("synthetic factory required")
    return _Run(runtime, boot, namespace, factory).execute(parent, name)
