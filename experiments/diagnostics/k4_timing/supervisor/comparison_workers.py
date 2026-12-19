"""Linux-only bounded transport. One private control socket and reply buffer per tier."""
import ctypes
import hashlib
import json
import mmap
import os
import resource
import select
import signal
import socket
import time

from .calibration_output import MAX_ROW, Stop
from .calibration_stats import SECOND
from .candidate_replay import decode, normalize
from .comparison_adapter import Collector

now = time.monotonic_ns
PR_SET_PDEATHSIG = 1
PR_SET_CHILD_SUBREAPER = 36


def prctl(option, value):
    if ctypes.CDLL(None).prctl(option, value, 0, 0, 0):
        raise Stop("process_isolation_failed")


def cpu_ns(usage):
    return round(usage.ru_utime * SECOND) + round(usage.ru_stime * SECOND)


def cpu():
    return [cpu_ns(resource.getrusage(who))
            for who in (resource.RUSAGE_SELF, resource.RUSAGE_CHILDREN)]


def send(channel, **message):
    packet = json.dumps(message).encode()
    if len(packet) >= 4096 or channel.send(packet) != len(packet):
        raise Stop("communication_failure")


def receive(channel):
    packet = channel.recv(4096)
    if not packet:
        raise Stop("worker_exit")
    return decode(packet)


def serve(channel, buffer, tier, directory, fixture, reference, synthetic):
    collector = Collector(tier, directory, fixture, reference, synthetic)
    send(channel, event="ready", cpu=cpu())
    while True:
        task = receive(channel)
        if task.get("stop"):
            send(channel, event="stopped", cpu=cpu())
            return
        token = task["token"]
        start = now()
        send(channel, event="start", token=token, start_ns=start)
        begin = now()
        record = collector.collect(task["walk"])
        end = now()
        payload = json.dumps(record, separators=(",", ":"), allow_nan=False).encode()
        encoded = now()
        if len(payload) > MAX_ROW:
            raise Stop("ipc_budget")
        buffer[:len(payload)] = payload
        digest = hashlib.sha256(payload).hexdigest()
        send(channel, event="done", token=token, begin_ns=begin, end_ns=end,
             encoded_ns=encoded, size=len(payload), digest=digest, sent_ns=now())


def kill_group(pid):
    try:
        os.killpg(pid, signal.SIGKILL)
    except ProcessLookupError:
        # Child may not have called setsid yet. Its PID is reserved until wait4.
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


class Worker:
    def __init__(self, tier, directory, fixture, reference, synthetic):
        self.tier = tier
        self.buffer = mmap.mmap(-1, MAX_ROW)
        self.channel, other = socket.socketpair(type=socket.SOCK_SEQPACKET)
        parent = os.getpid()
        self.pid = os.fork()
        if self.pid == 0:
            try:
                self.channel.close()
                signal.signal(signal.SIGALRM, signal.SIG_DFL)
                os.setsid()
                prctl(PR_SET_PDEATHSIG, signal.SIGKILL)
                if os.getppid() != parent:
                    os._exit(2)
                # Includes Python heap, proc enumeration and service output.
                soft, hard = resource.getrlimit(resource.RLIMIT_AS)
                cap = 512 << 20
                resource.setrlimit(resource.RLIMIT_AS,
                                   (min(cap, soft) if soft >= 0 else cap, hard))
                serve(other, self.buffer, tier, directory, fixture, reference, synthetic)
            except BaseException as exc:
                try:
                    send(other, event="failed", reason=str(exc) if isinstance(exc, Stop)
                         else type(exc).__name__)
                finally:
                    os._exit(2)
            os._exit(0)
        other.close()
        self.channel.setblocking(False)
        self.ready = None

    def control(self, expected, timeout):
        if not select.select([self.channel], [], [], timeout)[0]:
            raise Stop("worker_" + expected + "_timeout")
        packet = receive(self.channel)
        if packet.get("event") != expected:
            raise Stop("worker_protocol")
        return packet["cpu"]

    def message(self):
        packet = receive(self.channel)
        received = now()
        packet["tier"] = self.tier
        if packet["event"] == "failed":
            raise Stop("worker_failed:" + packet["reason"])
        if packet["event"] == "done":
            if not 0 < packet["size"] <= MAX_ROW:
                raise Stop("invalid_reply_length")
            payload = self.buffer[:packet["size"]]
            if hashlib.sha256(payload).hexdigest() != packet["digest"]:
                raise Stop("corrupt_reply")
            record = decode(payload)
            if "inventory" in record["raw"]:
                record["raw"]["inventory"] = normalize(record["raw"]["inventory"])
            packet.update(record=record, packet_ns=received, receipt_ns=now())
        return packet

    def close(self):
        info = dict(ready_cpu=self.ready, stopped_cpu=None, reaped=False,
                    forced=False, waits=[])
        try:
            if self.ready is not None:
                send(self.channel, stop=True)
                info["stopped_cpu"] = self.control("stopped", 0.25)
        except (OSError, ValueError, Stop, KeyError):
            pass
        self.channel.close()
        self.buffer.close()
        # Even a successful exit must leave no adopted query in this group.
        deadline = now() + SECOND
        force_at = now() + (100_000_000 if info["stopped_cpu"] else 0)
        leader = False
        while now() < deadline:
            if not info["forced"] and now() >= force_at and not leader:
                kill_group(self.pid)
                info["forced"] = True
            try:
                pid, status, usage = os.wait4(-self.pid if leader else self.pid, os.WNOHANG)
            except ChildProcessError:
                info["reaped"] = leader
                break
            if pid:
                info["waits"].append(dict(pid=pid, exit=os.waitstatus_to_exitcode(status),
                                          cpu_ns=cpu_ns(usage)))
                leader = True
            else:
                if leader:
                    # An unexpected adopted descendant still holds the group.
                    try:
                        os.killpg(self.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    info["forced"] = True
                time.sleep(.002)
        return info


class Pool:
    """Standalone single-threaded caller. Never start a second job before receipt."""

    def __init__(self, directory, fixture, reference, synthetic=None):
        self.args = directory, fixture, reference, synthetic
        self.workers = {}
        self.busy = {}

    def open(self, names):
        for tier in names:
            worker = self.workers[tier] = Worker(tier, *self.args)
            worker.ready = worker.control("ready", 2)

    def dispatch(self, tier, token, walk):
        if tier in self.busy:
            raise Stop("queue_overflow")
        self.busy[tier] = token
        send(self.workers[tier].channel, token=token, walk=walk)

    def poll(self, delay_ns):
        channels = {w.channel: w for w in self.workers.values()}
        ready = select.select(list(channels), [], [], delay_ns / SECOND)[0]
        events = []
        for channel in ready:
            worker = channels[channel]
            event = worker.message()
            if event["token"] != self.busy.get(worker.tier):
                raise Stop("stale_reply")
            if event["event"] == "done":
                del self.busy[worker.tier]
            events.append(event)
        return events

    def close(self):
        results = {}
        for tier, worker in self.workers.items():
            try:
                results[tier] = worker.close()
            except Exception as exc:
                # Never signal a numeric PID after it might have been reaped.
                try:
                    if os.waitid(os.P_PID, worker.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT) is None:
                        kill_group(worker.pid)
                except ChildProcessError:
                    pass
                results[tier] = dict(reaped=False, error=type(exc).__name__)
        self.workers.clear()
        return results
