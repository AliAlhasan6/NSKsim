"""Future W3b.2 host-only CLI. No replay, approval or acquisition interface."""
import argparse
import os
from pathlib import Path
import resource
import shutil
import signal
import sys
import time

from .calibration import LIMIT_NS, SECOND, Stop, _Run
from .host_sources import read
from .writer_proc import Linux


class _Host:
    interrupt = None
    mono = staticmethod(time.monotonic_ns)

    @staticmethod
    def sleep(ns):
        time.sleep(ns / SECOND)

    @staticmethod
    def free(path):
        return shutil.disk_usage(path).free

    @staticmethod
    def boot():
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()

    @staticmethod
    def owned():
        pid = os.getpid()
        if read(os.readlink, "/proc/self") != str(pid):
            return ()
        birth = read(Linux().birth, pid)
        return () if "error" in birth else ((pid, birth["started_ticks"]),)

    @staticmethod
    def cpu():
        return tuple(round(value * SECOND)
                     for who in (resource.RUSAGE_SELF, resource.RUSAGE_CHILDREN)
                     for r in [resource.getrusage(who)] for value in (r.ru_utime, r.ru_stime))

    def stop(self, number, frame):
        self.interrupt = signal.Signals(number).name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--boot-id", required=True)
    parser.add_argument("--host-pid-ns", type=int, required=True)
    parser.add_argument("--name", required=True)
    args = parser.parse_args()
    if os.geteuid() == 0 or Path.cwd() != Path(__file__).resolve().parents[4]:
        parser.error("requires ordinary user at repository root")
    host = _Host()
    signal.signal(signal.SIGINT, host.stop)
    signal.signal(signal.SIGTERM, host.stop)
    # Standalone process only. Last resort for blocked calls, no Python cleanup.
    signal.signal(signal.SIGALRM, signal.SIG_DFL)
    signal.alarm(LIMIT_NS // SECOND)
    try:
        job = _Run(host, args.boot_id, args.host_pid_ns)
        summary = job.execute(Path("experiments/logs"), args.name)
        print(job.out.path, host.interrupt or summary["termination"], job.out.used, "bytes")
        return int(bool(host.interrupt) or summary["termination"] != "complete")
    except (Stop, ValueError, OSError) as exc:
        print(str(exc) if isinstance(exc, Stop) else type(exc).__name__, file=sys.stderr)
        return 1
    finally:
        signal.alarm(0)


if __name__ == "__main__":
    sys.exit(main())
