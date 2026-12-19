"""Standalone ordinary-user W3b.4b path. Requires separate Work approval."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
import time

from .calibration_host import _Host
from .comparison import _Run
from .comparison_output import HOST
from .comparison_workers import PR_SET_CHILD_SUBREAPER, cpu, prctl


class Host(_Host):
    wall = staticmethod(time.time_ns)
    cpu = staticmethod(cpu)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--boot-id", required=True)
    parser.add_argument("--host-pid-ns", type=int, required=True)
    args = parser.parse_args()
    if os.geteuid() == 0 or Path.cwd() != Path(__file__).resolve().parents[4]:
        parser.error("requires ordinary user at repository root")
    prctl(PR_SET_CHILD_SUBREAPER, 1)
    run = _Run(args.boot_id, args.host_pid_ns)
    signal.signal(signal.SIGINT, run.rt.stop)
    signal.signal(signal.SIGTERM, run.rt.stop)
    signal.signal(signal.SIGALRM, signal.SIG_DFL)
    signal.alarm(900)
    try:
        result = run.execute()
        print(HOST, json.dumps(result, sort_keys=True))
        return int(bool(run.rt.interrupt) or result["status"] != "complete")
    finally:
        signal.alarm(0)


if __name__ == "__main__":
    sys.exit(main())
