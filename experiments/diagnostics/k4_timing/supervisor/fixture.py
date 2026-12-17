"""Offline role substitution at the final dispatch boundary. No ROS CLI or launch."""
from contextlib import ExitStack
from copy import deepcopy
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from supervise import DiagnosticRuntime, supervise
from storage import LAUNCH

sys.path.insert(0, "experiments/diagnostics/k4_timing/timing_04/fixtures")
from supervision import ABORT, PEER
from check import BEFORE, REQUIRED, PLAN, E

# Allow for the real graph deadline. The original fixture sent markers to
# anonymous files. Mirror the metadata marker into the fixture's directory.
PEER = PEER.replace("signal.alarm(12)", "signal.alarm(90)")
SIM = "".join(line for line in (E / "sim.log").read_text().splitlines(True)
              if any(key in line for key in ("truth_odom_tf_robot_4", "Entity creation successful",
                                             "Initialised agent", "nsk_engine]: Seed:")))


class Standins(DiagnosticRuntime):
    def __init__(self, path, case):
        super().__init__()
        self.case = case
        self.path = path.absolute()
        self.lock_root = self.path
        self.plan = deepcopy(PLAN)
        self.plan.update(run="b3test_offline_standin", evidence=str(self.path/"evidence"),
                         bag=str(self.path/"markers"), trace=str(self.path/"trace"))
        self.plan["role_env"]["record"]["RUN"] = self.plan["run"]
        self.bag = Path(self.plan["bag"])
        self.offset = 0
        self.checked = False
        self.helper = None
        self.dispatched = []
        self.metadata = os.memfd_create("metadata")

    def validate(self, plan):
        assert plan["review_only"] and self.bag == self.path/"markers"

    def now(self):
        return time.time() + self.offset

    def monotonic(self):
        return time.monotonic() + self.offset

    def identify(self):
        self.checked = True
        return {"standin": self.children["sim"].pid}

    def continuity(self):
        assert self.checked and self.children["sim"].poll() is None

    def sleep(self, seconds):
        if not self.stopping and "explore" in self.children:
            self.offset += 300 if seconds == 1 else seconds
        elif self.stopping and self.case in ("ambiguous", "abort-directory") and not self.signals:
            self.monitor.teardown()
            self.offset += 10  # compress only the orphan's 120 s grace
        else:
            super().sleep(seconds)
            if os.fstat(self.metadata).st_size:
                (self.bag/"metadata.yaml").touch()

    def dispatch(self, role, argv, logfile, extra):
        self.dispatched.append(role)
        case = self.case
        before = case in ("abort", "ambiguous", "abort-directory")
        peer_case = "abort" if before else case
        with ExitStack() as stack:
            log = stack.enter_context(logfile.open("xb"))
            if role == "sim":
                log.write(SIM.encode())
            if role == "explore":
                log.write(f"[{self.now()}] [robot_4.frontier_explorer]: [robot_4] goal #1 -> (".encode())
            marker = os.devnull
            if role == "record":
                assert self.checked
                if case == "abort-directory":
                    self.bag.mkdir()
                if not before:
                    self.bag.mkdir()
                    marker = self.bag/"standin.mcap"
                    topics = BEFORE if case != "substitute" else REQUIRED | {min(PLAN["later"])}
                    log.write(("pre-flight: all 25 required topic(s) advertised\n"
                               f"Starting recording to '{self.bag.relative_to(Path.cwd())}'\n"
                               + "".join(f"Subscribed to topic '{t}'\n" for t in sorted(topics))).encode())
            log.flush()
            bag = stack.enter_context(open(marker, "wb"))
            fds = (log.fileno(), bag.fileno(), self.metadata)
            child = subprocess.Popen(
                [sys.executable, "-B", "-c", PEER, role, peer_case, *map(str, fds)],
                start_new_session=True, pass_fds=fds, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                env={"NSK_RUN_OWNER": self.token, "NSK_RUN_ROLE": role})
            self.children[role] = child
            if role == "record" and before:
                child.stdin.write(ABORT + (b"?\n" if case == "ambiguous" else b""))
            child.stdin.close()
            with child.stdout:
                if role == "record" and (before or case == "exit-open"):
                    assert child.wait(timeout=5) == 1
                    if before:
                        self.helper = int(child.stdout.readline())
                        assert [p.pid for p in self.members(role)] == [self.helper]
                        try:
                            os.waitpid(self.helper, os.WNOHANG)
                        except ChildProcessError:
                            pass
                        else:
                            raise AssertionError("helper wait should yield ECHILD")
                else:
                    assert int(child.stdout.readline()) == child.pid
        return child

    def run(self, free=lambda _: LAUNCH):
        self.path.mkdir()
        evidence = Path(self.plan["evidence"])
        evidence.mkdir()

        def verify_locks(directory):
            assert directory == evidence
            for lock in locks:
                with open(lock.name) as other:
                    try:
                        fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        continue
                    raise AssertionError("sample outside lock")
            return free(directory)

        self.read_free = verify_locks
        with ExitStack() as stack:
            stack.callback(os.close, self.metadata)
            locks = [stack.enter_context((self.path / name).open("x"))
                     for name in (".runner.lock", ".batch.lock")]
            result = supervise(self, locks, self.plan, (0.53, -0.73), self, self.path/"scratch")
            assert all(not f.closed for f in locks)
        assert not any(result["remaining"].values()) and not result["conflicts"], result
        assert all(rc is not None for rc in result["leader_exit"].values())
        assert not any(s == "SIGKILL" for _, _, s in result["signals"])
        assert result == json.loads((evidence/"acquisition.json").read_text())
        return result
