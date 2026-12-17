"""Diagnostic-only K4 launch and shutdown. No CLI or acquisition authorization."""
import fcntl
import os
from pathlib import Path
import re
import shutil
import sys

sys.path.insert(0, "experiments/corpus")
import run_one as run
from run_runtime import Runtime, digest, psutil
from publishers import BEFORE_EXPLORE, wait_for_publishers
from storage import Monitor, FLOOR

# Complete sealed timing 04 record.log, including all retries and final newline.
ABORT_SHA256 = "a0dc20a4128aae0ce2170945af6e7bca304a128198ce46283ee252e42d16ea50"


class DiagnosticRuntime(Runtime):
    lock_root = Path("experiments/logs/b3")

    def validate(self, plan):
        run.require(not plan.get("review_only", True), "review-only plan")
        # record_run.sh derives OUT from RUN. The abort and disk checks must
        # inspect the very same location, even before the recorder exists.
        name = plan["run"]
        expected = Path.cwd() / "experiments/logs/b3test" / name
        run.require(Path(name).name == name and expected == Path(plan["bag"]),
                    "diagnostic bag path drift")
        run.require(plan["role_env"]["sim"]["K4_TRACE_DIR"] == plan["trace"],
                    "diagnostic trace path drift")

    @staticmethod
    def read_free(directory):
        return shutil.disk_usage(directory).free

    def start(self, role, argv, logfile, extra=None):
        # Attempt.start has already persisted the command. Last check before Popen.
        self.monitor.sample("prelaunch" if role == "sim" else "active")
        return self.dispatch(role, argv, logfile, extra)

    dispatch = Runtime.start

    def sleep(self, seconds):
        if self.stopping:
            self.monitor.teardown()
        super().sleep(seconds)


class Diagnostic(run.Attempt):
    def __init__(self, rt, plan, spawn, writers):
        self.evidence = Path(plan["evidence"])
        super().__init__(Path.cwd() / "worlds/gen/room_74.sdf", 4, 1, Path.cwd(), rt)
        self.plan, self.spawn, self.writers = plan, spawn, writers
        self.run = plan["run"]
        self.bag = Path(plan["bag"])
        self.path = self.file("acquisition.json")
        self.record.update(run=self.run, bag=str(self.bag), trace=plan["trace"],
                           record=self.path.name, attempt=None, teardown_errors=[])
        stages = self.record["stages"]
        self.record["stages"] = {s: stages[s] for s in
                                 ("simulator", "recorder", "explorer", "stop", "teardown")}

    def file(self, suffix):
        return self.evidence / suffix

    def cancel(self):
        super().cancel()
        if self.live and not self.rt.stopping:
            self.rt.monitor.sample("active")
            if "pids" in self.record:
                self.writers.continuity()

    def wait(self, test, timeout, why):
        if "stop_epoch" in self.record:
            self.save()
        return super().wait(test, timeout, why)

    def start(self, role, argv, extra=None):
        args = self.plan["commands"][role]
        env = self.plan["role_env"][role]
        if role == "sim":
            run.require(args[:len(argv)] == argv and args[len(argv):len(argv)+2] ==
                        ["--noninteractive", "--launch-prefix"], "simulator command drift")
            run.require(not self.rt.conflicts(), "launch conflict")
        else:
            run.require(argv == args, "role command drift")
            if role == "record":
                run.require(all(env[k] == v for k, v in extra.items()), "recorder env drift")
                log = run.read(self.file("sim.log"))
                run.require(run.r3(log, 4, self.spawn), "R3 missing")
                spawned = re.findall(r"\[spawn_robot_(\d+)\]: Entity creation successful", log)
                run.require(sorted(spawned) == list("01234"), "five spawns required")
                self.record["pids"] = self.writers.identify()
                self.save()
                wait_for_publishers(self)
            else:
                self.check_recorder()
            self.cancel()
            for name in self.live:
                run.require(self.rt.children[name].poll() is None, f"{name} exited before {role}")
        self.record.setdefault("role_env", {})[role] = env
        return super().start(role, args, env)

    def check_recorder(self):
        self.record["draws"] = run.seed_draws(run.read(self.file("sim.log")))
        log = run.read(self.file("record.log"))
        topics = set(re.findall(r"Subscribed to topic '([^']+)'", log))
        self.record["topics_before_explore"] = sorted(topics)
        run.require(topics == BEFORE_EXPLORE and
                    "pre-flight: all 25 required topic(s) advertised" in log and
                    f"Starting recording to '{self.bag.relative_to(Path.cwd())}'" in log,
                    "recorder subscriptions or start evidence")
        child = self.rt.children["record"]
        files = [f.path for f in psutil.Process(child.pid).open_files() if f.path.endswith(".mcap")]
        self.record["open_mcap"] = files
        run.require(files and all(Path(f).parent == self.bag for f in files)
                    and child.poll() is None, "expected live MCAP writer")

    def prebag(self):
        if self.rt.children["record"].poll() != 1 or self.record.get("open_mcap"):
            return False
        try:
            self.bag.lstat()  # Even an empty directory or dangling link is ambiguous.
        except FileNotFoundError:
            return digest(self.file("record.log").read_bytes()) == ABORT_SHA256
        return False

    def flushed(self):
        evidence = dict(log="Recording stopped" in run.read(self.file("record.log")),
                        metadata=(self.bag / "metadata.yaml").is_file())
        self.record["flush_evidence"] = evidence
        return all(evidence.values())

    def teardown(self):
        rt = self.rt
        errors = self.record["teardown_errors"]
        rt.stopping = True
        rt.monitor.teardown()
        observed = self.record["observed_nonleaders"] = {}
        for role in ("record", "explore", "sim"):
            if role not in rt.children:
                continue
            child = rt.children[role]
            observed[role] = [p.pid for p in rt.members(role) if p.pid != child.pid]
            exempt = False
            if role == "record":
                try:
                    exempt = self.prebag()
                except OSError as exc:
                    errors.append(str(exc))

            def ready():
                try:
                    return exempt or (child.poll() is not None and self.flushed())
                except OSError:
                    return False

            try:
                rt.stop(role, ready if role == "record" else None)
            except Exception as exc:
                errors.append(f"{role}: {exc}")
            if role == "record":
                try:
                    skipped = exempt and self.prebag()
                    flushed = self.flushed()
                    self.record["recorder_flush"] = "not applicable" if skipped else flushed
                    if not self.record["recorder_flush"]:
                        errors.append("missing flush")
                except OSError as exc:
                    errors.append(str(exc))
            rt.monitor.teardown()
        self.live.clear()


def supervise(rt, locks, plan, spawn, writers, scratch):
    """Called under both retained host locks with a fresh, separately vetted plan.

    The host supplies the plan-bound identify/continuity audits from once.py.
    It retains responsibility for preparation, signal handling and native postchecks.
    """
    run.require(__debug__ and isinstance(rt, DiagnosticRuntime) and not rt.children
                and plan["run"].startswith("b3test_")
                and plan["run"] != "b3test_room74_k4_timing_04", "fresh diagnostic required")
    run.require(plan["topics_before_explore"] == sorted(BEFORE_EXPLORE)
                and plan["later"] == ["/robot_4/map", "/robot_4/map_metadata"]
                and plan["registered_window_sim_s"] == 1200 and plan["grace_s"] == 5,
                "registration drift")
    rt.validate(plan)
    run.require(len(locks) == 2, "both host locks required")
    for handle, name in zip(locks, (".runner.lock", ".batch.lock")):
        run.require(os.path.samefile(handle.fileno(), rt.lock_root / name), "wrong lock")
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    d = Diagnostic(rt, plan, spawn, writers)
    run.require(not os.path.lexists(d.bag) and not os.path.lexists(d.path), "occupied output")
    trace = Path(plan["trace"])
    outputs = dict(evidence=d.evidence, bag=d.bag, trace=trace,
                   report=Path(str(trace) + ".report.json"), scratch=scratch)
    monitor = rt.monitor = Monitor(outputs, rt.read_free)
    rt.stopping = False
    record = d.record
    errors = record["teardown_errors"]
    try:
        record["free_locked"] = monitor.sample("locked")
        d.launch()
    except BaseException as exc:
        record["acquisition_error"] = record["error"] = str(exc)
    finally:
        if rt.children:
            try:
                with d.stage("teardown"):
                    d.teardown()
                    run.require(not errors, str(errors))
            except BaseException as exc:
                if not errors:
                    errors.append(str(exc))
            finally:
                # A failed stage write (e.g. ENOSPC) cannot veto shutdown.
                if not rt.stopping:
                    d.teardown()
        record["leader_exit"] = {name: p.poll() for name, p in rt.children.items()}
        record["remaining"] = {name: [p.pid for p in rt.members(name)] for name in rt.children}
        record["conflicts"] = rt.conflicts()
        if any(record["remaining"].values()) or record["conflicts"]:
            errors.append("processes after teardown")
        if any(code != 0 for code in record["leader_exit"].values()):
            record.setdefault("error", "unsuccessful leader exit")
        if rt.children:
            monitor.teardown()
            if monitor.minimum < FLOOR:
                errors.append("SSD floor breached")
        record["minimum_free"] = monitor.minimum
        errors.extend(monitor.errors)
        if errors:
            record.setdefault("error", str(errors))
        failed = "error" in record
        record.update(exit_code=int(failed), status="failed" if failed else "complete")
        d.save()
    return record
