"""K4 W2. Construct and re-derive canonical review bytes only, entirely offline."""
import json
import os
from pathlib import Path
import re

from experiments.diagnostics.k4_timing import shutdown
from experiments.diagnostics.k4_timing.supervisor import publishers, storage, writer_proc, writers
from experiments.diagnostics.k4_timing.supervisor.static_inputs import (
    A, B, BUILD, D, LOGS, P, PACKAGES, S, TIMING, TRUTH, VENDOR, WORLD, Inputs,
    decode, directory, launch, objects, read, require, revision, sha)

SCHEMA = "nsk.k4.timing.review.v1"


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True,
                      allow_nan=False).encode("ascii")


def inherited(env, base, overlay):
    """Check controls, never persist the incoming environment or rejected values."""
    # The unsourced shell can have the Jazzy suffix. Runtime.sourced_env rebuilds
    # the path from scratch. W3 must require the full base after sourcing.
    config = ":".join(f"/opt/ros/jazzy/opt/{name}_vendor/share/gz" for name in (
        "gz_sim", "sdformat", "gz_gui", "gz_transport", "gz_rendering", "gz_plugin",
        "gz_fuel_tools", "gz_msgs", "gz_common"))
    allowed = {"GZ_SIM_RESOURCE_PATH": ("/opt/ros/jazzy/share",), "GZ_CONFIG_PATH": (config,),
               "LD_LIBRARY_PATH": (base, base.split(":", 1)[1]),
               "SLAM_TOOLBOX_OVERLAY": (overlay,)}
    for key, value in env.items():
        if key in allowed:
            require(value in allowed[key], "inherited path override")
        elif key.startswith(("LD_", "K4_", "SERVICE_", "NSK_RUN_", "BRIDGE_", "PREFLIGHT_",
                             "GZ_", "IGN_", "BASH_FUNC_", "ROSBAG2_", "B3_",
                             "RECORDER_", "DIAGNOSTIC_")) or key in {
                "RUN", "EXPLORER", "ROS_LOG_DIR", "BASH_ENV", "ENV", "GLIBC_TUNABLES"}:
            raise ValueError("unexpected inherited control")


def destinations(logs, run):
    require(type(run) is str and re.fullmatch(r"b3test_room74_k4_timing_[a-zA-Z0-9][a-zA-Z0-9_-]*", run)
            and not run.endswith(("_evidence", "_scratch"))
            and not re.fullmatch(r"b3test_room74_k4_timing_0[1-4]", run), "fresh diagnostic name")
    require(logs.is_absolute() and ".." not in logs.parts, "output base")
    directory(logs / "traces")
    trace = logs / "traces" / run
    evidence = logs / (run + "_evidence")
    outputs = dict(bag=logs / run, evidence=evidence, trace=trace,
                   report=trace.with_suffix(".report.json"), scratch=logs / (run + "_scratch"))
    require(len(set(outputs.values())) == len(outputs), "destination collision")
    for path in outputs.values():
        try:
            path.lstat()  # includes dangling symlinks, fails closed on other errors
        except FileNotFoundError:
            continue
        raise ValueError("occupied destination")
    return {k: str(v) for k, v in outputs.items()}


def recorder():
    topics = ["/clock", "/tf", "/tf_static", "/kg_share", "/nsk/convergence"]
    for n in range(5):
        topics.extend([f"/robot_{n}/odom", f"/robot_{n}/scan",
                       f"/model/robot_{n}/pose", f"/robot_{n}/joint_states"])
    later = ["/robot_4/map", "/robot_4/map_metadata"]
    require(set(topics) == publishers.REQUIRED and
            set(topics + ["/robot_4/cmd_vel"]) == publishers.BEFORE_EXPLORE, "publisher contract")
    return dict(topics_before_explore=sorted(publishers.BEFORE_EXPLORE), later=later,
                required_publishers=sorted(topics), record_topics=topics + later + ["/robot_4/cmd_vel"])


def schedule(abort):
    require((storage.FLOOR, storage.STOP, storage.LAUNCH) ==
            (10_000_000_000, 11_931_423_488, 13_683_266_304), "storage contract")
    return dict(
        registered_window_sim_s=1200, grace_s=5,
        window_anchor="last clock at or before first nonzero K4 command", inclusive=True,
        readiness=dict(r3_timeout_s=120, spawns=[0, 1, 2, 3, 4], publisher_timeout_s=60,
                       publisher_poll_s=1, publisher_gate="common endpoint GIDs across both sweeps",
                       recorder_tries=5, retry_s=3, subscription_timeout_s=120,
                       require=["advertisement text", "bag start text", "live recorder", "open MCAP"]),
        goal_timeout_wall_s=300, stop_from_goal_wall_s="1230/0.90",
        shutdown=dict(order=["record", "explore", "sim"], flush_s=120, launch_int_s=60,
                      deferred_bridge_int_s=5, term_s=30, kill_wait_s=5,
                      flush=["Recording stopped", "metadata.yaml"], prebag_abort_sha256=abort),
        storage_bytes=dict(floor=storage.FLOOR, active_stop=storage.STOP, launch=storage.LAUNCH,
                           preferred=17_179_869_184))


def roles(run, out, paths, plugin_path):
    evidence = Path(out["evidence"])
    env = {r: dict(ROS_LOG_DIR=str(evidence / "roslogs" / r)) for r in ("sim", "record", "explore")}
    env["record"].update(RUN=run, EXPLORER="4")
    env["sim"].update(GZ_PARTITION=run, K4_TRACE_DIR=out["trace"],
                      GZ_SIM_INSTALL_PREFIX=str(evidence / "prefix"),
                      GZ_SIM_SYSTEM_PLUGIN_PATH=plugin_path, LD_LIBRARY_PATH=paths)
    child = dict(SERVICE_DIR=str(evidence / "service"), LD_DEBUG="bindings",
                 LD_DEBUG_OUTPUT=str(evidence / "bindings"),
                 LD_LIBRARY_PATH=str(BUILD.absolute()) + ":" + paths)
    prefix = writers.launch_flags(child, (D / "exec_pose.sh").absolute(), BUILD.absolute() / "passive")
    commands = dict(
        sim=["ros2", "launch", "nsk_swarm", "swarm_sim.launch.py", "headless:=true",
             "nav_robots:=[4]", "truth_odom_robots:=[4]", "seed:=0",
             "world_path:=" + str(WORLD.absolute()), "world_name:=room_74", "--noninteractive", *prefix],
        record=["bash", "experiments/slam/record_run.sh"],
        explore=["ros2", "launch", "nsk_swarm", "explore.launch.py", "robot_id:=4",
                 "scan_matching:=false", "free_space_relay:=true"])
    return dict(commands=commands, role_env=env, bridge_trace_env=dict(env["sim"], **child))


def verification(run, routes):
    return dict(
        native=["native/launch.log", "native/explore-launch.log"],
        evidence=["acquisition.json", "processes.json", "space.jsonl", "launch-spent",
                  "sim.log", "record.log", "explore.log", "live.log",
                  "children.csv", "shutdown.json", "bindings.{pose_bridge}", "trace-only.report.json",
                  "window-audit.json", "bag_check.log", run + ".npz"],
        bindings=sorted(writer_proc.REQUIRED), trace_writers=shutdown.WRITERS,
        service_files=["boundary", "footer", "callbacks.bin", "samples.bin"],
        service_topics=[r.split("@")[0] for r in routes],
        boundary_counts=list("RDOCS"), clock_step_ns=10_000_000, pose_step_ns=50_000_000,
        capacities=dict(clock=262144, pose=65536, calibrations=4096, callbacks=2000000,
                        samples=1000000, receiver=131080, batch=256),
        mcap=dict(clock="/clock", pose="/model/robot_4/pose", transform="/tf",
                  frames=["robot_4/odom", "robot_4/base_footprint"]),
        joins=["E", "R low", "D", "callback entry", "B", "P", "callback exit"],
        cutoff_after=["ending clock emission", "MCAP window end before lower cutoff bound"],
        shutdown_order=["cutoff", "drained", "joined", "first shared final calibration"])


def sources(inputs):
    for path in (S / "review_plan.py", S / "static_inputs.py"):
        inputs.files[str(path)] = sha(read(path))
    for path in (S / "writers.py", S / "writer_proc.py", S / "publishers.py", S / "storage.py",
                 S / "supervise.py", D / "objects.py", D / "verify.py", D / "shutdown.py",
                 D / "probe.cc", D / "receiver/events.hh",
                 D / "prepare_prefix.sh", D / "exec_pose.sh", D / "receiver/bridge/export/invocation.py",
                 Path("docs/specs/SPEC_b3.md"), Path("docs/specs/SPEC_b3_step2.md"),
                 Path("experiments/corpus/run_one.py"), Path("experiments/corpus/run_runtime.py"),
                 Path("experiments/corpus/build_offline.py"), Path("experiments/slam/record_run.sh"),
                 Path("experiments/slam/check_run_bag.py"), Path("experiments/analysis/run_health.py"),
                 A / "children.py", A / "extract.py", P / "after.py", P / "live_gate.py", P / "post.sh"):
        inputs.get(path)


def _construct(run, head):
    out = destinations(LOGS.absolute(), run)
    inputs = Inputs()
    sources(inputs)
    _, overlay, lib, _, lib_sha = next(line.split() for line in
        inputs.get(P / "host-before.log").decode().splitlines() if line.startswith("extfix "))
    loader_env = decode(inputs.get(A / "loader-env.json"))
    ld = loader_env["LD_LIBRARY_PATH"]
    base = ld.split(":", 1)[1]
    inherited(os.environ, base, overlay)
    paths = [Path(p) for p in ld.split(":")]
    require(paths[0] == (TIMING / "overlay").absolute() and len(set(paths)) == len(paths)
            and all(p.is_absolute() and ".." not in p.parts for p in paths), "loader paths")
    plugins = loader_env["GZ_SIM_SYSTEM_PLUGIN_PATH"]
    require(plugins == f"{paths[0]}:{VENDOR}/lib/gz-sim-8/plugins", "plugin paths")
    for folder in [*paths, VENDOR / "share", VENDOR / "lib/gz-sim-8/plugins", BUILD.absolute()]:
        directory(folder)

    world_sha = sha(inputs.get(WORLD))
    truth = decode(inputs.get(TRUTH))
    require(truth["seed"] == 74 and truth["sdf_sha256"] == world_sha and
            truth["spawns"][4] == [0.53, -0.73, 0.0], "room 74 truth")
    routes = launch(inputs)
    plan = dict(
        schema=SCHEMA, review_only=True, run=run, branch="main", revision=head,
        scope="room74-k4-timing", attempt=None, engine_seed=0, robot=4,
        world=str(WORLD), truth=str(TRUTH), world_sha256=world_sha, truth_sha256=inputs.files[str(TRUTH)],
        spawn=truth["spawns"][4][:2], package_sha256=sha(inputs.get(PACKAGES)),
        overlay_check=overlay, overlay_library=dict(path=lib, sha256=lib_sha),
        sourced_ld_library_path=base, prefix_links={"share": str(VENDOR / "share"),
                                                   "lib/gz-sim-8/plugins": str(paths[0])},
        scheduler_sampler=True, sampler_sleep_ms=10,
        receiver=dict(variant="passive", topic="/model/robot_4/pose", stages=["R", "D"],
                      file="receiver-{pose_bridge}.csv", destination="receiver", io_thread="ZMQbg/IO/0"),
        writers=objects(inputs, paths, routes), verification=verification(run, routes),
        **roles(run, out, ld, plugins), **out, **recorder(), **schedule(sha(inputs.get(B / "record.log"))))
    _, argv, env = writers.contract(plan)
    require(env[writers.POSE] == plan["bridge_trace_env"], "prefix environment")
    plan["writer_argv"] = argv  # clock's final generated parameter filename is runtime-only
    plan["manifest_sha256"] = sha(canonical(inputs.files))
    return dict(plan=plan, manifest=inputs.files)


def build(run, expected_revision):
    """Return (canonical bytes, detached SHA-256). No output path, overrides or live mode."""
    require(type(expected_revision) is str and revision() == expected_revision, "repository revision")
    artifact = _construct(run, expected_revision)
    require(revision() == expected_revision, "revision changed")
    raw = canonical(artifact)
    return raw, sha(raw)


def verify(raw, digest, run, expected_revision):
    """Validate against external expectations and freshly read inputs. Return no launch object."""
    require(type(raw) is bytes and type(digest) is str and sha(raw) == digest, "review digest")
    artifact = decode(raw)
    require(canonical(artifact) == raw, "noncanonical review")
    # Closed schema by reconstruction. No paths, role settings or pins from the
    # untrusted document are used as instructions, even with a recomputed hash.
    expected, _ = build(run, expected_revision)
    require(raw == expected, "review differs from authoritative reconstruction")
