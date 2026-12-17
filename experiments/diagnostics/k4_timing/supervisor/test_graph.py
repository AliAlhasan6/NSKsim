"""Private, localhost-only ROS participants. Both negative cases wait real seconds."""
import os
from pathlib import Path
import statistics
import subprocess
import sys
import threading
import time


def exercise(path, case):
    from fixture import Standins, REQUIRED
    from publishers import REQUIRED as supervised
    from rclpy.context import Context
    from rclpy import create_node
    from std_msgs.msg import String

    assert REQUIRED == supervised and len(REQUIRED) == 25
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    context = Context()
    context.init(args=[], initialize_logging=False)
    node = create_node("offline_source", context=context, enable_rosout=False)
    kg, monitor = "/kg_share", "/nsk/convergence"
    absent = {kg, monitor} if case == "delayed" else {kg if case == "missing" else monitor}
    for topic in sorted(REQUIRED - absent):
        node.create_publisher(String, topic, 1)
    if case == "subscriber":
        node.create_subscription(String, monitor, lambda _: None, 1)
        assert monitor in dict(node.get_topic_names_and_types()) and node.count_publishers(monitor) == 0
    rt = Standins(path, case)
    added = []

    def delayed():
        time.sleep(2)
        first = node.create_publisher(String, kg, 1)
        added.append(time.monotonic_ns())
        time.sleep(1.5)
        node.destroy_publisher(first)
        time.sleep(.5)
        node.create_publisher(String, monitor, 1)
        added.append(time.monotonic_ns())
        time.sleep(1.5)
        node.create_publisher(String, kg, 1)
        added.append(time.monotonic_ns())

    worker = threading.Thread(target=delayed)
    try:
        if case == "delayed":
            worker.start()
        report = rt.run()
    finally:
        if worker.is_alive():
            worker.join()
        node.destroy_node()
        context.shutdown()
    polls = report["publisher_polls"]
    delays = [p["latency_ns"]/1e6 for p in polls]
    elapsed = report["stages"]["recorder"]["wall_s"]
    print(case, os.environ["ROS_DOMAIN_ID"], "polls", len(polls), "ms min/median/max",
          min(delays), statistics.median(delays), max(delays), "recorder stage s", elapsed,
          "dispatch", rt.dispatched, "remaining", report["remaining"], flush=True)
    assert all(set(p["counts"]) == REQUIRED for p in polls)
    if case == "delayed":
        assert report["exit_code"] == 0 and rt.dispatched == ["sim", "record", "explore"]
        assert any(p["counts"][kg] and not p["counts"][monitor] for p in polls)
        assert any(p["counts"][monitor] and not p["counts"][kg] for p in polls)
        assert all(not all(p["counts"].values()) for p in polls[:-1])
        assert all(polls[-1]["counts"].values()) and polls[-1]["start_ns"] >= added[-1]
        print("delayed creation ns", added, "last publisher to poll ms",
              (polls[-1]["start_ns"] - added[-1])/1e6, flush=True)
    else:
        assert report["error"] == "publisher timeout" and 60 <= elapsed < 63
        assert rt.dispatched == ["sim"] and report["leader_exit"] == {"sim": 0}
        assert all(not p["counts"][next(iter(absent))] for p in polls)
        assert sum(polls[-1]["counts"].values()) == 24
        subscribers = polls[-1]["subscribers_without_publisher"]
        assert subscribers == ({kg: 0} if case == "missing" else {monitor: 1})
        print(case, "last poll subscribers without publisher", subscribers, flush=True)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("assertions required")
    root = Path(sys.argv[1])
    if len(sys.argv) == 3:
        exercise(root, sys.argv[2])
    else:
        jobs = []
        for i, case in enumerate(("delayed", "missing", "subscriber")):
            env = {k: v for k, v in os.environ.items() if not k.startswith(
                ("ROS_", "RMW_", "FASTRTPS_", "FASTDDS_"))}
            env.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                       ROS_DOMAIN_ID=str(60 + os.getpid() % 30 + i))
            jobs.append(subprocess.Popen([sys.executable, "-B", __file__, root/case, case], env=env))
        assert [p.wait(timeout=100) for p in jobs] == [0, 0, 0]
