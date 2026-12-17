"""One private Jazzy observer for the duration of a diagnostic recorder gate."""
from contextlib import contextmanager
import time

REQUIRED = {"/clock", "/tf", "/tf_static", "/kg_share", "/nsk/convergence"}
for i in range(5):
    REQUIRED.add(f"/model/robot_{i}/pose")
    REQUIRED.update(f"/robot_{i}/{suffix}" for suffix in ("odom", "scan", "joint_states"))
BEFORE_EXPLORE = REQUIRED | {"/robot_4/cmd_vel"}


@contextmanager
def observer():
    import rclpy
    from rclpy.context import Context

    # Leave the supervisor's SIGINT/SIGTERM handling alone. No CLI daemon.
    context = Context()
    context.init(args=[], initialize_logging=False)
    try:
        node = rclpy.create_node("k4_recorder_gate", context=context, enable_rosout=False,
                                 start_parameter_services=False)
        try:
            yield node
        finally:
            node.destroy_node()
    finally:
        context.shutdown()


def snapshot(node):
    # Jazzy queries endpoints per topic. Bracket a common instant with two
    # sweeps and count only publisher identities present on both sides.
    def sweep():
        return {topic: {bytes(p.endpoint_gid) for p in node.get_publishers_info_by_topic(topic)}
                for topic in sorted(REQUIRED)}

    before = sweep()
    after = sweep()
    return {t: len(ids & after[t]) for t, ids in before.items()}


def wait_for_publishers(attempt):
    clock = attempt.rt.monotonic
    start = clock()
    polls = attempt.record["publisher_polls"] = []
    timeout = "publisher timeout"
    with observer() as node:
        def ready():
            if clock() - start >= 60:
                raise ValueError(timeout)
            begin = time.monotonic_ns()
            counts = snapshot(node)
            subscribers = {t: node.count_subscribers(t) for t, n in counts.items() if not n}
            end = time.monotonic_ns()
            polls.append(dict(start_ns=begin, latency_ns=end - begin, counts=counts,
                              subscribers_without_publisher=subscribers))
            if clock() - start > 60:
                raise ValueError(timeout)
            return all(counts.get(topic, 0) > 0 for topic in REQUIRED)

        attempt.wait(ready, max(0, 60 - (clock() - start)), timeout)
