"""One independent ROS observer or one Gazebo source on the supervisor's private domain."""
import csv
import hashlib
import json
from pathlib import Path
import struct
import sys
import time

role, path, schedule = sys.argv[1:]
folder = Path(path)
args = json.loads((folder / "spec.json").read_text())["topics"]
names = [a.split("@")[0] for a in args]
tf = names.index("/tf")
now = time.monotonic_ns


def save(name, header, rows):
    with (folder / name).open("x") as f:
        writer = csv.writer(f)
        writer.writerow(header.split())
        writer.writerows(rows)


def observe():
    import rclpy
    from rosidl_runtime_py.utilities import get_message

    rclpy.init()
    node = rclpy.create_node("k4_offline_observer")
    rows = []

    def callback(i):
        def receive(msg, info):
            at = now()
            sec, ns = struct.unpack_from("<iI", msg, 8 if i == tf else 4)
            rows.append((i, sec*10**9+ns, at, info["source_timestamp"], info["received_timestamp"]))
        return receive

    subs = {i: node.create_subscription(get_message(a.split("@")[1].split("[")[0]),
                                        names[i], callback(i), 1024, raw=True)
            for i, a in enumerate(args) if not names[i].endswith("/cmd_vel")}
    deadline = now() + 30000000000
    while not all(s.get_publisher_count() == 1 for s in subs.values()):
        assert now() < deadline
        rclpy.spin_once(node, timeout_sec=.02)

    def graph():
        result = {}
        for a, name in zip(args, names):
            pub, = node.get_publishers_info_by_topic(name)
            reverse = [s for s in node.get_subscriptions_info_by_topic(name)
                       if s.node_name != node.get_name()]
            assert len(reverse) == int(a.count("@") == 2)
            result[name] = [pub.topic_type, str(pub.qos_profile),
                            [str(s.qos_profile) for s in reverse], list(pub.endpoint_gid)]
        return result

    start = graph()
    (folder / "graph.json").write_text(json.dumps(start, indent=2))
    (folder / "ready").touch()
    while not (folder / "done").exists():
        assert now() < deadline
        rclpy.spin_once(node, timeout_sec=.025)
    assert graph() == start
    save("observed.csv", "topic stamp callback source_real received_real", rows)
    node.destroy_node()
    rclpy.shutdown()


def publish():
    from gz.transport13 import Node
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.model_pb2 import Model
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.odometry_pb2 import Odometry

    node = Node()
    templates = {}
    for i, name in enumerate(names):
        robot = f"robot_{i//5}"
        if name.endswith("/pose"):
            msg = Pose(name=robot)
            msg.orientation.w = 1
        elif name.endswith("/odom"):
            msg = Odometry()
            msg.pose.orientation.w = 1
            msg.twist.linear.x = .2
        elif name.endswith("/joint_states"):
            msg = Model(name=robot)
            for side in ["left", "right"]:
                joint = msg.joint.add(name=f"wheel_{side}_joint")
                joint.axis1.position = .2
        elif name.endswith("/scan"):
            msg = LaserScan(count=360, vertical_count=1, angle_step=.01745, range_max=12)
            msg.ranges.extend([2.] * 360)
            msg.intensities.extend([1.] * 360)
        elif i == tf:
            msg = Pose_V()
            msg.pose.add().orientation.w = 1
        else:
            assert name.endswith("/cmd_vel")
            continue
        templates[i] = msg

    pubs = {i: node.advertise(names[i], type(m)) for i, m in templates.items()}
    plan = []
    digest = hashlib.sha256()
    for row in csv.DictReader(open(schedule)):
        offset, stream, stamp = map(int, row.values())
        i = min(stream, tf)
        stamp += stream - i  # distinguish the four same-stamp TF messages
        msg = templates[i]
        msg.header.stamp.sec, msg.header.stamp.nsec = divmod(stamp, 10**9)
        if i == tf:
            msg.pose[0].name = f"robot_{stream-i}"
            msg.pose[0].header.CopyFrom(msg.header)
        data = msg.SerializeToString()
        digest.update(struct.pack("<qqqi", offset, i, stamp, len(data)) + data)
        plan.append((offset, i, stamp, pubs[i], data, msg.DESCRIPTOR.full_name))
    (folder / "payload.sha256").write_text(digest.hexdigest() + "\n")
    deadline = now() + 12000000000
    while not (folder / "go").exists() or not all(p.has_connections() for p in pubs.values()):
        assert now() < deadline
        time.sleep(.02)
    time.sleep(.35)
    start = now()
    rows = []
    for offset, i, stamp, pub, data, typ in plan:
        due = start + offset
        delay = due - now()
        if delay > 0:
            time.sleep(delay / 1e9)
        e = now()
        assert pub.publish_raw(data, typ)
        rows.append((i, stamp, due, e, now(), len(data)))
    time.sleep(.5)
    assert all(p.has_connections() for p in pubs.values())
    save("sent.csv", "topic stamp due E returned bytes", rows)


assert __debug__
if role == "observe":
    observe()
else:
    assert role == "publish"
    publish()
