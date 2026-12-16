"""One acquisition-style launch action. Only the CLI supplies the prefix."""
import json
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    case = Path(os.environ["BRIDGE_CASE"])
    topics = json.loads((case/"spec.json").read_text())["topics"]

    def report(event, context):
        status = dict(leader=os.getpid(), pid=event.pid, code=event.returncode)
        (case/"exit.json").write_text(json.dumps(status, indent=2))
        return []

    return LaunchDescription([ExecuteProcess(
        cmd=["ros2", "run", "ros_gz_bridge", "parameter_bridge", *topics],
        output="screen", on_exit=report)])
