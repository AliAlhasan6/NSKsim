"""One real ros_gz_bridge launch action. Only this process gets the private prefix."""
import json
import os
from pathlib import Path
import resource
import shlex

from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    case = Path(os.environ['BRIDGE_CASE'])
    spec = json.loads((case/'spec.json').read_text())
    # No other child runs under this launch leader. Measure the complete
    # lifetime including exec, startup, shutdown and deferred writer export.
    start = resource.getrusage(resource.RUSAGE_CHILDREN)

    def report(event, context):
        end = resource.getrusage(resource.RUSAGE_CHILDREN)
        record = dict(leader=os.getpid(), pid=event.pid, code=event.returncode,
                      user=end.ru_utime-start.ru_utime, system=end.ru_stime-start.ru_stime)
        (case/'exit.json').write_text(json.dumps(record, indent=2))
        return []

    return LaunchDescription([ExecuteProcess(
        cmd=['ros2','run','ros_gz_bridge','parameter_bridge',*spec['topics']],
        prefix=shlex.join(['/bin/bash',spec['prefix'],spec['install']]),
        additional_env=spec['child'], output='screen', on_exit=report)])
