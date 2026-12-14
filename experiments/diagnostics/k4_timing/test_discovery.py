"""Check actual PosePublisher selection under the supplied simulator environment."""
import argparse
import json
import os
from pathlib import Path
import subprocess

from objects import mapped


def check(executable, manifest):
    env = os.environ.copy()
    env.pop("K4_TRACE_DIR", None)
    with subprocess.Popen([executable], env=env, stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, text=True) as child:
        if child.stdout.readline() != "loaded\n":
            raise RuntimeError("SystemLoader did not instantiate PosePublisher")
        result = mapped(child.pid, "sim", manifest)
        child.communicate(timeout=10)
        if child.returncode:
            raise RuntimeError(f"discovery process exited {child.returncode}")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    print(json.dumps(check(args.executable, json.loads(args.manifest.read_text())), indent=2))
