"""Fingerprint baseline/diagnostic libraries, or verify the objects mapped by a PID."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

HERE = Path(__file__).resolve().parent
SITES = HERE.parents[2] / "experiments/logs/b3test/room74_k4_r10_2566c29/inspection/probe_sites.txt"
VENDOR = Path("/opt/ros/jazzy/opt/gz_sim_vendor/lib")
BASE = dict(plugin=VENDOR/"gz-sim-8/plugins/libgz-sim8-pose-publisher-system.so.8.15.0",
            core=VENDOR/"libgz-sim8.so.8.15.0", bridge=Path("/opt/ros/jazzy/lib/libros_gz_bridge.so"))
ROLES = {"sim": ("core", "plugin", "probe"), "bridge": ("bridge", "probe"),
         "offline": ("core", "plugin", "bridge", "probe")}


def identity(path):
    with path.open("rb") as f:
        digest = hashlib.file_digest(f, "sha256").hexdigest()
    notes = subprocess.check_output(["readelf", "-n", path], text=True)
    return dict(path=str(path.resolve()), sha256=digest, build_id=re.search(r"Build ID: (\w+)", notes)[1])


def baseline():
    sites = SITES.read_text()
    result = {key: identity(path) for key, path in BASE.items()}
    for key, item in result.items():
        expected = f"{BASE[key]}\nBuild ID: {item['build_id']}\nSHA-256\n{item['sha256']}\n"
        if expected not in sites:
            raise ValueError(f"{key} differs from the inspected production build")
    return result


def mapped(pid, role, manifest):
    mappings = Path(f"/proc/{pid}/maps").read_text().splitlines()
    result = {}
    for key in ROLES[role]:
        expected = manifest[key]
        path = Path(expected["path"])
        prefix = path.name.split(".so")[0] + ".so"
        matches = {tuple(line.split(maxsplit=5)[3:]) for line in mappings
                   if len(line.split(maxsplit=5)) == 6 and
                   Path(line.split(maxsplit=5)[5]).name.startswith(prefix)}
        stat = path.stat()
        if not matches or any(name != str(path) or int(ino) != stat.st_ino or
                              tuple(int(x, 16) for x in dev.split(":")) !=
                              (os.major(stat.st_dev), os.minor(stat.st_dev))
                              for dev, ino, name in matches):
            raise ValueError(f"PID {pid}: {key} missing, replaced, or conflicting: {matches}")
        result[key] = identity(path)
        if result[key] != expected:
            raise ValueError(f"PID {pid}: {key} identity mismatch")
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=["baseline", "diagnostic", "maps", "load-test"])
    p.add_argument("--overlay", type=Path)
    p.add_argument("--manifest", type=Path)
    p.add_argument("--pid", type=int)
    p.add_argument("--role", choices=ROLES)
    a = p.parse_args()
    if a.action == "baseline":
        output = baseline()
    elif a.action == "diagnostic":
        output = {key: identity(a.overlay/path.name) for key, path in BASE.items()}
        output["probe"] = identity(a.overlay/"libk4_timing.so")
        for key, prod in baseline().items():
            if output[key]["build_id"] == prod["build_id"]:
                raise ValueError(f"{key} has baseline identity")
    else:
        manifest = json.loads(a.manifest.read_text())
        if a.action == "load-test":
            import ctypes
            handles = [ctypes.CDLL(manifest[key]["path"]) for key in ROLES["offline"]]
            output = mapped(os.getpid(), "offline", manifest)
        else:
            output = mapped(a.pid, a.role, manifest)
    print(json.dumps(output, indent=2))
