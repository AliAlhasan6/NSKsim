"""List native call instructions around the diagnostic sites in the built objects."""
from pathlib import Path
import re
import subprocess
import sys
import json

manifest = json.loads(Path(sys.argv[1]).read_text())
for role, patterns in {
    "core": [r" T .*SimulationRunner::PublishStats\(\)"],
    "plugin": [r" T .*PosePublisherPrivate::PublishPoses\("],
    "bridge": [r" [TW] .*Factory<geometry_msgs::msg::PoseStamped_.*create_gz_subscriber.*_M_invoke\(",
               r" [TW] .*Factory<rosgraph_msgs::msg::Clock_.*create_gz_subscriber.*_M_invoke\("],
}.items():
    path = manifest[role]["path"]
    symbols = subprocess.check_output(["nm","-DCS","--defined-only",path],text=True).splitlines()
    for pattern in patterns:
        matches = [s for s in symbols if re.search(pattern,s)]
        if len(matches) != 1:
            raise ValueError(f"{path}: expected one symbol for {pattern}: {matches}")
        symbol = matches[0]
        address, size = (int(s,16) for s in symbol.split()[:2])
        cmd = ["objdump","-Cd",f"--start-address={address:#x}",f"--stop-address={address+size:#x}",path]
        lines = subprocess.check_output(cmd,text=True).splitlines()
        calls = [s for s in lines if re.search(r"\b(call|jmp)\b",s) and
                 any(word in s for word in ("k4::","Publisher::Publish(","convert_gz_to_ros(",
                                            "gz_callback(","rcl_publish@","do_inter_process_publish(","::publish("))]
        print(path, symbol, *calls, sep="\n")
        taps = [i for i, line in enumerate(calls) if "k4::append(" in line]
        if role == "bridge":
            conversions = [i for i, line in enumerate(calls) if "convert_gz_to_ros(" in line]
            sends = [i for i, line in enumerate(calls)
                     if "rcl_publish@" in line or "do_inter_process_publish(" in line]
            if len(taps) != 2 or not (taps[0] < min(conversions) < taps[1] < min(sends)):
                raise ValueError("expected entry, conversion, publication tap, ROS publish")
        elif len(taps) != 1 or not any("Publisher::Publish(" in line for line in calls):
            raise ValueError("expected Gazebo publish and emission tap")
