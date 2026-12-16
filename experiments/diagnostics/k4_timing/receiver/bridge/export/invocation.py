"""Render a review artifact only. No acquisition or directory creation."""
import json
from pathlib import Path
import shlex
import sys


def launch_flags(child, script, install):
    prefix = ["/usr/bin/env"]
    for k in ("K4_TEST_INJECT", "SERVICE_CONTROL", "LD_PRELOAD", "LD_AUDIT"):
        prefix.extend(["-u", k])
    for k in ("LD_LIBRARY_PATH", "SERVICE_DIR", "LD_DEBUG", "LD_DEBUG_OUTPUT"):
        prefix.append(k+"="+child[k])
    prefix.extend(["/bin/bash", str(script), str(install)])
    return ["--launch-prefix", shlex.join(prefix), "--launch-prefix-filter", "^ros2$"]


if __name__ == "__main__":
    logs = Path("experiments/logs/b3test").resolve()
    old = "b3test_room74_k4_timing_03"
    new = "b3test_room74_k4_timing_04"
    dest = logs/(new+"_evidence")
    acq = json.loads((logs/(old+"_evidence")/"acquisition.json").read_text())
    case = Path(sys.argv[1])/"prefix"
    spec = json.loads((case/"spec.json").read_text())
    actual = json.loads((case/"runtime.json").read_text())
    script, install = spec["prefix"], spec["install"]
    assert spec["leader"][-4:] == launch_flags(spec["child"], script, install)
    assert all(actual["env"][k] == v for k,v in spec["child"].items())
    assert actual["argv"][1:] == spec["topics"] and len(spec["topics"]) == 26
    sim = {k:v.replace(old,new) for k,v in acq["role_env"]["sim"].items()}
    assert sim["GZ_PARTITION"] == new and Path(sim["K4_TRACE_DIR"]).name == new
    child = dict(spec["child"], K4_TRACE_DIR=sim["K4_TRACE_DIR"], SERVICE_DIR=str(dest/"service"),
                 LD_DEBUG_OUTPUT=str(dest/"bindings"))
    assert child["LD_LIBRARY_PATH"].split(":",1)[1] == sim["LD_LIBRARY_PATH"]
    cmd = acq["commands"]["sim"]
    assert cmd[-4] == "--launch-prefix" and cmd[-2:] == ["--launch-prefix-filter", "^ros2$"]
    proposed = cmd[:-4]+launch_flags(child, script, install)
    print(json.dumps(dict(review_only=True, simulator_role_env=sim, simulator_role_argv=proposed,
                          bridge_after_exec=actual["argv"], bridge_trace_env=child,
                          expected_objects=actual["libs"], sampler_sleep_ms=10), indent=2))
