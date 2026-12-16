"""Rejection checks on disposable copies of the clean short run."""
import json
from pathlib import Path
import shutil
import struct
import sys
import tempfile

from audit import audit, logs


def change_json(path, edit):
    item = json.loads(path.read_text())
    edit(item)
    path.write_text(json.dumps(item))


def corrupt_tid(path):
    with path.open("r+b") as f:
        f.seek(40)
        f.write(struct.pack("<i", -1))


def check(source, tmp, name, mutate, reason):
    case = tmp/"trial"
    shutil.copytree(source, case)
    mutate(case)
    try:
        problems = " ".join(audit(case)["issues"])
    except ValueError as exc:
        problems = str(exc)
    if reason not in problems:
        raise AssertionError((name, reason, problems))
    print("REJECT", name, reason)
    shutil.rmtree(case)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    source = root/"short"
    assert not audit(source)["issues"]
    assert shutil.disk_usage(logs).free > 10500000000
    with tempfile.TemporaryDirectory(dir=logs) as scratch:
        def test(name, mutate, reason):
            check(source, Path(scratch), name, mutate, reason)

        test("child", lambda c: change_json(c/"exit.json", lambda d: d.update(code=-9)),
             "bridge exit -9")
        test("injection", lambda c: change_json(c/"runtime.json",
             lambda d: d["env"].update(K4_TEST_INJECT="0")), "active controls")
        test("passive-library", lambda c: change_json(c/"runtime.json",
             lambda d: d["libs"]["bridge"].update(sha256="wrong")), "library bridge")
        test("sample-target", lambda c: corrupt_tid(c/"service/samples.bin"), "different TID")
        test("callback", lambda c: (c/"service/callbacks.bin").write_bytes(b""), "callback byte count")
        test("footer", lambda c: (c/"service/footer").unlink(), "missing ['footer']")
        test("reader", lambda c: next(c.glob("export_*/receiver-*.csv")).unlink(), "receiver-")
        test("writer", lambda c: next(c.glob("export_*/pose-B-*.csv")).unlink(), "pose-B-")
        test("drain", lambda c: change_json(c/"shutdown.json",
             lambda d: d["publisher"].update(end=d["start"])), "callback during export")
        test("worker", lambda c: change_json(c/"shutdown.json", lambda d:
             [e["tasks"].append(int((c/"service/footer").read_text().splitlines()[3].split()[1]))
              for e in d["events"] if e["name"]=="callbacks.bin"]), "sampler still present")
    bad = audit(root/"interrupt")
    assert bad["launch_exit"] == 0 and bad["child_exit"] == -9
    assert bad["interruption"]["state"] == "T" and bad["issues"]
    assert any("footer" in i for i in bad["issues"])
    print("REJECT interrupted export despite clean leader")
