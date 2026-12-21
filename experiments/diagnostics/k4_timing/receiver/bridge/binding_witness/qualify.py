"""One fixed synthetic experiment, no target or environment arguments."""
import fcntl
import os
from pathlib import Path
import select
import sys
import signal
import subprocess
import tempfile
import time

from inventory import ENV, fingerprint, inventory, limits, require
from verify import HEADER, MAGIC, SCHEMA, SIZE, canonical, digest, review, schedule
from report import summarize

HERE = Path(__file__).resolve().parent
now = time.monotonic_ns


def build(root):
    def cc(name, *args):
        subprocess.run(["/usr/bin/gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-std=c11",
                        "-Wl,-z,lazy", *args, "-o", root / name], cwd=HERE, check=True,
                       timeout=20, preexec_fn=lambda: limits(True), env=dict(ENV, TMPDIR=str(root)))

    cc("observer.so", "-fPIC", "-shared", "-fno-plt", f'-DROOT="{root}"', "observer.c")
    for name in ("caller", "other"):
        cc(name + ".so", "-fPIC", "-shared", name + ".c")
    for name in ("toy", "negative"):
        cc(name, "-DNEGATIVE" if name == "negative" else "-DPOSITIVE", "-no-pie", "-rdynamic",
           "-pthread", "toy.c", "-Wl,--no-as-needed", root / "caller.so", root / "other.so")
    return inventory(root)


def execute(root, label, mode, local):
    for name, obj in local.items():
        require(all(obj[key] == value for key, value in fingerprint(root / name).items()),
                "substituted fixture")
    argv = [str(root / ("negative" if mode == "wrong" else "toy"))]
    if mode in ("kill", "repeat"):
        argv.append(mode)
    env = ENV if mode in ("off", "missing") else dict(ENV, LD_AUDIT=str(root / "observer.so"))
    token = os.urandom(16)
    capacity = 8 if mode == "overflow" else 64
    fd = os.memfd_create("w5c1", os.MFD_ALLOW_SEALING)
    output = root / (label + ".out")
    try:
        os.ftruncate(fd, SIZE)
        initial = HEADER.pack(MAGIC, token, capacity, *([0] * 7))
        require(os.pwrite(fd, initial, 0) == HEADER.size, "journal initialization")
        fcntl.fcntl(fd, fcntl.F_ADD_SEALS, fcntl.F_SEAL_SHRINK | fcntl.F_SEAL_GROW)
        with output.open("xb") as stream:
            start = now()
            pid = os.fork()
            if pid == 0:
                try:
                    os.dup2(stream.fileno(), 1)
                    os.dup2(1, 2)
                    os.dup2(fd, 3, inheritable=True)
                    os.set_inheritable(3, True)
                    os.closerange(4, 1 << 20)
                    limits()
                    os.chdir(root)
                    os.execve(argv[0], argv, env)
                finally:
                    os._exit(125)
            try:
                handle = os.pidfd_open(pid)
                try:
                    timeout = not select.select([handle], [], [], 5)[0]
                finally:
                    os.close(handle)
            except BaseException:
                os.kill(pid, signal.SIGKILL)
                os.wait4(pid, 0)
                raise
            if timeout:
                os.kill(pid, signal.SIGKILL)
            waited, status, usage = os.wait4(pid, 0)
            end = now()
        fcntl.fcntl(fd, fcntl.F_ADD_SEALS, fcntl.F_SEAL_WRITE | fcntl.F_SEAL_SEAL)
        raw = os.pread(fd, SIZE, 0)
    finally:
        os.close(fd)
    with (root / (label + ".bin")).open("xb") as stream:
        stream.write(raw)
    return dict(label=label, mode=mode, argv=argv, env=env, token=token.hex(), pid=pid,
                waited=waited, status=status, code=os.waitstatus_to_exitcode(status),
                timeout=timeout, start=start, end=end, user=usage.ru_utime, system=usage.ru_stime,
                journal=digest(raw), output=digest(output.read_bytes()))


if __name__ == "__main__":
    require(len(sys.argv) == 1, "no arguments supported")
    root = Path(tempfile.mkdtemp(prefix="w5c1-", dir="/tmp"))
    print(root, flush=True)
    spec = build(root)
    rows = []
    for label, mode in schedule():
        row = execute(root, label, mode, spec["local"])
        rows.append(row)
        with (root / "native.jsonl").open("ab") as stream:
            stream.write(canonical(row) + b"\n")
    receipt = canonical(dict(schema=SCHEMA, inventory=spec, runs=rows))
    (root / "receipt.json").write_bytes(receipt)
    seal = digest(receipt)
    print("receipt.json", seal, flush=True)
    results = review(root, seal)
    (root / "results.json").write_bytes(canonical(results))
    summary = summarize(results)
    (root / "summary.json").write_bytes(canonical(summary))
    print("summary.json", digest(canonical(summary)))
