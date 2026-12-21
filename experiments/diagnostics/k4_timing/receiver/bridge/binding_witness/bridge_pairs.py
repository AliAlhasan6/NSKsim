"""W5c.2 pilot. No default dispatch. See supervisor/W5c2a.md before any use."""
import argparse
import os
import signal
import subprocess

from . import bridge_contract as c, bridge_runtime as rt, bridge_review as review
from .bridge_contract import BUILD, ORDER, X, canonical, require, sha, si


def private(path):
    si.directory(path.absolute())
    info = path.stat()
    require(info.st_uid == os.getuid() and info.st_mode & 0o777 == 0o700 and
            info.st_dev == si.LOGS.stat().st_dev, "private destination")


def clean(revision):
    require(si.revision() == revision and os.getuid() != 0, "reviewed main revision")
    subprocess.run(["/usr/bin/git", "diff", "--quiet", "--no-ext-diff", revision, "--"],
                   env=c.elf.ENV, check=True, timeout=15)


def prepare(revision):
    clean(revision)
    rt.preflight()
    require(not os.path.lexists(X), "occupied output")
    operation = os.urandom(16).hex()
    m = c.static(revision, operation)
    BUILD.mkdir(mode=0o700)
    private(BUILD)
    c.compile_observer(BUILD, c.approved(m))
    with (BUILD/"manifest.json").open("xb") as f:
        f.write(canonical(c.built(m)))
        f.flush()
        os.fsync(f.fileno())
    print(operation, sha(si.read(BUILD/"manifest.json")), flush=True)


def checked(revision, operation, digest):
    private(BUILD)
    raw = si.read(BUILD/"manifest.json")
    require(sha(raw) == digest, "independent build receipt")
    manifest = c.built(c.static(revision, operation))
    require(canonical(manifest) == raw, "build or inputs changed")
    return manifest


def run(args):
    require(args.authorize == "WORK-APPROVED-W5C2B-"+args.operation, "explicit pilot release required")
    clean(args.revision)
    rt.preflight()
    m = checked(args.revision, args.operation, args.build_sha256)
    owner = dict(manifest=m, parent=os.getpid(), affinity=sorted(os.sched_getaffinity(0)))
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, rt.cancel)
    X.mkdir(mode=0o700)
    private(X)
    rt.save(X/"operation.json", owner)
    frozen = review.inventory(X)
    reports = {}
    error = None
    try:
        for label in ORDER:
            rt.deadline(float("inf"))
            private(X)
            clean(args.revision)
            rt.preflight()
            checked(args.revision, args.operation, args.build_sha256)
            print(label, flush=True)
            rt.arm(label, owner, args.authorize)
            frozen[label+"/"] = None
            frozen.update({label+"/"+k: v for k, v in review.inventory(X/label).items()})
            print("through", label, sha(canonical(frozen)), flush=True)
            reports[label] = review.assess(X/label, label, m, owner)
            require(not reports[label]["findings"], f"{label} failed")
            checked(args.revision, args.operation, args.build_sha256)
            rt.deadline(float("inf"))
    except BaseException as exc:
        error = repr(exc)
    final = review.inventory(X)
    if final != frozen:
        error = (error or "")+" incomplete or changed inventory"
    receipt = dict(inventory=final, reports=reports, error=error)
    rt.save(X/"receipt.json", receipt)
    print("receipt", sha(canonical(receipt)), flush=True)
    require(error is None, error)


def main(argv=None):
    cli = argparse.ArgumentParser(allow_abbrev=False)
    sub = cli.add_subparsers(dest="action", required=True)
    for name in ("prepare", "run", "verify"):
        command = sub.add_parser(name, allow_abbrev=False)
        command.add_argument("--revision", required=True)
        if name != "prepare":
            command.add_argument("--operation", required=True)
            command.add_argument("--build-sha256", required=True)
        if name == "run":
            command.add_argument("--authorize", required=True)
        if name == "verify":
            command.add_argument("--receipt-sha256", required=True)
    args = cli.parse_args(argv)
    if args.action == "verify":
        private(X)
        m = checked(args.revision, args.operation, args.build_sha256)
        outcome = review.verify(X, m, args.receipt_sha256)
        print(canonical(outcome).decode())
        require(outcome["complete"], "incomplete pilot")
    else:
        os.umask(0o077)
        if args.action == "prepare":
            prepare(args.revision)
        else:
            run(args)


if __name__ == "__main__":
    main()
