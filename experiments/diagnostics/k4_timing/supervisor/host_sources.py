"""Read-only W3a sources. No discovery, polling loop, reservations or decisions."""
from datetime import datetime, timezone
import os
from pathlib import Path
import re
import shutil
import subprocess
import time

from . import storage, writer_proc

LOCKS = ("var/lib/dpkg/lock", "var/lib/dpkg/lock-frontend",
         "var/lib/apt/lists/lock", "var/cache/apt/archives/lock")
DATABASE = ("var/lib/dpkg/status", "var/lib/dpkg/updates", "var/lib/apt/lists")
SERVICES = ("apt-daily.service", "apt-daily-upgrade.service", "unattended-upgrades.service")
TIMERS = ("apt-daily.timer", "apt-daily-upgrade.timer")
MARKERS = {"systemd", "systemd-journal", "apt", "apt-get", "aptitude", "apt.systemd.dai",
           "dpkg", "dpkg-deb", "dpkg-preconfigu", "unattended-upgr"}
PROPERTIES = ("Id", "LoadState", "ActiveState", "SubState", "NextElapseUSecRealtime",
              "ActiveEnterTimestampMonotonic", "MainPID")


def read(operation, *args):
    """Report only fixed reasons. Never include a path, exception text or raw line."""
    try:
        return operation(*args)
    except writer_proc.Difference as exc:
        reason = "vanished" if exc.details["observed"] == "vanished" else "unstable_identity"
    except PermissionError:
        reason = "denied"
    except (NotImplementedError, AttributeError):
        reason = "unsupported"
    except subprocess.CalledProcessError:
        reason = "unit_query_failed"
    except subprocess.TimeoutExpired:
        reason = "timeout"
    except (OSError, ValueError, IndexError, KeyError, OverflowError, RuntimeError) as exc:
        reason = type(exc).__name__
    return {"error": reason}


def natural(value):
    n = int(value)
    if n < 0:
        raise ValueError
    return n


def single_field(path, key):
    value, = [line.split(":", 1)[1] for line in path.read_text().splitlines()
              if line.startswith(key + ":")]
    return value


def unit_rows(raw):
    result = {}
    for block in raw.strip().split("\n\n"):
        fields = {}
        for line in block.splitlines():
            key, value = line.split("=", 1)
            if key not in PROPERTIES or key in fields:
                raise ValueError
            fields[key] = value
        name = fields.pop("Id")
        if name in result or name not in SERVICES + TIMERS:
            raise ValueError
        for key in ("LoadState", "ActiveState", "SubState"):
            if not re.fullmatch("[a-z-]+", fields[key]):
                raise ValueError
        for key in ("ActiveEnterTimestampMonotonic", "MainPID"):
            if key in fields:
                fields[key] = natural(fields[key])
        # systemctl formats realtime timestamps in the client's timezone.
        when = fields.pop("NextElapseUSecRealtime", None)
        if when and when not in ("n/a", "0", "infinity"):
            if when.isdecimal():
                fields["next_epoch_ns"] = int(when) * 1000
            else:
                dt = datetime.strptime(when, "%a %Y-%m-%d %H:%M:%S UTC")
                fields["next_epoch_ns"] = int(dt.replace(tzinfo=timezone.utc).timestamp()) * 10**9
        result[name] = fields
    return result


def held_locks(lines, files):
    owners = {key: [] for key in files}
    for line in lines:
        fields = line.split()
        if fields[1] == "->":  # queued request
            continue
        if len(fields) != 8 or fields[3] not in ("WRITE", "READ"):
            raise ValueError
        major, minor, inode = fields[5].split(":")
        identity = [int(major, 16), int(minor, 16), natural(inode)]
        for key, info in files.items():
            if info.get("file_id") == identity:
                owners[key].append(dict(pid=int(fields[4]), mode=fields[3]))
    return owners


class LinuxSources:
    root = Path("/")
    mono = staticmethod(time.monotonic_ns)
    wall = staticmethod(time.time_ns)
    free = staticmethod(lambda path: shutil.disk_usage(path).free)

    def __init__(self, directory, outputs):
        self.directory = directory
        self.outputs = dict(outputs)
        self.proc = writer_proc.Linux()
        self.proc.root = self.root / "proc"

    def namespace(self, pid):
        match = re.fullmatch(r"pid:\[(\d+)\]", os.readlink(self.proc.process(pid) / "ns/pid"))
        if not match:
            raise ValueError
        return natural(match[1])

    def mount(self):
        rows = [line.split() for line in (self.proc.root / "self/mountinfo").read_bytes().splitlines()]
        row, = [r for r in rows if r[4] == b"/proc"]
        sep = row.index(b"-")
        options = (row[5] + b"," + row[sep+3]).decode("ascii").split(",")
        limits = [v for v in options if v.startswith(("hidepid=", "subset="))]
        return dict(id=natural(row[0]), procfs=row[sep+1] == b"proc", root=row[3] == b"/",
                    limits=limits)

    def visibility(self):
        def pids():
            ids = [natural(v) for v in single_field(self.proc.root / "self/status", "NSpid").split()]
            if not ids or not all(ids):
                raise ValueError
            return ids

        return dict(observer_ns=read(self.namespace, "self"), init_ns=read(self.namespace, 1),
                    nspid=read(pids), mount=read(self.mount))

    def marker(self, pid):
        name = (self.proc.process(pid) / "comm").read_bytes().removesuffix(b"\n")
        if not name:
            raise ValueError
        label = name.decode("ascii", "replace")
        return label if label in MARKERS else "other"

    def counter(self, pid):
        return natural(single_field(self.proc.process(pid) / "io", "write_bytes"))

    def process(self, pid):
        birth = self.proc.birth(pid)
        marker = read(self.marker, pid)
        start = self.mono()
        written = read(self.counter, pid)
        end = self.mono()
        if self.proc.birth(pid) != birth:
            return dict(error="identity_changed_during_read")
        return dict(**birth, marker=marker, write_bytes=written, start_ns=start, end_ns=end)

    def inventory(self):
        pids = sorted(int(p.name) for p in self.proc.root.iterdir() if p.name.isdecimal())
        return {pid: read(self.process, pid) for pid in pids}

    def locks(self):
        def inspect():
            return {key: read(lambda: writer_proc.stamp(writer_proc.regular(self.root / key)))
                    for key in LOCKS}

        before = inspect()

        def table():
            with (self.proc.root / "locks").open() as lines:
                return held_locks(lines, before)

        held = read(table)
        after = inspect()
        result = {}
        for key, info in before.items():
            if info != after[key]:
                result[key] = dict(error="lock_file_changed")
            elif "error" in info or "error" in held:
                result[key] = dict(info, error=info.get("error") or held["error"])
            else:
                for holder in held[key]:
                    if holder["pid"] > 0:
                        holder["birth"] = read(self.proc.birth, holder["pid"])
                result[key] = dict(info, holders=held[key])
        return result

    def database(self):
        return {key: read(lambda: writer_proc.stamp((self.root / key).stat())) for key in DATABASE}

    def units(self):
        raw = subprocess.check_output(
            ["/usr/bin/systemctl", "--system", "--no-pager", "--no-ask-password",
             "show", "--property=" + ",".join(PROPERTIES), *SERVICES, *TIMERS],
            env={"LC_ALL": "C", "TZ": "UTC"}, stderr=subprocess.DEVNULL, timeout=3, text=True)
        return unit_rows(raw)

    def filesystem(self, walk):
        def identity():
            info = self.directory.stat()
            return dict(directory=writer_proc.file_id(info), fsid=os.statvfs(self.directory).f_fsid)

        before = identity()
        dev = os.makedev(*before["directory"][:2])
        allocated = (read(storage.allocations, self.outputs, dev) if walk and self.outputs
                     else dict(error="not_sampled"))
        available = read(self.free, self.directory)
        if before != identity():
            return dict(error="filesystem_changed_during_read")
        return dict(identity=before, available=available, allocated=allocated)

    def devices(self, fs):
        if "error" in fs:
            return dict(error="filesystem_unavailable")
        major, minor, _ = fs["identity"]["directory"]
        key = f"{major}:{minor}"
        node = (self.root / "sys/dev/block" / key).resolve(strict=True)
        if (node / "dev").read_text().strip() != key:
            return dict(error="device_mismatch")
        partition = "partition" in os.listdir(node)
        disk = node.parent if partition else node

        def identity(path):
            dev = (path / "dev").read_text().strip()
            if not re.fullmatch(r"\d+:\d+", dev):
                raise ValueError
            return dict(dev=dev, inode=path.stat().st_ino,
                        diskseq=natural((disk / "diskseq").read_text()))

        def sample(path):
            before = identity(path)
            fields = (path / "stat").read_text().split()
            if len(fields) < 11:
                raise ValueError
            sectors = natural(fields[6])
            if before != identity(path):
                return dict(error="device_changed_during_read")
            return dict(identity=before, sectors_written=sectors)

        result = {"disk": read(sample, disk)}
        if partition:
            result["partition"] = read(sample, node)
        return result
