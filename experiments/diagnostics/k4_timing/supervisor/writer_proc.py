"""Read-only Linux observations for the K4 diagnostic writer audit."""
import os
from pathlib import Path
import re
import stat

from experiments.diagnostics.k4_timing.objects import identity


class Difference(ValueError):
    """Only pass safe, structured values here, never raw environment or argv."""

    def __init__(self, field, expected, observed):
        super().__init__(field)
        self.details = dict(field=field, expected=expected, observed=observed)


def check(field, expected, observed):
    if expected != observed:
        raise Difference(field, expected, observed)


def file_id(info):
    return [os.major(info.st_dev), os.minor(info.st_dev), info.st_ino]


def regular(path):
    info = path.lstat()
    check("regular file", True, stat.S_ISREG(info.st_mode))
    return info


def stamp(info):
    return dict(file_id=file_id(info), size=info.st_size, ctime_ns=info.st_ctime_ns)


def environment(raw, expected):
    # Only retain the keys relevant to the contract. Even rejected values must
    # never reach a supervisor exception, a log or the evidence.
    seen = set()
    for entry in raw.rstrip(b"\0").split(b"\0"):
        key, sep, value = entry.partition(b"=")
        check("environment entry", True, bool(sep))
        key = os.fsdecode(key)
        if key in expected:
            check("duplicate " + key, False, key in seen)
            check(key, "match", "match" if value == os.fsencode(expected[key]) else "different")
            seen.add(key)
        elif (key.startswith(("K4_", "SERVICE_", "NSK_RUN_", "LD_DEBUG"))
              or key in {"LD_PRELOAD", "LD_AUDIT", "BRIDGE_CASE", "IGN_PARTITION",
                         "EXPLORER", "RUN", "PREFLIGHT_WAIT_S", "PREFLIGHT_TRIES"}):
            raise Difference("instrumentation control", "absent", "present")
    check("missing environment keys", [], sorted(expected.keys() - seen))


def mappings(raw, stems):
    """Keep distinct identities, coalescing the segments of each object."""
    found = {}
    for line in raw.splitlines():
        fields = line.split(maxsplit=5)
        if len(fields) < 5:
            raise ValueError("malformed maps")
        if len(fields) == 5:
            continue
        dev, inode, path = fields[3:]
        stem = path.removesuffix(" (deleted)").rsplit("/", 1)[-1].split(".so")[0]
        if stem in stems:
            major, minor = dev.split(":")
            entry = (path, int(major, 16), int(minor, 16), int(inode))
            found.setdefault(stem, set()).add(entry)
    return found


REQUIRED = {"zmq_ctx_new", "zmq_poll", "zmq_socket", "zmq_msg_recv"}
# W5a searches for visible fragments. W1 requires a whole physical record.
BINDING = re.compile(
    rb"\s*(\d+):\s+binding file (\S+) \[0\] to (\S+) \[0\]: normal symbol `(zmq_\w+)'")
MAX_LINE = 64 * 1024
MAX_BINDING_SOURCES = 64
BINDING_HINT = re.compile(rb"binding\b|\bfile[ \t]|\bsymbol\b| \[\d+\] to|(?:^|[ \t`])zmq_")
RECORD = re.compile(
    rb"[ \t]*(\d+):[ \t]+binding file ([^\x00-\x20\x7f]+) \[0\] to "
    rb"([^\x00-\x20\x7f]+) \[0\]: normal symbol `([\w.$]+)'(?: \[([\w.]+)\])?\n")


def _source_stat(path):
    try:
        return path.lstat()
    except OSError:
        raise Difference("binding source", "available", "unavailable") from None


def _stable_sources(sources):
    for path, before in sources.items():
        check("binding source stable", True, stamp(_source_stat(path)) == before)


def _classify_source(raw, transport, sources):
    """Only inspect direct children of the trusted Transport directory."""
    if raw == bytes(transport):
        return "approved"
    parent, _, name = raw.rpartition(b"/")
    check("Transport object", True, parent == bytes(transport.parent)
          and name not in (b"", b".", b".."))
    path = transport.parent / os.fsdecode(name)
    if path not in sources and len(sources) >= MAX_BINDING_SOURCES:
        raise Difference("binding sources", MAX_BINDING_SOURCES, "too many")
    info = _source_stat(path)
    current = stamp(info)
    check("binding source stable", True, sources.setdefault(path, current) == current)
    if stat.S_ISLNK(info.st_mode):
        # Match the direct SONAME link selected by W2. Never follow link text.
        check("Transport object", True, os.readlink(path) in (transport.name, str(transport)))
        return "approved" if name == b"libgz-transport13.so.13" else "alias"
    check("binding source regular", True, stat.S_ISREG(info.st_mode))
    if current["file_id"] == sources[transport]["file_id"]:
        return "alias"
    check("Transport object", False, b"libgz-transport" in name)
    return "unrelated"


def bindings(stream, pid, transport, provider, *, sources=None):
    if sources is None:
        sources = {}
    expected = stamp(regular(transport))
    check("Transport object", True, sources.setdefault(transport, expected) == expected)
    symbols = set()
    while line := stream.readline(MAX_LINE + 1):
        if len(line) > MAX_LINE or not line.endswith(b"\n"):
            raise Difference("Transport binding", "bounded LF-terminated line", "unframed")
        # Inspect the entire line before assigning source and target. A second
        # writer can interrupt any field, even before the symbol is printed.
        if b"libgz-transport13" not in line and b"zmq_" not in line:
            # A cut before the source is identifiable cannot exclude Transport.
            if re.search(rb"binding file(?:[ \t]+[^ \t\n]*)?\n", line):
                raise Difference("Transport binding", "complete source", "fragment")
            continue
        if not BINDING_HINT.search(line):
            continue
        match = RECORD.fullmatch(line)
        if not match:
            raise Difference("Transport binding", "complete record", "malformed")
        owner, lib, target, symbol, version = match.groups()
        if not symbol.startswith(b"zmq_"):
            continue
        source = _classify_source(lib, transport, sources)
        if source == "unrelated":
            continue
        if version or not re.fullmatch(rb"zmq_\w+", symbol):
            raise Difference("Transport binding", "unversioned ZeroMQ symbol", "malformed")
        check("binding PID", pid, int(owner))
        check("ZeroMQ provider", True, os.fsdecode(target) == provider)
        check("Transport object", "approved", source)
        symbols.add(symbol.decode("ascii"))
    _stable_sources(sources)
    check("missing ZeroMQ symbols", [], sorted(REQUIRED - symbols))
    return sorted(symbols)


class Linux:
    root = Path("/proc")
    fingerprint = staticmethod(identity)

    def process(self, pid):
        return self.root / str(pid)

    def birth(self, pid):
        try:
            raw = (self.process(pid) / "stat").read_bytes()
        except (FileNotFoundError, ProcessLookupError):
            raise Difference("process", pid, "vanished") from None
        check("stat PID", pid, int(raw.split(b" ", 1)[0]))
        fields = raw.rsplit(b")", 1)[1].split()
        check("live process", True, fields[0] not in (b"Z", b"X", b"x"))
        ticks = int(fields[19])
        check("positive start ticks", True, ticks > 0)
        return dict(pid=pid, ppid=int(fields[1]), started_ticks=ticks)

    def children(self, leader):
        # Runtime.members filters on environment and can miss unmarked
        # duplicates. Also inspect every launch thread's direct children.
        tasks = self.process(leader) / "task"
        result = set()
        for task in tasks.iterdir():
            result.update(map(int, (task / "children").read_text().split()))
        return result

    def command(self, pid):
        proc = self.process(pid)
        exe = os.readlink(proc / "exe")
        argv = (proc / "cmdline").read_bytes().rstrip(b"\0").split(b"\0")
        check("visible command", True, bool(argv[0]))
        return exe, list(map(os.fsdecode, argv))

    def controls(self, pid, expected):
        environment((self.process(pid) / "environ").read_bytes(), expected)

    def mapped(self, pid):
        raw = (self.process(pid) / "maps").read_text()
        check("visible maps", True, bool(raw.strip()))
        return raw

    def threads(self, pid):
        result = {p.name: (p / "comm").read_text().rstrip("\n")
                  for p in (self.process(pid) / "task").iterdir()}
        check("thread inventory", True, str(pid) in result and all(result.values()))
        return result

    def thread_name(self, pid, tid):
        return (self.process(pid) / "task" / tid / "comm").read_text().rstrip("\n")

    def peers(self, leader):
        result = {}
        for fd in (self.process(leader) / "fd").iterdir():
            try:
                link = os.readlink(fd)
            except FileNotFoundError:
                # An unrelated descriptor may close. Each required peer
                # is checked again by descriptor number below.
                continue
            result.setdefault(link, []).append(fd.name)
        return result

    def access_mode(self, pid, fd):
        lines = (self.process(pid) / "fdinfo" / fd).read_text().splitlines()
        flags, = [int(s.split()[1], 8) for s in lines if s.startswith("flags:")]
        return flags & os.O_ACCMODE

    def pipes(self, pid, leader, peers):
        result = {}
        for fd in ("1", "2"):
            link = os.readlink(self.process(pid) / "fd" / fd)
            check("output pipe " + fd, True, bool(re.fullmatch(r"pipe:\[\d+\]", link)))
            check("pipe writer " + fd, os.O_WRONLY, self.access_mode(pid, fd))
            matches = sorted(peers.get(link, []))
            check("launch pipe peer " + fd, True, bool(matches))
            for peer in matches:
                check("launch pipe peer " + fd, True,
                      os.readlink(self.process(leader) / "fd" / peer) == link)
            check("launch pipe reader " + fd, True,
                  any(self.access_mode(leader, peer) == os.O_RDONLY for peer in matches))
            result[fd] = [link, matches]
        return result

    def executable(self, pid):
        return file_id((self.process(pid) / "exe").stat())

    def receiver(self, trace, pid):
        path = trace / f"receiver-{pid}.csv.partial"
        names = [p for p in trace.iterdir() if p.name.startswith("receiver")]
        check("receiver partial", True, names == [path])
        info = regular(path)
        check("receiver links", 1, info.st_nlink)
        matches = []
        proc = self.process(pid)
        for fd in (proc / "fd").iterdir():
            try:
                target = os.readlink(fd)
            except FileNotFoundError:
                continue
            if target == str(path):
                check("receiver descriptor", file_id(info), file_id(fd.stat()))
                check("receiver writable", True, self.access_mode(pid, fd.name) in (os.O_WRONLY, os.O_RDWR))
                matches.append(fd.name)
        check("receiver writer count", 1, len(matches))
        check("receiver path", file_id(info), file_id(regular(path)))
        return dict(path=str(path), file_id=file_id(info), fd=matches[0])

    def bindings(self, path, pid, objects, previous):
        before = stamp(regular(path))
        if previous:
            check("bindings file", previous["stat"]["file_id"], before["file_id"])
            check("bindings truncated", False, before["size"] < previous["stat"]["size"])
            if before == previous["stat"]:
                _stable_sources(self._binding_sources)
                return previous
        provider = objects["exe"]["path"]
        obj = objects["libgz-transport13"]
        transport = Path(obj["path"])
        # Keep classification dependencies private to this audit. Publish no
        # loader-supplied paths and never replace the cache on a failed read.
        sources = self._binding_sources.copy() if previous else {
            transport: {key: obj[key] for key in ("file_id", "size", "ctime_ns")}}
        with path.open("rb") as stream:
            check("bindings opened", before, stamp(os.fstat(stream.fileno())))
            symbols = bindings(stream, pid, transport, provider, sources=sources)
        check("bindings stable", before, stamp(regular(path)))
        if previous:
            check("lost bindings", [], sorted(set(previous["symbols"]) - set(symbols)))
        self._binding_sources = sources
        return dict(stat=before, symbols=symbols, transport=str(transport), provider=provider)
