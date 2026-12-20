"""Private W4b fixture producers. All names below the lease are fixed here."""
from contextlib import contextmanager
import os

from . import evidence as e
from .reservation import _Reservation
from .reservation_fs import CREATE, DIRECTORY, LOCKS, MARKER, OWNED, RUN, require
from .static_inputs import sha

CAPACITY = 96
JOURNAL = tuple(f"observation-{i:03}.json" for i in range(1, CAPACITY + 1))
ACQ, TEMP, SPACE = "acquisition.json", "acquisition.json.tmp", "space.jsonl"
MCAP, META = "bag/fixture.mcap", "bag/metadata.yaml"
PARTIAL, RECEIVER = "trace/receiver-12.csv.partial", "receiver/receiver-12.csv"
BINDINGS, NATIVE = "bindings.12", "native/launch.log"
TRACES = ("trace/pose-E-11.csv", "trace/clock-E-11.csv", "trace/pose-B-12.csv",
          "trace/pose-P-12.csv", "trace/clock-B-13.csv", "trace/clock-P-13.csv")
PREPARE = ("prefix", "service", "native", "receiver", "roslogs",
           "roslogs/sim", "roslogs/record", "roslogs/explore")
DIRECTORIES = (*PREPARE, "bag")
# Creation is permitted only during the named producer's turn.
CREATORS = {
    "reference": (e.SPENT,),
    "prepare": PREPARE,
    "sim": ("sim.log", BINDINGS, PARTIAL),
    "record": ("record.log", "bag", MCAP),
    "explore": ("explore.log",),
    "flush": (META,),
    "trace": TRACES,
    "native": (NATIVE,),
    "writer": JOURNAL,
    "finalize": (e.PROCESSES, "shutdown.json", e.TEARDOWN, e.FINAL),
    "supervisor": (TEMP,),
    "monitor": (SPACE,),
}


class Custody:
    """One-way transition from empty prepared roots to individually pinned members."""

    def __init__(self, handle):
        require(type(handle) is _Reservation and handle._fixture._active is handle
                and not handle._released, "active fixture only")
        lease = handle._lease
        require(lease.wrapper is lease.evidence is None and handle._recheck()
                and lease.arena.marker == handle.record.marker == "durable"
                and handle.record.marker_check == "verified"
                and lease.payload == handle._consumption(), "verified consumption required")
        self.handle, self.lease = handle, lease
        self.directories = set(OWNED)
        self.locations = {}
        self.hashes = {}
        self.streams = None
        self.bulk = {}
        self._pending_writer = None
        self.prepared = self.supervising = self.stopping = False
        self.roles = []
        lease.wrapper = self
        self.check()

    def check(self):
        require(not self.handle._released and tuple(self.lease.held) == LOCKS
                and self.handle._audit(), "lost wrapper custody")

    def read(self, key):
        lease = self.lease
        info = lease.verify(key)
        require(info.st_ctime_ns == lease.pins[key].st_ctime_ns
                and 0 < info.st_size <= e.MAX_BYTES, "changed metadata " + key)
        raw = os.pread(lease.fds[key], info.st_size + 1, 0)
        require(len(raw) == info.st_size and sha(raw) == self.hashes[key]
                and lease.verify(key).st_ctime_ns == info.st_ctime_ns, "changed bytes " + key)
        return raw

    def audit(self):
        lease = self.lease
        expected = {key: set() for key in self.directories}
        expected.update({".": {"locks", "traces", MARKER, RUN + "_scratch", RUN + "_evidence"},
                         "traces": {RUN}, "locks": set(LOCKS)})
        if "bag" in self.directories:
            expected["."].add(RUN)
        for key, (parent, name) in self.locations.items():
            require(key in self.directories or key in self.hashes, "unfinished " + key)
            expected[parent].add(name)
        for key, names in expected.items():
            lease.verify(key)
            require(set(os.listdir(lease.fds[key])) == names, "unexpected contents " + key)
        for key in self.hashes:
            self.digest(key)

    def digest(self, key):
        if key in self.bulk:
            from .w4c_fixture import stream_digest
            digest = stream_digest(self, key)
            require(digest == self.bulk[key] == self.hashes[key], "changed stream " + key)
            return digest
        return sha(self.read(key))

    def _register(self, key):
        parent, _, name = key.rpartition("/")
        self.locations[key] = (parent or "evidence", name)

    def dispatch(self, role):
        require(self.supervising and not self.stopping
                and role == ("sim", "record", "explore")[len(self.roles)], "dispatch order")
        self.roles.append(role)

    @contextmanager
    def checkpoint(self, index, raw):
        """Lend create() exactly one validated snapshot for the next position."""
        require(self._pending_writer is None and 0 <= index < CAPACITY
                and self.hashes.keys() & set(JOURNAL) == set(JOURNAL[:index]),
                "writer sequence")
        self._pending_writer = JOURNAL[index], raw
        try:
            yield
        finally:
            self._pending_writer = None

    def journal_names(self):
        self.check()
        return {name for name in os.listdir(self.lease.fds["evidence"])
                if name.startswith("observation-")}

    def create(self, producer, key, raw=None):
        require(key in CREATORS[producer] and key not in self.locations
                and key not in self.directories, "producer collision " + key)
        if producer in ("prepare", "reference"):
            require(not self.prepared, "preparation closed")
        elif producer in ("trace", "native"):
            require(self.stopping and not self.supervising and "sim" in self.roles, "before stop")
        elif producer == "finalize":
            require(self.prepared and not self.supervising, "premature finalization")
        else:
            require(self.prepared and self.supervising, "outside supervision")
            if producer in ("sim", "record", "explore"):
                require(self.roles[-1:] == [producer] and not self.stopping, "wrong role")
            if producer == "flush":
                require(self.stopping and MCAP in self.hashes, "premature flush")
            if producer == "writer":
                require("sim" in self.roles and not self.stopping, "inactive writer")
                require(self._pending_writer == (key, raw), "unauthorized writer checkpoint")
                self._pending_writer = None
        self.check()
        if key != "bag":
            self._register(key)
        lease = self.lease
        if key in DIRECTORIES:
            name, parent = lease.location(key)
            os.mkdir(name, 0o700, dir_fd=parent)
            self.directories.add(key)
            lease.pins[key] = lease.stat(key)
            lease.retain(key, DIRECTORY)
        else:
            lease.retain(key, CREATE)
        lease.record.paths.append(key)
        if key not in DIRECTORIES:
            self._write(key, raw)
        else:
            self.check()

    def prepare(self):
        require(e.SPENT in self.hashes, "missing launch reference")
        for key in PREPARE:
            self.create("prepare", key)
        self.prepared = True

    def append(self, producer, key, raw):
        require((producer, key) in {("monitor", SPACE), ("flush", "record.log"),
                                    ("binding", BINDINGS)}, "append owner")
        require(self.supervising and (producer == "monitor" or
                (producer == "flush" and self.stopping and MCAP in self.hashes) or
                (producer == "binding" and not self.stopping)), "append phase")
        self.check()
        self._write(key, raw, self.read(key))

    def _write(self, key, raw, prefix=b""):
        lease = self.lease
        require(type(raw) is bytes and raw and len(prefix) + len(raw) <= e.MAX_BYTES,
                "fixture member capacity")
        fd = lease.fds[key]
        require(os.lseek(fd, 0, os.SEEK_END) == len(prefix) and os.write(fd, raw) == len(raw),
                "short producer write " + key)
        os.fsync(fd)
        os.fsync(lease.fds[self.locations[key][0]])
        if key == e.SPENT:
            os.fsync(lease.fds["."])
        lease.pins[key] = lease.verify(key)
        self.hashes[key] = sha(prefix + raw)
        self.check()

    def _move(self, src, dst):
        """Only acquisition updates may replace a previously verified destination."""
        require((src, dst) in ((TEMP, ACQ), (PARTIAL, RECEIVER)), "producer move")
        self.check()
        lease = self.lease
        previous = lease.fds.get(dst)
        require(previous is None or dst == ACQ, "destination occupied")
        self._register(dst)
        name, parent = lease.location(src)
        target, directory = lease.location(dst)
        if previous is None:
            lease.absent(dst)
        else:
            self.read(dst)
        os.replace(name, target, src_dir_fd=parent, dst_dir_fd=directory)
        for table in (lease.fds, lease.opened, lease.pins, self.hashes):
            table[dst] = table.pop(src)
        if src in self.bulk:
            self.bulk[dst] = self.bulk.pop(src)
        del self.locations[src]
        lease.record.paths.append(dst)
        if previous is not None:
            os.close(previous)
        os.fsync(directory)
        if directory != parent:
            os.fsync(parent)
        lease.pins[dst] = lease.verify(dst)
        self.check()

    def save(self, path, text):
        require(path == self.lease.arena.root / (RUN + "_evidence") / ACQ, "save destination")
        self.create("supervisor", TEMP, text.encode())
        self._move(TEMP, ACQ)

    def finish_traces(self):
        if self.streams:
            from .w4c_fixture import export
            export(self)
            return
        self._move(PARTIAL, RECEIVER)
        for key in TRACES:
            self.create("trace", key, b"synthetic name only\n")
