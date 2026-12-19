"""Private filesystem for W3c.2. No existing root or caller-selected name accepted."""
from contextlib import ExitStack
import fcntl
import os
from pathlib import Path
import stat
from tempfile import TemporaryDirectory

RUN = "b3test_room74_k4_timing_fixture"
DESTINATIONS = (RUN, "traces/" + RUN, "traces/" + RUN + ".report.json",
                RUN + "_evidence", RUN + "_scratch")
LOCKS = (".batch.lock", ".runner.lock")
MARKER = ".synthetic-operation"
PARENTS = (".", "locks", "traces")
OWNED = ("evidence", "trace", "scratch")
# Every lookup below the fresh root uses exactly one constant component.
LOCATIONS = {"locks": (".", "locks"), "traces": (".", "traces"),
             **{k: ("locks", k) for k in LOCKS}, MARKER: (".", MARKER),
             "bag": (".", RUN), "trace": ("traces", RUN),
             "report": ("traces", RUN + ".report.json"),
             "evidence": (".", RUN + "_evidence"), "scratch": (".", RUN + "_scratch")}
FILE = os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK
DIRECTORY = os.O_DIRECTORY | os.O_NOFOLLOW | os.O_CLOEXEC
CREATE = FILE | os.O_EXCL | os.O_CREAT
EXCLUSIVE = fcntl.LOCK_EX | fcntl.LOCK_NB


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def private(info, directory, device):
    mode = stat.S_IFDIR | 0o700 if directory else stat.S_IFREG | 0o600
    require(info.st_mode == mode and info.st_uid == os.geteuid()
            and info.st_gid == os.getegid() and info.st_dev == device
            and (directory or info.st_nlink == 1), "unsafe fixture object")


class Arena:
    """Fixture setup alone creates locks. Keep original identities across attempts."""

    def __init__(self):
        require(not Path("/tmp").is_symlink(), "symlink temporary parent")
        self._temp = TemporaryDirectory(prefix="nsk-w3c2-", dir="/tmp")
        self._root = Path(self._temp.name)
        self.pins = {}
        self.spent = False
        # O_PATH references keep even unlinked setup inodes from being
        # recycled. These never acquire locks or supply reservation I/O.
        with ExitStack() as refs:
            refs.callback(self._temp.cleanup)
            for key in PARENTS + LOCKS:
                path = self.root
                if key in LOCKS:
                    path = path / "locks" / key
                    os.close(os.open(path, CREATE, 0o600))
                elif key != ".":
                    path = path / key
                    path.mkdir(mode=0o700)
                ref = os.open(path, os.O_PATH | os.O_NOFOLLOW | os.O_CLOEXEC)
                refs.callback(os.close, ref)
                self.pins[key] = os.fstat(ref)
            self.device = self.pins["."].st_dev
            require(not os.path.samestat(*(self.pins[k] for k in LOCKS)), "aliased locks")
            self._refs = refs.pop_all()

    @property
    def root(self):
        return self._root

    def cleanup(self):
        require(os.path.samestat(self.root.lstat(), self.pins["."]), "fixture root changed")
        self._refs.close()


class _Lease:
    def __init__(self, arena, record):
        require(type(arena) is Arena, "isolated fixture required")
        self.arena = arena
        self.record = record
        self.fds = {}
        self.opened = {}
        self.pins = dict(arena.pins)
        self.held = []
        self.payload = None

    def location(self, key):
        if key == ".":
            return self.arena.root, None
        parent, name = LOCATIONS[key]
        fd = self.fds[parent]
        require(os.path.samestat(os.fstat(fd), self.pins[parent]), parent + " descriptor")
        return name, fd

    def stat(self, key):
        name, parent = self.location(key)
        return os.stat(name, dir_fd=parent, follow_symlinks=False)

    def verify(self, key):
        info = self.stat(key)
        private(info, key in PARENTS + OWNED, self.arena.device)
        pin = self.pins[key]
        require(os.path.samestat(info, pin), key + " replaced")
        if key in LOCKS or key == MARKER:
            require(pin.st_ctime_ns == info.st_ctime_ns, key + " changed")
        if key in self.fds:
            fd = self.fds[key]
            require(os.path.samestat(os.fstat(fd), pin) and not os.get_inheritable(fd),
                    key + " descriptor")
        return info

    def absent(self, key):
        try:
            self.stat(key)
        except FileNotFoundError:
            return
        raise ValueError(key + " occupied")

    def retain(self, key, flags):
        name, parent = self.location(key)
        self.fds[key] = os.open(name, flags, 0o600, dir_fd=parent)
        self.record.acquired.append(key)
        if key == MARKER:
            self.record.marker = "created"
            self.record.paths.append(MARKER)
        self.opened[key] = os.fstat(self.fds[key])
        self.pins.setdefault(key, self.opened[key])
        self.verify(key)
        return self.fds[key]

    def anchor(self):
        for key in PARENTS:
            self.verify(key)
            self.retain(key, DIRECTORY)
        for key in LOCKS:
            self.verify(key)

    def prove(self, key):
        # A separate open description must be excluded even from a shared
        # lock. Never silently reacquire a lost, uncontended lock.
        self.verify(key)
        name, parent = self.location(key)
        probe = os.open(name, FILE, dir_fd=parent)
        try:
            require(os.path.samestat(os.fstat(probe), self.pins[key]), "probe drift")
            try:
                fcntl.flock(probe, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                pass
            else:
                raise ValueError(key + " exclusion unverified")
        finally:
            os.close(probe)
        # Another owner's exclusive lock would reject this same-description check.
        fcntl.flock(self.fds[key], EXCLUSIVE)
        self.verify(key)

    def acquire(self, key):
        require(key == LOCKS[len(self.held)], "acquisition order")
        self.verify("locks")
        self.verify(key)
        fd = self.retain(key, FILE)
        fcntl.flock(fd, EXCLUSIVE)
        self.held.append(key)
        self.record.locks.append(key)
        self.prove(key)

    def consume(self, payload, checkpoint):
        require(not self.arena.spent, "operation spent")
        self.record.marker = "uncertain"
        self.arena.spent = True
        self.retain(MARKER, CREATE)
        fd = self.fds[MARKER]
        checkpoint("entry")
        require(self.verify(MARKER).st_size == 0, "marker not empty")
        os.fsync(self.fds["."])
        require(os.write(fd, payload) == len(payload), "short marker write")
        checkpoint("persist")
        os.fsync(fd)
        os.fsync(self.fds["."])
        self.payload = payload
        require(os.path.samestat(os.fstat(fd), self.opened[MARKER]), "marker descriptor")
        self.pins[MARKER] = os.fstat(fd)
        self.check_marker()
        self.record.marker = "durable"

    def check_marker(self):
        self.verify(MARKER)
        data = self.payload
        require(data is not None and
                os.pread(self.fds[MARKER], len(data) + 1, 0) == data, "incomplete marker")
        self.verify(MARKER)

    def prepare(self, key):
        name, parent = self.location(key)
        os.mkdir(name, 0o700, dir_fd=parent)
        self.record.paths.append(str(Path(LOCATIONS[key][0]) / name))
        self.pins[key] = self.stat(key)
        self.retain(key, DIRECTORY)

    def audit(self):
        """Collect independent losses, including occupied producer paths."""
        errors = []

        def check(key, action):
            try:
                action(key)
            except Exception as exc:
                errors.append((key, exc))

        for key in PARENTS:
            check(key, self.verify)
        for key in LOCKS:
            check(key, self.prove if key in self.held else self.verify)
        if MARKER in self.fds:
            check(MARKER, lambda _: self.check_marker())
        else:
            try:
                self.absent(MARKER)
                require(not self.arena.spent, "operation spent or uncertain")
            except Exception as exc:
                self.arena.spent = True
                self.record.marker = "occupied or uncertain"
                errors.append((MARKER, exc))
        for key in ("bag", "report", *OWNED):
            check(key, self.empty if key in self.fds else self.absent)
        return errors

    def empty(self, key):
        self.verify(key)
        require(not os.listdir(self.fds[key]), key + " unexpected contents")

    def release(self, fail):
        # Never retry close or touch an unrelated descriptor recycled by the caller.
        for key, fd in reversed(self.fds.items()):
            def attempt(action, fn):
                try:
                    fn()
                except BaseException as exc:
                    self.record.release.append((key, action, False))
                    fail(action + " " + key, exc)
                    return False
                self.record.release.append((key, action, True))
                return True

            def owned():
                require(os.path.samestat(os.fstat(fd), self.opened[key]), "descriptor lost")

            if key in self.opened and not attempt("identity", owned):
                self.record.continuity = "lost"
                self.record.release.append((key, "close", False))
                continue
            if key in self.held:
                attempt("unlock", lambda: fcntl.flock(fd, fcntl.LOCK_UN))
            attempt("close", lambda: os.close(fd))
        self.fds.clear()
        self.held.clear()
