"""Private filesystem for W3c.2. No existing root or caller-selected name accepted."""
from contextlib import ExitStack
import errno
import fcntl
import os
from pathlib import Path
import stat
import struct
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


# Linux LP64 struct flock. The independent description must see our
# byte-zero write lock while the owning description sees no conflict.
_FLOCK = struct.Struct("@hhqqi4x")
_QUERY = _FLOCK.pack(fcntl.F_WRLCK, os.SEEK_SET, 0, 1, 0)


class Missing(ValueError):
    """The descriptor number was closed before verification."""


class Foreign(ValueError):
    """Positive evidence that this descriptor belongs to another open."""


def _conflict(fd):
    return _FLOCK.unpack(fcntl.fcntl(fd, fcntl.F_OFD_GETLK, _QUERY))


def _description(fd, witness):
    require(_conflict(witness) == (fcntl.F_WRLCK, os.SEEK_SET, 0, 1, -1),
            "missing OFD witness")
    observed = _conflict(fd)
    if observed == (fcntl.F_WRLCK, os.SEEK_SET, 0, 1, -1):
        raise Foreign("independent open description")
    require(observed == (fcntl.F_UNLCK, os.SEEK_SET, 0, 1, 0), "inconclusive OFD query")


class Arena:
    """Fixture setup alone creates locks. Keep original identities across attempts."""

    def __init__(self):
        require(not Path("/tmp").is_symlink(), "symlink temporary parent")
        self._temp = TemporaryDirectory(prefix="nsk-w3c2-", dir="/tmp")
        self._root = Path(self._temp.name)
        self.pins = {}
        self.marker = "unknown"
        self.witness = {}
        # Prevent inode reuse. Read-only lock references also supply
        # independent OFD observations. They never acquire locks.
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
                mode = os.O_RDONLY if key in LOCKS else os.O_PATH
                ref = os.open(path, mode | os.O_NOFOLLOW | os.O_CLOEXEC)
                refs.callback(os.close, ref)
                if key in LOCKS:
                    self.witness[key] = ref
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
        self._owners = {}
        self.payload = None
        self.evidence = None
        self.wrapper = None

    def location(self, key):
        if key == ".":
            return self.arena.root, None
        if self.wrapper is not None and key in self.wrapper.locations:
            parent, name = self.wrapper.locations[key]
        elif self.evidence is not None and key in self.evidence.members:
            from .evidence import NAMES
            require(key in NAMES, "unexpected evidence name")
            parent, name = "evidence", key
        else:
            parent, name = LOCATIONS[key]
        fd = self.fds[parent]
        require(os.path.samestat(os.fstat(fd), self.pins[parent]), parent + " descriptor")
        return name, fd

    def stat(self, key):
        name, parent = self.location(key)
        return os.stat(name, dir_fd=parent, follow_symlinks=False)

    def verify(self, key):
        info = self.stat(key)
        directory = key in PARENTS + OWNED or (
            self.wrapper is not None and key in self.wrapper.directories)
        private(info, directory, self.arena.device)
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
            self.arena.marker = self.record.marker = "created"
            self.record.paths.append(MARKER)
        try:
            self.opened[key] = os.fstat(self.fds[key])
        except BaseException as exc:
            # A fresh open is still private. Preserve the failed stat even
            # if closing the never-lent descriptor also fails.
            fd = self.fds.pop(key)
            try:
                os.close(fd)
            except BaseException as close_error:
                self.record.fail("retain " + key, exc)
                self.record.release.append((key, "close", False))
                raise close_error
            self.record.release.append((key, "close", True))
            raise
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
        owner = self._owners[key]
        require(not os.get_inheritable(owner), "inheritable private lock")
        self.identity(key, owner)
        self.identity(key, self.fds[key])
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
        fcntl.flock(owner, EXCLUSIVE)
        self.verify(key)

    def acquire(self, key):
        require(key == LOCKS[len(self.held)], "acquisition order")
        self.verify("locks")
        self.verify(key)
        fd = self.retain(key, FILE)
        # Exercise the actual ABI and both positive and negative controls
        # before any descriptor is lent. No metadata-only fallback.
        require(struct.calcsize("@l") == 8, "Linux LP64 required")
        fcntl.fcntl(fd, fcntl.F_OFD_SETLK, _QUERY)
        _description(fd, self.arena.witness[key])
        self._owners[key] = os.dup(fd)
        fcntl.flock(self._owners[key], EXCLUSIVE)
        self.held.append(key)
        self.record.locks.append(key)
        self.prove(key)

    def consume(self, payload, checkpoint):
        require(self.arena.marker == "unknown", "operation spent")
        self.arena.marker = self.record.marker = "uncertain"
        self.record.marker_check = "unverified"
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
        self.arena.marker = self.record.marker = "durable"

    def check_marker(self):
        self.record.marker_check = "unverified"
        self.verify(MARKER)
        data = self.payload
        require(data is not None and
                os.pread(self.fds[MARKER], len(data) + 1, 0) == data, "incomplete marker")
        self.verify(MARKER)
        self.record.marker_check = "verified"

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
        parents_ok = not errors
        for key in LOCKS:
            check(key, self.prove if key in self.held else self.verify)
        if MARKER in self.fds:
            check(MARKER, lambda _: self.check_marker())
        elif not parents_ok:
            self.record.marker = self.arena.marker
            self.record.marker_check = "unverified"
        else:
            self.record.marker_check = "unverified"
            try:
                self.stat(MARKER)
            except FileNotFoundError:
                self.record.marker_check = "absent"
                if self.arena.marker == "unknown":
                    self.record.marker = "unspent"
                else:
                    errors.append((MARKER, ValueError("operation spent or uncertain")))
            except Exception as exc:
                if self.arena.marker == "unknown":
                    self.arena.marker = self.record.marker = "uncertain"
                errors.append((MARKER, exc))
            else:
                self.record.marker_check = "occupied"
                if self.arena.marker == "unknown":
                    self.arena.marker = self.record.marker = "occupied"
                errors.append((MARKER, ValueError("marker occupied")))
        if self.wrapper is not None:
            from .wrapper_files import Custody
            require(type(self.wrapper) is Custody and self.evidence is None, "invalid wrapper custody")
            check("outputs", lambda _: self.wrapper.audit())
            return errors
        for key in ("bag", "report", *OWNED):
            check(key, self.empty if key in self.fds else self.absent)
        return errors

    def empty(self, key):
        self.verify(key)
        if key == "evidence" and self.evidence is not None:
            from .evidence import _Files
            require(type(self.evidence) is _Files, "invalid evidence transition")
            self.evidence.read(self)
        else:
            require(not os.listdir(self.fds[key]), key + " unexpected contents")

    def identity(self, key, fd):
        try:
            info = os.fstat(fd)
        except OSError as exc:
            if exc.errno == errno.EBADF:
                raise Missing("descriptor closed") from exc
            raise
        if not os.path.samestat(info, self.opened[key]):
            raise Foreign("descriptor inode changed")
        if key in self._owners:
            _description(fd, self.arena.witness[key])

    def _identify(self, key, fd, label):
        # Only a read-only identity check can be retried, once on EINTR.
        for attempt in range(2):
            try:
                self.identity(key, fd)
            except BaseException as exc:
                self.record.fail("identity " + label, exc)
                self.record.release.append((label, "identity", False))
                if isinstance(exc, InterruptedError) and not attempt:
                    continue
                self.record.continuity = "lost"
                if isinstance(exc, Foreign):
                    return "foreign"
                if isinstance(exc, Missing):
                    return "missing"
                return "unresolved"
            self.record.release.append((label, "recovered" if attempt else "identity", True))
            return "owned"

    def _attempt(self, key, action, fn):
        try:
            fn()
        except BaseException as exc:
            self.record.release.append((key, action, False))
            self.record.fail(action + " " + key, exc)
        else:
            self.record.release.append((key, action, True))

    def release(self):
        # Remove a number before close. Even a raised close might have freed it.
        for key in reversed(tuple(self.fds)):
            fd = self.fds[key]
            owner = self._owners.get(key)
            state = self._identify(key, fd, key)
            if owner is not None:
                label = "private " + key
                authority = self._identify(key, owner, label)
                if authority != "owned":
                    # The witness alone cannot authenticate a borrowed fd
                    # if the private anchor no longer confirms the token.
                    self.record.release.append((label, authority, False))
                    self.record.pending_release[key] = "private identity " + authority
                    continue
                if key in self.held:
                    self._attempt(key, "unlock", lambda: fcntl.flock(owner, fcntl.LOCK_UN))
                    self.held.remove(key)
            if state == "unresolved":
                self.record.release.append((key, state, False))
                self.record.pending_release[key] = "identity unresolved"
                continue
            self.record.pending_release.pop(key, None)
            del self.fds[key]
            if state == "owned":
                self._attempt(key, "close", lambda: os.close(fd))
            else:
                self.record.release.extend([(key, state, False), (key, "close", False)])
            if owner is not None:
                del self._owners[key]
                self._attempt(label, "private_close", lambda: os.close(owner))
