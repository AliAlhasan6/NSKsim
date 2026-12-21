"""Fixed ELF roles. Never execute a target or take an object path from a journal."""
from hashlib import sha256
from pathlib import Path
import re
import resource
import stat
import subprocess

TRANSPORT = Path("/opt/ros/jazzy/opt/gz_transport_vendor/lib/libgz-transport13.so.13.6.0")
BUILD = Path("experiments/logs/b3test/room74_k4_boundary_5778167/proof/build")
PASSIVE = BUILD / "passive/lib/ros_gz_bridge/parameter_bridge"
BRIDGE = BUILD / "libros_gz_bridge.so"
PINS = {
    TRANSPORT: ("f3ad8fafac64f691799af2d5faa97fe18be54166b8a83645ae0a993eded21112",
                "2ac63943f659be6b650cee13fdf61d1f85101cbe"),
    PASSIVE: ("c4fa88352cd6f1c66319d46d3a3105c56adca4f9b9dc700a1c8f39903fd64014",
              "2b3e38b85b08b00f4ccd9eda903a3bf3b53099cb"),
    BRIDGE: ("4a0574423a3ea2c083b73834bfec010da05df9ee08689657108c29f93bd0df2b",
             "237feb43bcede7c0f942166f03b51f03abf655b4"),
}
MANDATORY = ("zmq_ctx_new", "zmq_poll", "zmq_socket", "zmq_msg_recv")
OPTIONAL = tuple("zmq_" + suffix for suffix in (
    "strerror", "msg_init_size", "ctx_set", "getsockopt", "msg_send", "bind", "msg_data",
    "connect", "msg_init_data", "setsockopt", "errno", "close", "ctx_term", "msg_init",
    "msg_close", "msg_size"))
NAMES = set(MANDATORY + OPTIONAL)
ENV = {"PATH": "/usr/bin:/bin", "LC_ALL": "C"}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def limits(build=False):
    for kind, bound in ((resource.RLIMIT_AS, 512 << 20), (resource.RLIMIT_CPU, 10 if build else 2),
                        (resource.RLIMIT_FSIZE, 4 << 20 if build else 4096),
                        (resource.RLIMIT_CORE, 0), (resource.RLIMIT_NPROC, 1024),
                        (resource.RLIMIT_NOFILE, 64)):
        hard = resource.getrlimit(kind)[1]
        limit = bound if hard == resource.RLIM_INFINITY else min(bound, hard)
        resource.setrlimit(kind, (limit, limit))


def stamp(path):
    s = path.lstat()
    require(stat.S_ISREG(s.st_mode) and path.absolute() == path.resolve(strict=True),
            "noncanonical object")
    return [s.st_dev, s.st_ino, s.st_size, s.st_ctime_ns]


def fingerprint(path):
    before = stamp(path)
    require(before[2] <= 64 << 20, "oversize object")
    digest = sha256(path.read_bytes()).hexdigest()
    require(stamp(path) == before, "object changed")
    return dict(path=str(path), identity=before, sha256=digest)


def inspect(path):
    result = fingerprint(path)
    extra = [] if path == BRIDGE else ["-l", "-d", "--dyn-syms", "-r"]
    raw = subprocess.check_output(
        ["/usr/bin/readelf", "-W", "-h", "-n", *extra, path],
        env=ENV, timeout=10, preexec_fn=limits, text=True, stderr=subprocess.STDOUT)
    require(stamp(path) == result["identity"] and len(raw) < 4 << 20 and
            "Warning:" not in raw and "Error:" not in raw, "ELF read")
    build_id, = re.findall(r"Build ID: ([0-9a-f]+)", raw)
    if path in PINS:
        require(PINS[path] == (result["sha256"], build_id), "pin")
    require("Advanced Micro Devices X86-64" in raw and "little endian" in raw and
            re.search(r"Class:\s+ELF64", raw), "ELF ABI")
    if path == BRIDGE:
        return dict(result, build_id=build_id)
    result.update(build_id=build_id, imports={}, exports={}, slots=[], relro=[],
                  now=bool(re.search(r"\(BIND_NOW\)|\(FLAGS(?:_1)?\).*\b(?:BIND_)?NOW\b", raw)),
                  lookups=[], audit=[], plt=[])
    for line in raw.splitlines():
        f = line.split()
        if not f:
            continue
        if f[0] == "GNU_RELRO":
            start = int(f[2], 16)
            result["relro"].append([start, start + int(f[5], 16)])
        if len(f) >= 5 and f[2].startswith("R_X86_64_"):
            name = f[4]
            if name.split("@")[0] in ("dlsym", "dlvsym"):
                result["lookups"].append(name)
            if f[2] == "R_X86_64_JUMP_SLOT":
                result["plt"].append(name)
            if name.startswith("zmq_"):
                result["slots"].append([name, f[2], int(f[0], 16), int(f[1], 16) >> 32])
        if len(f) >= 8 and f[0].endswith(":") and f[0][:-1].isdigit():
            name = f[7]
            if name.startswith("la_") and f[6] != "UND":
                result["audit"].append(name)
            if name.startswith("zmq_"):
                table = result["imports" if f[6] == "UND" else "exports"]
                require(f[3:6] == ["FUNC", "GLOBAL", "DEFAULT"] and "@" not in name
                        and name not in table, "ambiguous or versioned symbol")
                table[name] = int(f[0][:-1])
    return result


def caller(obj):
    slots = obj["slots"]
    require(set(obj["imports"]) == NAMES and not obj["exports"] and not obj["now"]
            and not obj["lookups"], "unsupported caller")
    require(len(slots) == len({row[2] for row in slots}) == 20 and
            {row[0] for row in slots} == NAMES, "slot inventory")
    for name, kind, offset, index in slots:
        require(kind == "R_X86_64_JUMP_SLOT" and obj["imports"][name] == index and
                all(offset + 8 <= lo or offset >= hi for lo, hi in obj["relro"]),
                "unsupported relocation")


def inventory(root):
    real = {str(path): inspect(path) for path in PINS}
    caller(real[str(TRANSPORT)])
    exports = real[str(PASSIVE)]["exports"]
    require(len(exports) == 70 and NAMES <= set(exports), "passive exports")
    local = {name: inspect(root / name) for name in
             ("toy", "negative", "caller.so", "other.so", "observer.so")}
    caller(local["caller.so"])
    require(set(local["toy"]["exports"]) == NAMES and
            set(local["negative"]["exports"]) == NAMES - {OPTIONAL[-1]} and
            set(local["other.so"]["exports"]) == {OPTIONAL[-1]}, "synthetic exports")
    audit = local["observer.so"]
    require(not audit["plt"] and not any(obj["now"] for obj in local.values())
            and set(audit["audit"]) ==
            {"la_version", "la_objopen", "la_preinit", "la_symbind64", "la_objclose"},
            "unexpected audit hooks or lazy dependencies")
    for obj in [*real.values(), *local.values()]:
        obj.pop("plt", None)
    return dict(real=real, local=local)
