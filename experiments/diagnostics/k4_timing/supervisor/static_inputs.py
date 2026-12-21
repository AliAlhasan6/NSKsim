"""Read-only W2 evidence and current file inspection. No loader, Git or ELF execution."""
import ast
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import struct

from experiments.diagnostics.k4_timing.supervisor import writers

D = Path("experiments/diagnostics/k4_timing")
S = D / "supervisor"
LOGS = Path("experiments/logs/b3test")
P = LOGS / "room74_k4_preflight_2f6b908"
A = LOGS / "b3test_room74_k4_timing_03_evidence"
B = LOGS / "b3test_room74_k4_timing_04_evidence"
Q = LOGS / "room74_k4_boundary_5778167"
BUILD = Q / "proof/build"
TIMING = LOGS / "room74_k4_timing_b2d77ba/build"
WORLD = Path("worlds/gen/room_74.sdf")
TRUTH = WORLD.with_suffix(".truth.json")
PACKAGES = Path("experiments/logs/b3/package_versions.tsv")
VENDOR = Path("/opt/ros/jazzy/opt/gz_sim_vendor")
RUBY = Path("/usr/bin/ruby3.2")
ARCHIVE = LOGS / "room74_k4_receiver_a6a00b0/verified/test.a"

# Trust anchors are part of the reviewed implementation, never supplied by a plan.
PINS = {
    P / "inputs.sha256": "da9cb905ed043b40119f211b316c704ee6435cb679792fe0d6b4660f35e20125",
    P / "SHA256SUMS": "7ba3ba550c2c2650d53de39d3592dbc4a0663dec1108ffca1225c84c7aee42c8",
    B / "SHA256SUMS": "4ef871928eb40c1a240f97e9845ae09828d338c4144dfe71fa903fc7be34e1d4",
    LOGS / "room74_k4_integration_0686823/SHA256SUMS":
        "6ceaf8c70aa82faa24b9000d3d5b5452a5181fa7831b9db8479f48b7f407cfdf",
    S / "writers.py": "66f2643c72948ffcb74bb368081b7af66830f2b15dcd69c8d1eefcd99c971934",
    S / "writer_proc.py": "e66570b6c68c1c2f72e07dcddb9f6e2fa6e465bafd56d21b16b348554589e86c",
    Path("docs/specs/SPEC_b3.md"): "6570246954d83b6c2188cbe091eee7c17c89634d0fe39e20a0cf27c672d154e6",
    Path("docs/specs/SPEC_b3_step2.md"): "f8c142a0685efde1d8d3fe52ef5d8229cafdef8f4570d63c73849d163e3b4816",
    ARCHIVE: "ee874976f1895e18f764a6aa98318d9eba1b4a62d9e04d422e0cde88939050f3",
    D / "probe.cc": "61e3defc6e06f2876d1d9dba7b641ce92a9547240a2d04d0e1aca4f48f2341c9",
    D / "receiver/events.hh": "0a83fdf5f0b81b8ca9a19a9fb45101cb387824cc0b300d0192fbaf0951f5548c",
    # Current static pins. Timing 04 recorded the interpreter path, not its hash.
    RUBY: "104c2acc3bbf6102696bd888ca13f043822545c40a304a881000ab262eb1c40f",
    Path("/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"):
        "81c41b1d1b7789efd7dfe623481ddffc684fc9a9b78c387c40e6512cb8842524",
}


def require(ok, field):
    if not ok:
        raise ValueError(field)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def decode(raw):
    def unique(pairs):
        obj = dict(pairs)
        require(len(obj) == len(pairs), "duplicate JSON key")
        return obj

    def invalid(_):
        raise ValueError("invalid JSON number")

    return json.loads(raw.decode("utf-8"), object_pairs_hook=unique, parse_constant=invalid)


def directory(path):
    for parent in [*reversed(path.parents), path]:
        require(stat.S_ISDIR(parent.lstat().st_mode), "non-directory or symlink")


def read(path):
    directory(path.parent)
    before = path.lstat()
    require(stat.S_ISREG(before.st_mode), "regular input required")
    raw = path.read_bytes()
    after = path.lstat()
    require(os.path.samestat(before, after) and before.st_ctime_ns == after.st_ctime_ns
            and len(raw) == before.st_size, "unstable input")
    return raw


def revision():
    # The original checkout uses a loose main ref. Refuse alternate layouts.
    require(read(Path(".git/HEAD")) == b"ref: refs/heads/main\n", "main required")
    ref = read(Path(".git/refs/heads/main"))
    require(re.fullmatch(rb"[0-9a-f]{40}\n", ref), "invalid main ref")
    return ref[:-1].decode()


def build_id(raw):
    """GNU build ID in a pinned x86-64 ELF64 PT_NOTE segment, little endian."""
    require(raw[:7] == b"\x7fELF\x02\x01\x01" and len(raw) >= 64 and
            struct.unpack_from("<H", raw, 18)[0] == 62, "ELF format")
    offset, = struct.unpack_from("<Q", raw, 32)
    size, count = struct.unpack_from("<HH", raw, 54)
    require(size == 56 and offset + size * count <= len(raw), "ELF headers")
    ids = []
    for i in range(count):
        kind, _, pos, _, _, length = struct.unpack_from("<IIQQQQ", raw, offset + i * size)
        if kind != 4:
            continue
        end = pos + length
        require(end <= len(raw), "ELF notes")
        while pos < end:
            require(pos + 12 <= end, "short ELF note")
            n, d, tag = struct.unpack_from("<III", raw, pos)
            pos += 12
            desc = pos + ((n + 3) & ~3)
            nxt = desc + ((d + 3) & ~3)
            require(nxt <= end, "truncated ELF note")
            if tag == 3 and raw[pos:pos + n] == b"GNU\0":
                ids.append(raw[desc:desc + d].hex())
            pos = nxt
    require(len(ids) == 1 and ids[0], "unique ELF build ID")
    return ids[0]


class Inputs:
    """Consume only fixed names. Hash lists are lookup tables, never itineraries."""

    def __init__(self):
        self.pins = dict(PINS)
        self.files = {}
        for path in PINS:
            if path.name in ("SHA256SUMS", "inputs.sha256"):
                self.include(path)
        for path in (Q / "SHA256SUMS", Q / "source.sha256", A / "SHA256SUMS"):
            self.include(path)

    def include(self, path):
        seen = set()
        for line in self.get(path).decode().splitlines():
            match = re.fullmatch(r"([0-9a-f]{64})  (.+)", line)
            require(match, "checksum syntax")
            digest, name = match.groups()
            key = Path(name)
            require(key not in seen and str(key) == name and ".." not in key.parts,
                    "ambiguous checksum key")
            seen.add(key)
            require(self.pins.setdefault(key, digest) == digest, "conflicting seals")

    def get(self, path):
        require(path in self.pins, "missing independent input pin")
        raw = read(path)
        digest = sha(raw)
        require(self.pins[path] == digest, f"changed input {path.name}")
        key = str(path.relative_to(Path.cwd()) if path.is_relative_to(Path.cwd()) else path)
        require(self.files.setdefault(key, digest) == digest, "inconsistent input alias")
        return raw

    def elf(self, path, *, executable=False):
        if executable:
            require(os.access(path, os.X_OK), "executable permission")
        raw = self.get(path)
        return dict(path=str(path.absolute()), sha256=self.pins[path], build_id=build_id(raw))


def launch(inputs):
    def installed_source(name):
        source = inputs.get(Path("ros2_ws/src/nsk_swarm/launch") / name)
        installed = Path("install/nsk_swarm/share/nsk_swarm/launch") / name
        inputs.pins[installed] = sha(source)
        return inputs.get(installed)

    installed_source("explore.launch.py")
    return routes(installed_source("swarm_sim.launch.py"))


def routes(raw):
    """Read the fixed launch grammar without importing, evaluating or executing it."""
    tree = ast.parse(raw)
    require(sum(ast.unparse(x) == "NUM_ROBOTS = 5" for x in tree.body) == 1, "robot count")
    fn, = [x for x in tree.body if isinstance(x, ast.FunctionDef)
           and x.name == "generate_launch_description"]
    start, = [i for i, x in enumerate(fn.body) if ast.unparse(x) == "bridge_topics = []"]
    loop, tail = fn.body[start + 1:start + 3]
    require(isinstance(loop, ast.For) and ast.unparse(loop.target) == "n" and
            ast.unparse(loop.iter) == "range(NUM_ROBOTS)" and not loop.orelse, "route loop")
    group, = loop.body
    for node in (group, tail):
        require(isinstance(node, ast.AugAssign) and isinstance(node.op, ast.Add)
                and ast.unparse(node.target) == "bridge_topics" and isinstance(node.value, ast.List),
                "route list")
    result = []
    for n in range(5):
        for item in group.value.elts:
            left, index, right = item.values
            require(ast.unparse(index.value) == "n" and index.conversion == -1
                    and index.format_spec is None, "robot index")
            result.append(left.value + str(n) + right.value)
    result.extend(ast.literal_eval(tail.value))
    calls = [node for node in ast.walk(fn) if isinstance(node, ast.Call)]
    shared, = [call for call in calls if ast.unparse(call.func) == "ExecuteProcess"
               and "'ros2'" in ast.unparse(call)]
    require(ast.unparse(shared) == "ExecuteProcess(cmd=['ros2', 'run', 'ros_gz_bridge', "
            "'parameter_bridge'] + bridge_topics, output='screen')", "shared launch")
    clock, = [call for call in calls if ast.unparse(call.func) == "Node"
              and "name='clock_bridge'" in ast.unparse(call)]
    require(ast.unparse(clock) == "Node(package='ros_gz_bridge', executable='parameter_bridge', "
            f"name='clock_bridge', arguments=['{writers.CLOCK_ROUTE}'], "
            "parameters=[{'use_sim_time': False}], output='screen')", "clock launch")
    return result


def selection(dirs, name, expected):
    """First matching ordinary file or exact sibling SONAME link in the pinned search list."""
    for folder in dirs:
        path = folder / name
        try:
            info = path.lstat()
        except FileNotFoundError:
            continue
        if stat.S_ISLNK(info.st_mode):
            target = os.readlink(path)
            require(target == Path(expected).name, "loader link")
            path = folder / target
        require(str(path) == expected and stat.S_ISREG(path.lstat().st_mode),
                "loader shadow or substitution")
        return
    raise ValueError("missing loader selection")


def passive_pair(inputs):
    build = decode(inputs.get(BUILD / "diagnostic.json"))
    pair = {k: build[k] for k in ("passive", "bridge")}
    exe = BUILD / "passive/lib/ros_gz_bridge/parameter_bridge"
    lib = BUILD / "libros_gz_bridge.so"
    for key, path in (("passive", exe), ("bridge", lib)):
        require(pair[key]["path"] == str(path.absolute()) and
                pair[key]["sha256"] == inputs.pins[path] == inputs.pins[path.absolute()],
                "passive build seals")
    for path in (BUILD / "receiver.cc", BUILD / "parameter_bridge.cpp",
                 D / "receiver/bridge/boundary/build.py", D / "receiver/bridge/boundary/boundary.cc",
                 ARCHIVE):
        inputs.get(path)
    lines = inputs.get(Q / "proof/link.log").decode().splitlines()

    def output(path):
        line, = [x for x in lines if x.endswith(" -o " + str(path.absolute()))]
        return line

    link = output(exe).split()
    require(all(str(path.absolute()) in link for path in
                (lib, ARCHIVE, BUILD / "receiver.o", BUILD / "passive/boundary.o"))
            and "WITNESS" not in output(BUILD / "passive/boundary.o"), "passive linkage")
    library, = [line.split() for line in lines if f" -o {lib.absolute()} " in line]
    require(all(str((BUILD / (name + ".o")).absolute()) in library for name in
                ("service", "geometry_msgs", "nav_msgs", "sensor_msgs", "tf2_msgs")), "bridge linkage")
    service = output(BUILD / "service.o")
    require("FAST_PILOT" not in service and "CONTROLS" not in service and
            b"constexpr auto interval = 10ms;" in inputs.get(BUILD / "service.cc"), "sampler")
    return pair


def objects(inputs, paths, routes):
    # Independent build assertion first. Inspect current selections separately.
    pair = passive_pair(inputs)
    reference = decode(inputs.get(P / "loader.json"))
    timing = decode(inputs.get(TIMING / "diagnostic.json"))

    def current(obj, executable=False):
        actual = inputs.elf(Path(obj["path"]), executable=executable)
        require(actual == obj, "current ELF mismatch")
        return actual

    server = {k: current(v) for k, v in reference["server_plugin_check"].items()}
    loader = dict(server_plugin_check=server)
    selection(paths, "libgz-sim8.so.8", server["core"]["path"])
    selection(paths[:1], "libgz-sim-pose-publisher-system.so", server["plugin"]["path"])
    for role in ("shared", "clock"):
        ref = reference[role]
        exe = current(ref["exe"], True)
        resolved = {k: current(v) for k, v in ref["resolved"].items()}
        loader[role] = dict(exe=exe, resolved=resolved)
        search = [BUILD.absolute(), *paths] if role == "shared" else paths
        for key, name in (("bridge", "libros_gz_bridge.so"), ("probe", "libk4_timing.so"),
                          ("libgz-transport13", "libgz-transport13.so.13"),
                          ("libgz-msgs10", "libgz-msgs10.so.10"), ("libzmq", "libzmq.so.5")):
            obj = resolved[key] if key in resolved else loader["shared"]["resolved"][key]
            selection([*search, Path("/usr/lib/x86_64-linux-gnu")], name, obj["path"])
    require(timing == dict(server, bridge=loader["clock"]["resolved"]["bridge"]), "timing build")
    require(pair == dict(passive=loader["shared"]["exe"], bridge=loader["shared"]["resolved"]["bridge"]),
            "independent passive pair")

    snapshot = decode(inputs.get(B / "processes.json"))

    def observed(role):
        pid, = snapshot["roles"][role]
        proc, = [p for p in snapshot["processes"] if p["pid"] == pid]
        return proc

    gz = Path("/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz")
    require(inputs.get(gz).startswith(b"#!/usr/bin/env ruby\n") and os.access(gz, os.X_OK)
            and os.readlink("/usr/bin/ruby") == RUBY.name and observed("sim")["exe"] == str(RUBY),
            "simulator interpreter")
    sim = inputs.elf(RUBY, executable=True)
    shared = [loader["shared"]["exe"]["path"], *routes]
    require(shared == observed("pose_bridge")["argv"], "shared route identity or order")
    clock = observed("clock_bridge")
    require(clock["argv"][:-1] == [loader["clock"]["exe"]["path"], writers.CLOCK_ROUTE,
            "--ros-args", "-r", "__node:=clock_bridge", "--params-file"] and
            re.fullmatch(r"/tmp/launch_params_\w+", clock["argv"][-1]), "clock arguments")
    return dict(loader=loader, passive_pair=pair, sim_exe=sim, bridge_after_exec=shared)
