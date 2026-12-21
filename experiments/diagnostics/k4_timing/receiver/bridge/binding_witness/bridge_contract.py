"""Fixed W5c.2 inputs. No command, object or loader setting comes from evidence."""
import os
from pathlib import Path
import re
import subprocess

from ....supervisor import review_plan, static_inputs as si, storage
from ....supervisor.review_plan import canonical
from ....supervisor.static_inputs import require, sha
from . import inventory as elf

HERE = Path(__file__).resolve().parent
X = si.LOGS / "w5c2_private_001"
BUILD = X.with_suffix(".build")
OBSERVER = BUILD / "bridge_audit.so"
PUBLISH = si.LOGS / "room74_k4_export_d92645b/publish"
SONAME = elf.TRANSPORT.with_name("libgz-transport13.so.13")
SYMBOLS = elf.MANDATORY + elf.OPTIONAL
ORDER = [f"{i}{arm}" for i in range(1, 7) for arm in ("AB" if i % 2 else "BA")]
NS = 10**9
ARM_BYTES = 128 << 20
TOTAL_BYTES = 2 << 30
MAX_TASKS = 64
LIMITS = dict(AS=4 << 30, CPU=60, FSIZE=8 << 20, CORE=0, NOFILE=512, NPROC=1024)
BOUNDS = dict(arm=60, ready=15, publish=20, shutdown=15, term=2, tasks=MAX_TASKS,
              arm_bytes=ARM_BYTES, total_bytes=TOTAL_BYTES, limits=LIMITS,
              floor=storage.FLOOR, stop=storage.STOP, launch=storage.LAUNCH, preferred=1 << 34)


def schedule():
    """Route indices in W2 order. The publisher advertises in a different order."""
    for tick in range(600):
        stamp = (tick+1)*10_000_000
        for robot in range(5):
            yield 5*robot+4, stamp
            if tick % 2 == 0:
                yield 5*robot+1, stamp
                if robot != 4:
                    yield 25, stamp+robot
            if tick % 20 == 0:
                yield 5*robot+2, stamp
        if tick % 5 == 4:
            for robot in range(5):
                yield 5*robot+3, stamp


def token(operation, label):
    return sha(f"w5c2/{operation}/{label}".encode())[:32]


def spec(manifest, label):
    index = ORDER.index(label)
    key = token(manifest["operation"], label)
    partition = "w5c2_" + key
    arm = X.absolute() / label
    port = 31000 + int(manifest["operation"][:8], 16) % 9000 + index*2
    env = dict(elf.ENV, HOME=str(arm), GZ_PARTITION=partition, GZ_IP="127.0.0.1",
               GZ_DISCOVERY_MSG_PORT=str(port), GZ_DISCOVERY_SRV_PORT=str(port+1),
               ROS_DOMAIN_ID=str(60+(port//2) % 35), ROS_AUTOMATIC_DISCOVERY_RANGE="OFF",
               ROS_LOG_DIR=str(arm/"roslogs"), ROS_HOME=str(arm/"ros"),
               AMENT_PREFIX_PATH="/opt/ros/jazzy", ROS_DISTRO="jazzy", ROS_VERSION="2",
               RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    bridge = dict(env, K4_TRACE_DIR=str(arm/partition), SERVICE_DIR=str(arm/"service"),
                  LD_LIBRARY_PATH=manifest["search"])
    if label.endswith("B"):
        bridge["LD_AUDIT"] = str(OBSERVER.absolute())
    return dict(label=label, token=key, trace=partition,
                bridge=dict(argv=manifest["argv"], env=bridge),
                publish=dict(argv=[str(PUBLISH.absolute()), str(arm/"emissions.csv"), "120", "10500"],
                             env=dict(env, LD_LIBRARY_PATH=manifest["base"])))


def static(revision, operation):
    require(re.fullmatch("[0-9a-f]{32}", operation), "operation")
    raw, digest = review_plan.build("b3test_room74_k4_timing_review", revision)
    doc = si.decode(raw)
    plan = doc["plan"]
    require(plan["review_only"] is True and plan["attempt"] is None and len(doc["manifest"]) == 68
            and plan["manifest_sha256"] ==
            "71e6c70ea81e48be8f7b9b8842962b0d257cb2d46113446835e72a9c648373c9", "W2 inputs")
    roles = plan["writers"]
    argv = roles["bridge_after_exec"]
    require(len(argv) == 27 and argv[0] == str(elf.PASSIVE.absolute()), "bridge routes")
    real = {str(p): elf.inspect(p) for p in elf.PINS}
    elf.caller(real[str(elf.TRANSPORT)])
    exports = real[str(elf.PASSIVE)]["exports"]
    require(len(exports) == 70 and elf.NAMES <= exports.keys(), "passive exports")
    require(os.readlink(SONAME) == elf.TRANSPORT.name, "direct Transport SONAME")
    publisher = elf.inspect(PUBLISH)
    require(publisher["sha256"] == "985b535c1d20bd8a6bd0f42d09c786dfda1d46d65b41639f3c1f02c365b26b78"
            and publisher["build_id"] == si.build_id(si.read(PUBLISH)) ==
            "3dfa3a8daf0fde29b8f9c7054aa1e75cec4d935e" and os.access(PUBLISH, os.X_OK), "publisher")
    source = sha(si.read(HERE.parent/"export/publish.cc"))
    require(source == "b4f28e87bb408bebb85b9f1e4a953b99e4cb79757fa37abd176b52c302d5cbe3",
            "publisher source")
    base = plan["sourced_ld_library_path"]
    search = plan["bridge_trace_env"]["LD_LIBRARY_PATH"]
    require(search == f"{si.BUILD.absolute()}:{(si.TIMING/'overlay').absolute()}:{base}", "search")
    shared = roles["loader"]["shared"]["resolved"]
    files = {k: elf.fingerprint(Path(v["path"])) for k, v in shared.items()}
    for k, v in files.items():
        require(v["sha256"] == shared[k]["sha256"], "library drift")
        v["build_id"] = shared[k]["build_id"]
    for k, name in (("libgz-transport13", "libgz-transport13.so.13"),
                    ("libgz-msgs10", "libgz-msgs10.so.10"), ("libzmq", "libzmq.so.5")):
        si.selection([*map(Path, base.split(":")), Path("/usr/lib/x86_64-linux-gnu")],
                     name, files[k]["path"])
    files["bridge_exe"] = elf.fingerprint(elf.PASSIVE.absolute())
    files["publisher"] = elf.fingerprint(PUBLISH.absolute())
    require(si.read(HERE/"symbols.def").decode().splitlines() ==
            [f"Z({i}, {name})" for i, name in enumerate(SYMBOLS)], "counter order")
    sources = {p.name: sha(si.read(p)) for p in
               [*HERE.glob("bridge_*.py"), HERE/"inventory.py", HERE/"bridge_observer.c",
                HERE/"symbols.def", HERE/"test_bridge.py"]}
    for item in real.values():
        item.pop("plt", None)
    return dict(schema="nsk.w5c2.1", revision=revision, operation=operation, inputs=doc["manifest"],
                review=digest, real=real, publisher=publisher, source=source, objects=files,
                sources=sources, argv=argv, base=base, search=search, order=ORDER, bounds=BOUNDS,
                alias=[os.readlink(SONAME), SONAME.lstat().st_ctime_ns],
                workload=sha(canonical(list(schedule()))))


def header(root, target, source, tokens):
    def array(values):
        return "{" + ",".join(str(n)+"ULL" for n in values) + "}"

    require(re.fullmatch(r"/[a-zA-Z0-9_./-]+", str(root)), "compiler root")
    return (f'#define ROOT "{root}"\n'
            f'static const struct identity target_id = {array(target)};\n'
            f'static const struct identity source_id = {array(source)};\n'
            'static const unsigned char tokens[][16] = {' +
            ",".join(array(bytes.fromhex(t)) for t in tokens) + '};\n').encode()


def approved(m):
    return header(elf.BUILD.absolute(), m["objects"]["bridge_exe"]["identity"],
                  m["objects"]["libgz-transport13"]["identity"],
                  [token(m["operation"], label) for label in ORDER if label.endswith("B")])


def compile_observer(folder, config, *, synthetic_limit=None):
    with (folder/"approved.h").open("xb") as f:
        f.write(config)
    flags = [] if synthetic_limit is None else ["-DSYNTHETIC", f"-DLIMIT={synthetic_limit}"]
    subprocess.run(["/usr/bin/gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-fPIC", "-shared", "-fno-plt", "-Wl,-z,lazy", "-I", folder.absolute(),
                    *flags, HERE/"bridge_observer.c", "-o", (folder/OBSERVER.name).absolute()],
                   check=True, timeout=20, env=dict(elf.ENV, TMPDIR=str(folder.absolute())),
                   preexec_fn=lambda: elf.limits(True))


def built(m):
    require({p.name for p in BUILD.iterdir()} == {"approved.h", OBSERVER.name, "manifest.json"}
            and si.read(BUILD/"approved.h") == approved(m), "observer build")
    obj = elf.inspect(OBSERVER.absolute())
    require(not obj["plt"] and not obj["now"] and set(obj["audit"]) ==
            {"la_version", "la_objopen", "la_preinit", "la_symbind64", "la_objclose"}, "audit ABI")
    return dict(m, observer=obj)


def identities(m, role, enabled):
    files = m["objects"]
    if role == "publish":
        return [files[k] for k in ("publisher", "libgz-transport13", "libgz-msgs10", "libzmq")]
    return [v for k, v in files.items() if k != "publisher"] + ([m["observer"]] if enabled else [])
