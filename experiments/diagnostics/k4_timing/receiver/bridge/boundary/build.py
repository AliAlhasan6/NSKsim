"""Recompile only the private diagnostic translation units affected by private.patch."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess as sp
import sys

here = Path(__file__).resolve().parent
j = here.parent
sys.path.insert(0, str(j.parents[1]))
import objects

logs = Path("experiments/logs/b3test").resolve()
old = logs/"room74_k4_timing_b2d77ba/build"
tree = old/"bridge-build"
source = old/"ros_gz-1.0.25/ros_gz_bridge/src"
y = logs/"room74_k4_service_d36f0be"
out = Path(sys.argv[1]).resolve()/"build"
if not __debug__ or shutil.disk_usage(out.parent).free <= 11000000000:
    raise RuntimeError("need assertions and 1 GB above SSD floor")
os.environ["TMPDIR"] = str(out)
os.environ["PKG_CONFIG_PATH"] = ":".join(map(str, Path("/opt/ros/jazzy/opt").glob("*/lib/pkgconfig")))
flags = shlex.split(sp.check_output(["pkg-config","--cflags","--libs","gz-transport13"],text=True))


def run(args):
    print(shlex.join(map(str,args)), flush=True)
    sp.run(args, check=True)


def commands(target):
    raw = sp.check_output(["ninja","-t","commands",target],cwd=tree,text=True)
    return [shlex.split(line) for line in raw.splitlines()]


lines = commands("ros_gz_bridge")
names = ["geometry_msgs","nav_msgs","sensor_msgs","tf2_msgs"]
replacements = {str(tree/f"CMakeFiles/ros_gz_bridge.dir/generated/factories/{n}.cpp.o"):
                str(out/(n+".o")) for n in names}


def compile_one(name):
    main = name=="main"
    src = source/"parameter_bridge.cpp" if main else tree/("generated/factories/"+name+".cpp")
    args, = [a for a in (commands("parameter_bridge") if main else lines) if a[-1]==str(src)]
    assert args[0]=="/usr/bin/c++" and args[-2]=="-c"
    run([args[0],"-I"+str(out),"-I"+str(here),"-I"+str(j/"service"),"-I"+str(source),
         *args[1:args.index("-MD")],"-c",out/src.name if main else src,"-o",out/(name+".o")])


if sys.argv[2]=="compile":
    out.mkdir()
    for path in (source/"parameter_bridge.cpp",y/"build/factory.hpp",j/"receiver.cc",j/"service/service.cc"):
        shutil.copyfile(path, out/path.name)
    run(["patch","--fuzz=0","-p1","-d",out,"-i",here/"private.patch"])
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(compile_one,["main",*names]))
    sys.exit()

assert sys.argv[2]=="link" and not (out/"diagnostic.json").exists()
common = ["g++","-std=gnu++17","-pthread","-Wall","-Wextra","-Werror","-O2","-I"+str(here)]
run([*common,"-I"+str(j),"-c",out/"receiver.cc",*flags,"-o",out/"receiver.o"])
run([*common,"-O3","-I"+str(j/"service"),"-fPIC","-c",out/"service.cc","-o",out/"service.o"])
link = lines[-1]
assert link[:3]==[":","&&","/usr/bin/c++"] and link[-2:]==["&&",":"]
args = [str(tree/s) if s.endswith(".o") else s for s in link[2:-2]]
assert set(replacements)<=set(args)
lib = out/"libros_gz_bridge.so"
args[args.index("-o")+1] = lib
run([*(replacements.get(s,s) for s in args),out/"service.o"])
manifest = json.loads((y/"sparse/passive/diagnostic.json").read_text())
manifest["bridge"] = objects.identity(lib)
# Reuse the verified private static ZeroMQ and the original parameter_bridge link flags.
archive = logs/"room74_k4_receiver_a6a00b0/verified/test.a"
assert hashlib.sha256(archive.read_bytes()).hexdigest()=="ee874976f1895e18f764a6aa98318d9eba1b4a62d9e04d422e0cde88939050f3"
link = commands("parameter_bridge")[-1]
libs = link[link.index("libros_gz_bridge.so")+1:-2]
assert all(x.startswith(("/usr/lib/","/opt/ros/jazzy/","-l","-rdynamic","-Wl,-rpath-link,")) for x in libs)
for variant in ["passive","witness"]:
    dest = out/variant
    exe = dest/"lib/ros_gz_bridge/parameter_bridge"
    exe.parent.mkdir(parents=True)
    extra = ["-DWITNESS"] if variant=="witness" else []
    run([*common,*extra,"-c",here/"boundary.cc","-o",dest/"boundary.o"])
    run(["g++","-no-pie","-pthread",out/"main.o",out/"receiver.o",dest/"boundary.o",
         "-Wl,--wrap=_ZN3zmq6pipe_t5writeEPKNS_5msg_tE","-Wl,--wrap=_ZN3zmq6pipe_t5flushEv",
         lib,*libs,"-Wl,--whole-archive",archive,"-Wl,--no-whole-archive",
         "-lgssapi_krb5","-lsodium","-lpgm","-lnorm","-lbsd","-o",exe])
    manifest[variant] = objects.identity(exe)
(out/"diagnostic.json").write_text(json.dumps(manifest,indent=2))
run([*common,here/"publish.cc",*flags,"-o",out/"publish"])
