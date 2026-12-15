"""Private links of the unchanged 1.0.25 parameter_bridge target, no build-tree writes."""
from pathlib import Path
import hashlib
import json
import os
import shlex
import shutil
import subprocess as sp
import sys

logs = Path('experiments/logs/b3test')
bridge = (logs/'room74_k4_timing_b2d77ba/build').resolve()
archive = Path('/usr/lib/x86_64-linux-gnu/libzmq.a')
renamed = logs/'room74_k4_receiver_a6a00b0/verified/test.a'
main = bridge/'ros_gz-1.0.25/ros_gz_bridge/src/parameter_bridge.cpp'
src = Path(__file__).parent
out = Path(sys.argv[1]).resolve()
out.mkdir()
if shutil.disk_usage(out).free <= 10_500_000_000:
    sys.exit('Insufficient SSD reserve')
os.environ['TMPDIR'] = str(out)
os.environ['PKG_CONFIG_PATH'] = ':'.join(map(str, Path('/opt/ros/jazzy/opt').glob('*/lib/pkgconfig')))
for path, digest in [
    (main, '5ea7a567e6c734f586dadfdcfff8d70b44524e2a95c4ff39dd34f5e5f407d705'),
    (archive, '2872e36ebfb8be53f7926569cce98811e0d28cc287b22be017f6963952e99c0f'),
    (renamed, 'ee874976f1895e18f764a6aa98318d9eba1b4a62d9e04d422e0cde88939050f3'),
]:
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        sys.exit(f'Input changed: {path}')
    print(path, digest)
sp.run(['sha256sum','-c','--strict','--quiet','SHA256SUMS'],cwd=bridge.parent,check=True)
flags = shlex.split(sp.check_output(['pkg-config','--cflags','--libs','gz-transport13'],text=True))
assert sp.check_output(['pkg-config','--modversion','gz-transport13'],text=True).strip()=='13.6.0'


def run(args):
    print(shlex.join(map(str,args)),flush=True)
    sp.run(args,check=True)


# Extract the original flags. Do not execute Ninja's commands or update its outputs.
commands = sp.check_output(['ninja','-t','commands','parameter_bridge'],
                           cwd=bridge/'bridge-build',text=True).splitlines()
compile_cmd, = [shlex.split(line) for line in commands if line.endswith(' -c '+str(main))]
link = shlex.split(commands[-1])
assert link[:3]==[':', '&&', '/usr/bin/c++'] and link[-2:]==['&&',':']
run([*compile_cmd[:compile_cmd.index('-MD')],'-c',main,'-o',out/'main.o'])
run(['g++','-O2','-Wall','-Wextra','-pthread',src/'publisher.cc',*flags,'-o',out/'publisher'])
run(['g++','-O2','-Wall','-Wextra','-pthread','-c',src/'receiver.cc',*flags,'-o',out/'receiver.o'])
libs = link[link.index('libros_gz_bridge.so')+1:-2]
assert all(x.startswith(('/usr/lib/','/opt/ros/jazzy/','-l','-rdynamic','-Wl,-rpath-link,')) for x in libs)
for variant in ['base','probe']:
    target = out/variant/'lib/ros_gz_bridge/parameter_bridge'
    target.parent.mkdir(parents=True)
    probe = variant=='probe'
    wrappers = [out/'receiver.o','-Wl,--wrap=_ZN3zmq6pipe_t5writeEPKNS_5msg_tE',
                '-Wl,--wrap=_ZN3zmq6pipe_t5flushEv'] if probe else []
    run(['g++','-no-pie','-pthread',out/'main.o',*wrappers,
         bridge/'overlay/libros_gz_bridge.so',*libs,
         '-Wl,--whole-archive',renamed if probe else archive,'-Wl,--no-whole-archive',
         '-lgssapi_krb5','-lsodium','-lpgm','-lnorm','-lbsd','-o',target])
sys.path.insert(0,str(src.parents[1]))
from objects import identity
files = [out/k/'lib/ros_gz_bridge/parameter_bridge' for k in ('probe','base')]
files += [Path('/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge'),
          Path('/opt/ros/jazzy/opt/gz_transport_vendor/lib/libgz-transport13.so.13.6.0'),
          Path('/opt/ros/jazzy/opt/gz_msgs_vendor/lib/libgz-msgs10.so.10.4.0'),
          Path('/usr/lib/x86_64-linux-gnu/libzmq.so.5.2.5'),out/'publisher']
(out/'identities.json').write_text(json.dumps({str(p):identity(p) for p in files},indent=2))
