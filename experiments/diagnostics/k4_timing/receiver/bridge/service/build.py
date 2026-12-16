"""Private bridge library only. Never invoke Ninja builds or change retained inputs."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess as sp
import sys

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parents[2]))
import objects

old = Path('experiments/logs/b3test/room74_k4_timing_b2d77ba/build').resolve()
tree = old/'bridge-build'
out = Path(sys.argv[1]).resolve()
if not __debug__ or shutil.disk_usage(out.parent).free < 11000000000:
    raise RuntimeError('need assertions and at least 1 GB above the SSD floor')
os.environ['TMPDIR'] = str(out)
lines = sp.check_output(['ninja', '-t', 'commands', 'ros_gz_bridge'], cwd=tree, text=True).splitlines()
link = shlex.split(lines[-1])
assert link[:3] == [':', '&&', '/usr/bin/c++'] and link[-2:] == ['&&', ':']
link = link[2:-2]
assert link[link.index('-o')+1] == 'libros_gz_bridge.so'
link = [str(tree/s) if s.endswith('.o') else s for s in link]
factory = old/'ros_gz-1.0.25/ros_gz_bridge/src/factory.hpp'
names = ['geometry_msgs', 'sensor_msgs', 'nav_msgs', 'tf2_msgs']
replacements = {str(tree/f'CMakeFiles/ros_gz_bridge.dir/generated/factories/{n}.cpp.o'):
                str(out/(n+'.o')) for n in names}
assert set(replacements) <= set(link)


def run(args):
    print(shlex.join(args), flush=True)
    sp.run(args, cwd=out, check=True)


def compile_one(item):
    target, obj = item
    args, = [shlex.split(s) for s in lines if s.endswith('/factories/'+Path(target).name[:-2])]
    assert args[0] == '/usr/bin/c++' and args[-2] == '-c'
    run([args[0], '-I'+str(out), '-I'+str(here), *args[1:args.index('-MD')],
         '-c', args[-1], '-o', obj])


if sys.argv[2] == 'factories':
    out.mkdir()
    # First prove the retained object set reproduces the tested library exactly.
    baseline = link.copy()
    baseline[link.index('-o')+1] = 'baseline.so'
    run(baseline)
    assert (out/'baseline.so').read_bytes() == (old/'overlay/libros_gz_bridge.so').read_bytes()
    text = factory.read_text()
    for before, after in [
        ('#include "k4_bridge.hh"', '#include "k4_bridge.hh"\n#include "service.hh"'),
        ('gz_to_ros_parameters, taps](', 'gz_to_ros_parameters, taps, id=service::bind_topic(topic_name)]('),
        ('        taps.received(_msg);',
         '        service::Callback active(id, service::key(_msg, 0));\n        taps.received(_msg);')]:
        assert text.count(before) == 1
        text = text.replace(before, after)
    (out/'factory.hpp').write_text(text)
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(compile_one, replacements.items()))
elif sys.argv[2] in ('link','link-pilot'):
    for mode in ('passive', 'control'):
        dest = out/mode
        dest.mkdir()
        flags = ['-DCONTROLS'] if mode == 'control' else []
        if sys.argv[2] == 'link-pilot':
            flags.append('-DFAST_PILOT')
        run(['/usr/bin/c++', '-O3', '-std=gnu++17', '-Wall', '-Wextra', '-Werror', '-fPIC',
             '-pthread', *flags, '-c', str(here/'service.cc'), '-o', str(dest/'service.o')])
        args = [replacements.get(s,s) for s in link]
        args[args.index('-o')+1] = str(dest/'libros_gz_bridge.so')
        args.insert(args.index('-o')+2, str(dest/'service.o'))
        run(args)
        manifest = json.loads((old/'diagnostic.json').read_text())
        manifest['bridge'] = objects.identity(dest/'libros_gz_bridge.so')
        (dest/'diagnostic.json').write_text(json.dumps(manifest, indent=2))
else:
    raise ValueError(sys.argv[2])
