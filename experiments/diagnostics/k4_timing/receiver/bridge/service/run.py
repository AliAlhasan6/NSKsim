"""One private shared 26-route bridge and the original connected synthetic source."""
from pathlib import Path
import gzip
import json
import os
import resource
import shutil
import signal
import subprocess as sp
import sys
import time
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
import objects

if not __debug__:
    raise RuntimeError('assertions required')
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
logs = Path('experiments/logs/b3test')
original = (logs/'room74_k4_bridge_b8ce6ef/build').resolve()
old = (logs/'room74_k4_timing_b2d77ba/build').resolve()
gate = json.loads((logs/'b3test_room74_k4_timing_03_evidence/receiver-gate.json').read_text())
identities = json.loads((original/'identities.json').read_text())
exe = original/'probe/lib/ros_gz_bridge/parameter_bridge'
publisher = original/'publisher'
args = gate['topics']
assert len(set(args)) == len(args) == 26 and str(exe) == gate['objects']['parameter_bridge']['path']
build, dest = map(lambda x: Path(x).resolve(), sys.argv[1:3])
dest.mkdir()


def write(path, data):
    path.write_text(json.dumps(data, indent=2)+'\n')


def capture(p, folder, role, manifest):
    root = Path('/proc')/str(p.pid)
    maps = (root/'maps').read_text()
    with gzip.open(folder/(role+'.maps.gz'), 'wt') as f:
        f.write(maps)
    argv = (root/'cmdline').read_bytes().decode().strip('\0').split('\0')
    assert argv == p.args and (root/'exe').resolve() == Path(argv[0])
    assert int((root/'stat').read_text().rsplit(')', 1)[1].split()[1]) == os.getpid()
    libs = objects.mapped(p.pid, 'bridge', manifest) if role == 'bridge' else {}
    for key in identities:
        path = Path(key)
        name = path.name.split('.so')[0]
        if key != argv[0] and name not in ('libgz-transport13', 'libgz-msgs10', 'libzmq'):
            continue
        st = path.stat()
        (dev,ino,mapped), = {tuple(line.split(maxsplit=5)[3:]) for line in maps.splitlines()
                             if len(line.split(maxsplit=5)) == 6 and
                             Path(line.split(maxsplit=5)[5]).name.split('.so')[0] == name}
        assert mapped == key and int(ino) == st.st_ino
        assert tuple(int(s,16) for s in dev.split(':')) == (os.major(st.st_dev), os.minor(st.st_dev))
        libs[name] = objects.identity(path)
        assert libs[name] == identities[key]
    assert Path(argv[0]).name in libs
    write(folder/(role+'.json'), dict(pid=p.pid, parent=os.getpid(), argv=argv, libs=libs,
          affinity=sorted(os.sched_getaffinity(p.pid)), policy=os.sched_getscheduler(p.pid),
          nice=os.getpriority(os.PRIO_PROCESS, p.pid),
          threads={t.name:(t/'comm').read_text().strip() for t in (root/'task').iterdir()},
          status=[s for s in (root/'status').read_text().splitlines()
                  if s.startswith(('Uid:', 'CapEff:', 'Seccomp:'))]))


def case(label, mode):
    print(label, time.ctime(), flush=True)
    folder = dest/label
    free = shutil.disk_usage(dest).free
    assert free > 10500000000
    folder.mkdir()
    trace = folder/'traces'
    trace.mkdir()
    env = {k:v for k,v in os.environ.items() if not k.startswith(
           ('GZ_', 'IGN_', 'K4_', 'SERVICE_', 'LD_PRELOAD', 'LD_DEBUG', 'ROS_', 'RMW_', 'FASTRTPS_', 'FASTDDS_'))}
    port = 31000 + os.getpid()%10000
    settings = dict(GZ_PARTITION='svc'+uuid.uuid4().hex, GZ_IP='127.0.0.1',
                    GZ_DISCOVERY_MSG_PORT=str(port), GZ_DISCOVERY_SRV_PORT=str(port+1),
                    ROS_DOMAIN_ID=str(60+os.getpid()%35), ROS_AUTOMATIC_DISCOVERY_RANGE='OFF',
                    ROS_LOG_DIR=str(folder/'roslogs'), ROS_HOME=str(folder/'ros'))
    env.update(settings)
    overlay = old/'overlay'
    extra = dict(K4_TRACE_DIR=str(trace))
    variant = old
    if mode != 'off':
        variant = build/('passive' if mode in ('on','outside') else 'control')
        extra['SERVICE_DIR'] = str(folder)
        if mode == 'outside':
            extra['K4_TEST_INJECT'] = '1'
        elif mode != 'on':
            extra['SERVICE_CONTROL'] = mode
    manifest = json.loads((variant/'diagnostic.json').read_text())
    prefix = '' if variant == old else str(variant)+':'
    extra['LD_LIBRARY_PATH'] = prefix+str(overlay)+':'+env['LD_LIBRARY_PATH']
    write(folder/'spec.json', dict(settings=settings, extra=extra, mode=mode, parent=os.getpid(),
                                   start=time.monotonic_ns(), free=free))
    status = {}
    children = []

    def launch(role, cmd, environment):
        with (folder/(role+'.log')).open('xb') as f:
            p = sp.Popen(list(map(str,cmd)), env=environment, stdout=f, stderr=sp.STDOUT,
                         start_new_session=True)
        children.append(p)
        return p

    try:
        bridge = launch('bridge', [exe,*args], dict(env, **extra))
        until = time.monotonic()+12
        while not (trace/f'pose-P-{bridge.pid}.csv.partial').exists():
            assert bridge.poll() is None and time.monotonic() < until
            time.sleep(.025)
        capture(bridge,folder,'bridge',manifest)
        pub = launch('publisher', [publisher,folder/'emissions.csv'], env)
        time.sleep(.16)
        capture(pub,folder,'publisher',manifest)
        status['publisher'] = pub.wait(timeout=20)
        assert status['publisher'] == 0 and bridge.poll() is None
        bridge.send_signal(signal.SIGINT)
        until = time.monotonic()+15
        while time.monotonic() < until:
            pid,code,ru = os.wait4(bridge.pid,os.WNOHANG)
            if pid:
                bridge.returncode = os.waitstatus_to_exitcode(code)
                status.update(pid=pid, code=bridge.returncode, signal='SIGINT',
                              user=ru.ru_utime, system=ru.ru_stime, peak_kib=ru.ru_maxrss)
                assert bridge.returncode == 0
                break
            time.sleep(.01)
        else:
            raise TimeoutError(label)
        assert not list(folder.rglob('*.partial'))
        assert (folder/'footer').exists() == (mode!='off')
    finally:
        for p in children:
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except sp.TimeoutExpired:
                    p.kill()
                    p.wait()
        write(folder/'exit.json', status)


if sys.argv[3] == 'controls':
    for mode in ('work','runnable','sleep','outside'):
        case(mode,mode)
elif sys.argv[3] == 'measure':
    for pair in range(1,7):
        for mode in (('off','on') if pair%2 else ('on','off')):
            case(f'{pair}-{mode}',mode)
else:
    raise ValueError(sys.argv[3])
