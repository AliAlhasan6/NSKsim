"""Isolated synthetic traffic. Run in a freshly sourced Jazzy shell at the repository root."""
import json
import os
from pathlib import Path
import re
import resource
import shutil
import signal
import subprocess as sp
import sys
import time
import uuid

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
here = Path(__file__).resolve().parent
diag = here.parents[1]
sys.path.insert(0,str(diag))
import objects

logs = Path('experiments/logs/b3test')
original = logs/'b3test_room74_k4_timing_02_evidence'
overlay = (logs/'room74_k4_timing_b2d77ba/build').resolve()
build, out = [Path(p).resolve() for p in sys.argv[1:3]]
out.mkdir()
identities = json.loads((build/'identities.json').read_text())
saved = json.loads((original/'processes.json').read_text())
pid, = saved['roles']['pose_bridge']
topics, = [p['argv'][1:] for p in saved['processes'] if p['pid']==pid]
assert len(topics)==26 and all(t.startswith('/') and '@' in t for t in topics)


def write(path, obj):
    path.write_text(json.dumps(obj,indent=2)+'\n')


def check_maps(folder, pid, leader, exe, publisher=False):
    proc = Path('/proc')/str(pid)
    raw = (proc/'maps').read_text()
    parent = int((proc/'stat').read_text().rsplit(')',1)[1].split()[1])
    argv = (proc/'cmdline').read_bytes().decode().strip('\0').split('\0')
    files = [exe]+[Path(k) for k in identities if Path(k).name.startswith(
                  ('libgz-transport','libgz-msgs','libzmq'))]
    paths = {}
    for f in files:
        stem = f.name.split('.so')[0]
        matches = {tuple(line.split(maxsplit=5)[3:]) for line in raw.splitlines()
                   if len(line.split(maxsplit=5))==6 and
                   Path(line.split(maxsplit=5)[5]).name.split('.so')[0]==stem}
        st = f.stat()
        assert len(matches)==1, (f,matches)
        (dev,ino,path), = matches
        assert path==str(f) and int(ino)==st.st_ino
        assert tuple(int(s,16) for s in dev.split(':'))==(os.major(st.st_dev),os.minor(st.st_dev))
        actual = objects.identity(f)
        assert actual==identities[str(f)]
        paths[stem] = dict(**actual,dev=dev,inode=ino)
    assert (proc/'exe').resolve()==exe and parent==leader
    extra = {}
    if publisher:
        assert 'libk4_timing.so' not in raw and 'libros_gz_bridge.so' not in raw
    else:
        assert argv[1:]==topics
        extra = objects.mapped(pid,'bridge',json.loads((overlay/'diagnostic.json').read_text()))
    tag = 'publisher' if publisher else 'bridge'
    (folder/(tag+'.maps')).write_text(raw)
    write(folder/(tag+'.json'),dict(pid=pid,parent=parent,argv=argv,objects=paths,overlay=extra,
          threads={t.name:(t/'comm').read_text().strip() for t in (proc/'task').iterdir()}))


def stop(p):
    sent = []
    for sig, grace in [(signal.SIGINT,60),(signal.SIGTERM,30),(signal.SIGKILL,5)]:
        if p.poll() is not None:
            break
        p.send_signal(sig)
        sent.append(sig.name)
        try:
            p.wait(timeout=grace)
        except sp.TimeoutExpired:
            pass
    return dict(signals=sent,code=p.poll())


def case(label, variant, debug=False):
    print(label,flush=True)
    if shutil.disk_usage(out).free<=10_300_000_000:
        raise RuntimeError('insufficient SSD reserve')
    folder = out/label
    folder.mkdir()
    trace = folder/'traces'
    trace.mkdir()
    install = Path('/opt/ros/jazzy') if variant=='stock' else build/variant
    exe = install/'lib/ros_gz_bridge/parameter_bridge'
    env = {k:v for k,v in os.environ.items() if not k.startswith(
           ('GZ_', 'IGN_', 'K4_', 'LD_PRELOAD','LD_DEBUG','ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'))}
    port = 31000+os.getpid()%12000
    isolation = dict(GZ_PARTITION='k4'+uuid.uuid4().hex,GZ_IP='127.0.0.1',
                     GZ_DISCOVERY_MSG_PORT=str(port),GZ_DISCOVERY_SRV_PORT=str(port+1),
                     ROS_DOMAIN_ID=str(60+os.getpid()%30),ROS_AUTOMATIC_DISCOVERY_RANGE='OFF',
                     ROS_LOG_DIR=str(folder/'roslogs'),ROS_HOME=str(folder/'ros'))
    env.update(isolation,BRIDGE_CASE=str(folder))
    child = dict(K4_TRACE_DIR=str(trace),LD_LIBRARY_PATH=str(overlay/'overlay')+':'+env['LD_LIBRARY_PATH'])
    if debug:
        child.update(LD_DEBUG='bindings',LD_DEBUG_OUTPUT=str(folder/'bindings'))
    if label=='inject':
        child.update(K4_TEST_INJECT='1')
    write(folder/'spec.json',dict(install=str(install),prefix=str(diag/'exec_pose.sh'),
          topics=topics,child=child,env=isolation))
    log = folder/'launch.log'
    with log.open('wb') as f:
        leader = sp.Popen(['ros2','launch',str(here/'bridge.launch.py'),'--noninteractive'],
                          env=env,stdout=f,stderr=sp.STDOUT,start_new_session=True)
    pub = None
    status = {}
    try:
        until = time.monotonic()+15
        while time.monotonic()<until:
            match = re.search(r'process started with pid \[(\d+)\]',log.read_text(errors='replace'))
            if match and (trace/f'pose-P-{match[1]}.csv.partial').exists():
                break
            if leader.poll() is not None:
                raise RuntimeError(log)
            time.sleep(.025)
        else:
            raise TimeoutError(log)
        bridge = int(match[1])
        check_maps(folder,bridge,leader.pid,exe)
        if label!='early':
            with (folder/'publisher.log').open('wb') as f:
                pub = sp.Popen([build/'publisher',folder/'emissions.csv'],env=env,
                               stdout=f,stderr=sp.STDOUT,start_new_session=True)
            time.sleep(.16)
            check_maps(folder,pub.pid,os.getpid(),build/'publisher',True)
            if pub.wait(timeout=20)!=0:
                raise RuntimeError(folder/'publisher.log')
        assert leader.poll() is None
    finally:
        if pub:
            status['publisher'] = stop(pub)
        status['launch'] = stop(leader)
        write(folder/'shutdown.json',status)
    assert status['launch']==dict(signals=['SIGINT'],code=0)
    exit_info=json.loads((folder/'exit.json').read_text())
    assert exit_info['leader']==leader.pid and exit_info['pid']==bridge and exit_info['code']==0
    assert not list(trace.glob('*.partial'))
    assert len(list(trace.glob('*.csv')))==(3 if variant=='probe' else 2)


case('inject','probe',True)
if '--smoke' not in sys.argv:
    case('early','probe')
    case('stock','stock',True)
    case('archive','base',True)
    for i in range(6):
        for variant in (['base','probe'] if i%2==0 else ['probe','base']):
            case(f'{i}-{variant}',variant)
