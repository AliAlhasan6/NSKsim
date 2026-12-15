"""Loopback only. One publisher per unique partition and subscriber lifetime."""
from pathlib import Path
import csv
import json
import os
import resource
import shutil
import subprocess as sp
import sys
import time
import uuid

clock = time.monotonic_ns
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
build, dest = map(Path, sys.argv[1:3])
dest.mkdir()
assert shutil.disk_usage(dest).free > 10_050_000_000


def scheduler(folder, task, tids):
    logs = []
    for path in ['/proc/sys/kernel/perf_event_paranoid', '/proc/sys/kernel/sched_schedstats',
                 '/sys/kernel/tracing/events/sched/sched_switch/id',
                 '/sys/kernel/tracing/events/sched/sched_wakeup/id',
                 '/sys/kernel/debug/tracing/events/sched/sched_switch/id']:
        try:
            value = Path(path).read_text().strip()
        except OSError as e:
            value = str(e)
        logs.append([path, value])
    ids = ','.join(map(str, tids))
    for args in [['record', '--clockid', 'mono', '-e', 'sched:sched_switch',
                  '-e', 'sched:sched_wakeup', '-o', str(folder/'perf.data')],
                 ['stat', '-e', 'task-clock,context-switches']]:
        cmd = ['perf', *args, '-t', ids, '--', 'sleep', '0.1']
        run = sp.run(cmd, stdout=sp.PIPE, stderr=sp.STDOUT, text=True, timeout=3)
        logs.append([cmd, run.returncode, run.stdout])
    (folder/'perf.json').write_text(json.dumps(logs, indent=2))
    # These are cumulative snapshots, never pretend they are scheduler events.
    with (folder/'snapshots.csv').open('w') as f:
        out = csv.writer(f)
        out.writerow(['lo_ns','hi_ns','tid','on_cpu_ns','runqueue_ns','slices','state'])
        while True:
            for tid in tids:
                path = task/str(tid)
                try:
                    lo = clock()
                    counters = (path/'schedstat').read_text().split()
                    state = (path/'stat').read_text().rsplit(')', 1)[1].split()[0]
                    out.writerow([lo, clock(), tid, *counters, state])
                except ProcessLookupError:
                    return
                except FileNotFoundError:
                    return
            time.sleep(.002)


def run(label, binary):
    print(label, flush=True)
    folder = dest/label
    folder.mkdir()
    env = {k:v for k,v in os.environ.items() if not k.startswith(('GZ_', 'IGN_', 'LD_PRELOAD'))}
    msg = 31000 + os.getpid() % 12000
    env.update(GZ_IP='127.0.0.1', GZ_PARTITION='k4'+uuid.uuid4().hex,
               GZ_DISCOVERY_MSG_PORT=str(msg), GZ_DISCOVERY_SRV_PORT=str(msg+1))
    mode = 'inject' if label=='inject' else 'normal'
    info = {k:v for k,v in env.items() if k.startswith('GZ_')}
    children = {}
    try:
        for role, exe, arg in [('sub',binary,mode), ('pub','stock','pub')]:
            with (folder/(role+'.log')).open('wb') as f:
                cmd = [str(build/exe),arg,str(folder/(role+'.csv'))]
                p = sp.Popen(cmd,env=env,stdout=f,stderr=sp.STDOUT)
                children[role] = p
                info[role] = [p.pid,cmd]
        pid = children['sub'].pid
        root = Path('/proc')/str(pid)
        task = root/'task'
        deadline = clock()+9_000_000_000
        while clock()<deadline:
            warm = (folder/'sub.log').read_text().splitlines()
            if any(line.startswith(('D ','B ')) for line in warm):
                break
            if children['sub'].poll() is not None:
                raise RuntimeError(warm)
            time.sleep(.01)
        info['warm_seen_ns'] = clock()
        info['threads'] = {t.name:(t/'comm').read_text().strip() for t in task.iterdir()}
        info['mapped'] = sorted({s.split()[-1] for s in (root/'maps').read_text().splitlines()
                                 if any(k in s for k in ('gz-transport13','libzmq','libgz-msgs10'))})
        info['status'] = [s for s in (root/'status').read_text().splitlines()
                          if s.startswith(('CapEff:', 'Seccomp:', 'Uid:'))]
        if mode=='inject':
            tids = {s.split()[0]:int(s.split()[1]) for s in warm if s.startswith(('R ', 'D '))}
            scheduler(folder,task,[tids['R'],tids['D']])
        for p in children.values():
            assert p.wait(timeout=16)==0, (label,p.pid,p.returncode)
    finally:
        (folder/'run.json').write_text(json.dumps(info,indent=2))
        for p in children.values():
            if p.poll() is None:
                p.terminate()
                p.wait(timeout=3)


run('inject','probe')
run('stock','stock')
for i in range(6):
    for exe in (['base','probe'] if i%2==0 else ['probe','base']):
        run(f'{i}-{exe}',exe)
