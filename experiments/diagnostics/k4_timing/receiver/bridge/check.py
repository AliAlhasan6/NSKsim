"""Cross-check retained live identities, direct supervision and all expected stamps."""
import csv
import json
from pathlib import Path
import re
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from verify import read_writer

root = Path(sys.argv[1])
build = (root.parent/'build').resolve()
identities = json.loads((build/'identities.json').read_text())
output = Path(sys.argv[2])
output.mkdir()
logs = Path('experiments/logs/b3test')
saved = json.loads((logs/'b3test_room74_k4_timing_02_evidence/processes.json').read_text())
topics, = [p['argv'][1:] for p in saved['processes'] if p['pid'] in saved['roles']['pose_bridge']]
diag = json.loads((logs/'room74_k4_timing_b2d77ba/build/diagnostic.json').read_text())
keys = sorted([10**9+i*50000000 for i in range(100)]+[4000000000+i for i in range(1,8)])


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def ordered(actual, expected):
    require(len(set(actual))==len(actual),'duplicate or ambiguous stamp')
    require(set(actual)==set(expected),'missing or unexpected stamp')
    require(actual==expected,'reordered stamps')


def files(names, expected):
    require(not any(n.endswith('.partial') for n in names),'partial trace')
    require(set(names)==expected,'missing or extra trace')


def footer(record, count, pid, other):
    require(record==['F',str(count),'0',str(other),str(pid),'0'],'incomplete footer, loss or count mismatch')


def controls():
    for method, args in [(ordered,(keys[1:],keys)),(ordered,(keys+[keys[-1]],keys)),
                         (ordered,(keys[:1]*2+keys[2:],keys)),(ordered,(keys[::-1],keys)),
                         (ordered,(keys+[1500000101],keys)),(files,(['B.partial'],{'B'})),
                         (files,(['B'],{'B','D'})),(footer,(['F','1','1','0','1','0'],1,1,0))]:
        try:
            method(*args)
        except ValueError as e:
            print('negative control rejected',e)
        else:
            raise RuntimeError('invalid evidence accepted')


def csvfile(name,rows):
    with (output/name).open('w',newline='') as f:
        writer=csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def stats(v):
    return [round(float(x),6) for x in np.percentile(v,[50,99,100])]


def bindings(folder, pid, exe, stock):
    raw=(folder/f'bindings.{pid}').read_text(errors='replace')
    refs=re.findall(r"binding file (\S+/libgz-transport13\.so\.13) \[0\] to (\S+) \[0\]: normal symbol .(zmq_\w+)'",raw)
    require({'zmq_ctx_new','zmq_poll','zmq_socket','zmq_msg_recv'}<={k for _,_,k in refs},'incomplete loader evidence')
    target=Path('/usr/lib/x86_64-linux-gnu/libzmq.so.5.2.5') if stock else Path(exe)
    require(all(Path(provider).resolve()==target for _,provider,_ in refs),'mixed binding targets')
    (output/(folder.name+'.bindings')).write_text(''.join(f'{lib} {k} {provider}\n' for lib,provider,k in refs))


def identity(record, executable):
    names = {executable, 'libgz-transport13', 'libgz-msgs10', 'libzmq'}
    require(set(record['objects']) == names, 'incomplete object list')
    for name,obj in record['objects'].items():
        expected = identities[obj['path']]
        require(Path(obj['path']).name.split('.so')[0] == name and
                all(obj[k] == v for k,v in expected.items()), 'mapped identity mismatch')
    require(record['objects'][executable]['path'] == record['argv'][0], 'mapped executable mismatch')


def audit(label):
    folder=root/label
    trace=folder/'traces'
    early=label=='early'
    enabled=label in ('early','inject') or label.endswith('probe')
    expected=[] if early else keys
    load=lambda name:json.loads((folder/(name+'.json')).read_text())
    spec,bridge,status,stop=map(load,['spec','bridge','exit','shutdown'])
    pid=bridge['pid']
    exe=bridge['argv'][0]
    variant = 'probe' if enabled else 'base'
    prefix = Path('/opt/ros/jazzy') if label=='stock' else build/variant
    require(Path(spec['install'])==prefix, 'wrong case variant')
    identity(bridge, 'parameter_bridge')
    require(bridge['argv'][1:]==spec['topics']==topics and len(topics)==26,'topic mismatch')
    require(bridge['parent']==status['leader'] and status['pid']==pid and status['code']==0,'child status')
    require(stop['launch']=={'code':0,'signals':['SIGINT']},'leader escalation')
    require(bridge['overlay']=={k:diag[k] for k in ('bridge','probe')},'overlay identity')
    require(Path(exe)==Path(spec['install'])/'lib/ros_gz_bridge/parameter_bridge','exec prefix')
    log=(folder/'launch.log').read_text()
    require(log.count('process started with pid')==1 and f'process started with pid [{pid}]' in log
            and log.count(f'process has finished cleanly [pid {pid}]')==1 and
            "sending signal 'SIGINT'" in log and "sending signal 'SIGTERM'" not in log and
            "sending signal 'SIGKILL'" not in log,'launch records')
    debug = label in ('stock','archive','inject')
    require(('LD_DEBUG' in spec['child'])==debug, 'unexpected debug setting')
    require(('K4_TEST_INJECT' in spec['child'])==(label=='inject'), 'unexpected injection setting')
    if debug:
        bindings(folder,pid,exe,label=='stock')
    if not early:
        identity(load('publisher'), 'publisher')
        require(stop['publisher']=={'code':0,'signals':[]},'publisher status')
        require(log.count('Creating GZ->ROS Bridge:')==26,'incomplete ROS setup')
    names={f'pose-{k}-{pid}.csv' for k in 'BP'}
    name=f'receiver-{pid}.csv'
    files([p.name for p in trace.iterdir()],names|({name} if enabled else set()))
    data={}
    for k in 'BP':
        w=read_writer(trace/f'pose-{k}-{pid}.csv',trace.name)
        require(not w.dropped and not w.cal_dropped and not w.cal.steps and len(w.cal.pairs)>=2,'bad writer')
        ordered([s for _,s,t in w.events],expected)
        data[k]={s:t for _,s,t in w.events}
    if not early:
        emissions=list(csv.DictReader((folder/'emissions.csv').open()))
        ordered([int(r['stamp_ns']) for r in emissions],expected)
        data['E']={int(r['stamp_ns']):int(r['E']) for r in emissions}
    extra=0
    if enabled:
        raw=(trace/name).read_bytes().splitlines(keepends=True)
        records=list(csv.reader(s.decode() for s in raw))
        require(records[0]==['stage','stamp_ns','lo_ns','hi_ns','tid','batch'],'bad header')
        footer(records[-1],len(records)-2,pid,0 if early else 5276)
        body=records[1:-1]
        require(all(r[0] in ('R','D','S','A') for r in body),'unknown event')
        require([r[0] for r in body if r[0] in ('A','S')]==(['A','S'] if label=='inject' else []),'control error')
        extra=sum(len(s) for s in raw if s[:2] in (b'R,',b'D,'))
        for k in 'RD':
            events=[list(map(int,r[1:])) for r in body if r[0]==k]
            ordered([s for s,*_ in events],expected)
            require(all(x[1]<=y[1] for x,y in zip(events,events[1:])),'clock reversed')
            if events:
                tid, = {v[3] for v in events}
                require((bridge['threads'][str(tid)]=='ZMQbg/IO/0')==(k=='R'),'wrong owner')
                if k=='R':
                    batches = {}
                    for _,lo,hi,_,seq in events:
                        require(seq in (len(batches),len(batches)+1) and seq>0 and
                                batches.setdefault(seq,(lo,hi))==(lo,hi),'inconsistent flush')
            data[k]={s:(l,h,t,b) for s,l,h,t,b in events}
    rows=[]
    previous=0
    for s in expected:
        e,b,p=[data[k][s] for k in 'EBP']
        require(e<=b<=p,'E/B/P order')
        r=dict(case=label,stamp_ns=s,E=e,B=b,P=p,EB_ms=(b-e)/1e6)
        if enabled:
            lo,hi,io,batch=data['R'][s]
            d,d2,rx,_=data['D'][s]
            require(e<=lo<=hi and lo<=d==d2<=b and previous<=d and io!=rx,'receiver order')
            previous=p
            # A concurrent reader can finish inside the bracket. Retain the
            # raw upper endpoint but use D as a causal bound on visibility.
            r.update(R_lo=lo,R_hi=hi,D=d,batch=batch,ER_lo=(lo-e)/1e6,ER_hi=(min(hi,d)-e)/1e6,
                     RD_lo=max(0,d-hi)/1e6,RD_hi=(d-lo)/1e6,DB_ms=(b-d)/1e6)
        rows.append(r)
    if label=='inject':
        controls={r[0]:list(map(int,r[1:])) for r in body if r[0] in ('A','S')}
        a,srv=controls['A'],controls['S']
        require(a[0]==rows[20]['stamp_ns'] and rows[20]['E']<=a[1]<=a[2]<=rows[20]['R_lo']
                and a[3]==io and a[2]-a[1]>=35000000,'A injection')
        require(srv[0]==rows[40]['stamp_ns'] and srv[3]==rx and srv[2]-srv[1]>=165000000 and
                all(srv[1]<=r['R_lo']<=r['R_hi']<=srv[2]<=r['D'] for r in rows[41:44]),'S injection')
        shared=[r for r in rows if 4000000000<=r['stamp_ns']<=4000000007]
        require(len(set((r['batch'],r['R_lo'],r['R_hi']) for r in shared))<8,'no shared flush')
        print('injections',controls,'shared batches',[r['batch'] for r in shared])
        print('timelines',rows[20],rows[40],rows[41])
    if rows:
        csvfile(label+'.csv',rows)
    rec=dict(case=label,pid=pid,leader=bridge['parent'],exit=status['code'],
             cpu_ms=(status['user']+status['system'])*1000,user_s=status['user'],system_s=status['system'],
             count=len(rows),RD_payload=extra,receiver_bytes=(trace/name).stat().st_size if enabled else 0,
             BP_bytes=sum((trace/n).stat().st_size for n in names))
    print(label,pid,'CPU ms',round(rec['cpu_ms'],3),'E-B ms',stats([r['EB_ms'] for r in rows]) if rows else '-',
          'receiver bytes',rec['receiver_bytes'])
    return rec,rows


controls()
if '--smoke' in sys.argv:
    audit('inject')
    sys.exit(0)
cases=['inject','early','stock','archive']+[f'{i}-{v}' for i in range(6) for v in ('base','probe')]
results={k:audit(k) for k in cases}
csvfile('cases.csv',[x[0] for x in results.values()])
for v in ('base','probe'):
    pairs=[results[k] for k in cases if k.endswith(v)]
    allrows=[r for _,rows in pairs for r in rows]
    print(v,'CPU ms',stats([rec['cpu_ms'] for rec,_ in pairs]))
    for kind,subset in [('ordinary',[r for r in allrows if not 4000000000<=r['stamp_ns']<=4000000007]),
                        ('burst',[r for r in allrows if 4000000000<=r['stamp_ns']<=4000000007]),('all',allrows)]:
        print(kind,len(subset),'EB ms p50 p99 max',stats([r['EB_ms'] for r in subset]))
    if v=='probe':
        print('D to B ms',stats([r['DB_ms'] for r in allrows]),'R width ns',stats([r['R_hi']-r['R_lo'] for r in allrows]))
        print('receiver bytes/pose',sum(x[0]['RD_payload'] for x in pairs)/len(allrows))
        print('overlapping R and D',sum(r['R_hi']>=r['D'] for r in allrows))
deltas=[results[f'{i}-probe'][0]['cpu_ms']-results[f'{i}-base'][0]['cpu_ms'] for i in range(6)]
print('paired CPU delta ms',deltas,'median',np.median(deltas))
print('PASS',len(cases),'direct bridge exits',sum(len(rows) for _,rows in results.values()),'K4 poses')
