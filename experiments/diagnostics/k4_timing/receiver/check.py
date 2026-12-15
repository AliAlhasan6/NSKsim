"""Audit the controlled traffic, including joins, independently of wall-time ordering."""
import csv
from io import StringIO
import json
from pathlib import Path
from statistics import median
import sys

root = Path(sys.argv[1])
period = 50_000_000
keys = [i*period+j for i in range(1,65) for j in range(6 if i==52 else 1)]
ms = 1_000_000


def ordered(items):
    if len(set(items)) != len(items):
        raise ValueError('duplicate or ambiguous key')
    if set(items) != set(keys):
        raise ValueError('loss or extra key')
    if items != keys:
        raise ValueError('order')


for altered in [keys[1:], keys+[keys[1]], keys[:1]*2+keys[2:], keys[::-1]]:
    try:
        ordered(altered)
    except ValueError as e:
        print('negative control rejected', e)
    else:
        raise AssertionError('bad join accepted')


def read(file):
    return [dict((k, v if k in ('stage','state') else int(v)) for k,v in row.items())
            for row in csv.DictReader(file.open())]


def summary(values):
    seq = sorted(values)
    return [round(x,6) for x in (min(seq),median(seq),seq[int(.99*(len(seq)-1))],max(seq))]


def sched(folder, events, by):
    rows = read(folder/'snapshots.csv')
    for stage in 'RD':
        tid = by[stage][keys[0]]['tid']
        v = [x for x in rows if x['tid']==tid]
        assert v[0]['hi_ns'] < by[stage][keys[0]]['begin_ns']
        assert v[-1]['lo_ns'] > by[stage][keys[-1]]['begin_ns']
        for x,y in zip(v,v[1:]):
            assert x['lo_ns'] <= x['hi_ns'] <= y['lo_ns']
            assert all(x[k]<=y[k] for k in ('on_cpu_ns','runqueue_ns','slices'))
        print('scheduler samples',stage,tid,len(v),'gaps ms',
              summary([(y['lo_ns']-x['lo_ns'])/ms for x,y in zip(v,v[1:])]))
    for e in events:
        k = e['stage']
        if k not in 'ASQWH':
            continue
        lo,hi = e['begin_ns'],e['end_ns']
        # Only count snapshots wholly within the known intervention.
        v = [x for x in rows if x['tid']==e['tid'] and lo<=x['lo_ns']<=x['hi_ns']<=hi]
        if len(v)<2:
            print('insufficient snapshots',k)
            continue
        print(k,'duration ms',(hi-lo)/ms,'thread CPU ms',e['batch_or_cpu_us']/1000,
              'states',sorted(set(x['state'] for x in v)), 'snapshot span/CPU/wait ms',
              [(v[-1][field]-v[0][field])/ms for field in ('lo_ns','on_cpu_ns','runqueue_ns')])
    # A sampled delta is contextual. Cumulative accounting may update late.
    for i in [21,27,41]:
        s = i*period
        r,d = by['R'][s],by['D'][s]
        v = [x for x in rows if x['tid']==d['tid'] and
             r['end_ns']<=x['lo_ns']<=x['hi_ns']<=d['begin_ns']]
        assert len(v)>1
        print('inside R to D',s,'samples',len(v),'span/CPU/runqueue ms',
              [(v[-1][field]-v[0][field])/ms for field in ('lo_ns','on_cpu_ns','runqueue_ns')])
    span = (rows[-1]['hi_ns']-rows[0]['lo_ns'])/1e9
    size = (folder/'snapshots.csv').stat().st_size
    print('snapshot bytes',size,'seconds',span,'projected bytes',round(size*1225.3816/span))
    print('perf bytes',sum(p.stat().st_size for p in folder.glob('perf.data*')))


def audit(label):
    folder = root/label
    info = json.loads((folder/'run.json').read_text())
    enabled = label=='inject' or label.endswith('probe')
    assert any(p.endswith('/libgz-transport13.so.13.6.0') for p in info['mapped'])
    pid,poses,others,cpu,active = map(int,(folder/'sub.log').read_text().splitlines()[-1].split())
    assert (pid,poses,others)==(info['sub'][0],69,2880)
    events = read(folder/'pub.csv') + read(folder/'sub.csv')
    by = {}
    for k in ('ERDB' if enabled else 'EB'):
        v = [e for e in events if e['stage']==k and e['stamp_ns']!=0]
        ordered([e['stamp_ns'] for e in v])
        assert all(x['begin_ns']<=y['begin_ns'] for x,y in zip(v,v[1:]))
        assert len(set(e['tid'] for e in v))==1
        by[k] = {e['stamp_ns']:e for e in v}
    if enabled:
        io,rx,cb = [by[k][keys[0]]['tid'] for k in 'RDB']
        assert io!=rx==cb and info['threads'][str(io)]=='ZMQbg/IO/0'
        assert str(rx) in info['threads']
        warm = {e['stage']:e for e in events if not e['stamp_ns'] and e['stage'] in 'RD'}
        assert set(warm)=={'R','D'}
        # Python monotonic and both instrumented threads should agree on the
        # ordering of the first observation, identity snapshot and test stream.
        for k in 'RD':
            first = min(e['begin_ns'] for e in events if e['stage']==k and e['stamp_ns']==0)
            assert first <= info['warm_seen_ns'] < by[k][keys[0]]['begin_ns']
    delays = {e['stage']:e for e in events if e['stage'] in 'ASQWH'}
    assert set(delays)==set('ASQWH' if label=='inject' else 'SW')
    rows = []
    for key in keys:
        e,b = [by[k][key]['begin_ns'] for k in 'EB']
        assert e<=b
        row = dict(stamp_ns=key,E=e,B=b,EB_ms=(b-e)/ms)
        if enabled:
            r = by['R'][key]
            l,h,d = r['begin_ns'],r['end_ns'],by['D'][key]['begin_ns']
            assert e<=l<=h and l<=d<=b
            row.update(R_lo=l,R_hi=h,D=d,flush_id=r['batch_or_cpu_us'],
                       ER_max_ms=(h-e)/ms,RD_min_ms=max(0,d-h)/ms,DB_ms=(b-d)/ms)
        rows.append(row)
    if enabled:
        # Sleep and CPU work are always on the same thread that calls B.
        for kind,index in [('S',21),('W',41)]+([('Q',27)] if label=='inject' else []):
            ev = delays[kind]
            r = rows[index-1]
            assert ev['tid']==rx and ev['begin_ns']<r['R_lo']<=r['R_hi']<ev['end_ns']<r['D']
    if label=='inject':
        a,h = delays['A'],delays['H']
        assert a['tid']==io and rows[9]['E']<=a['begin_ns']<a['end_ns']<=rows[9]['R_lo']
        assert h['tid']==rx and rows[31]['D']<=h['begin_ns']<h['end_ns']<=rows[31]['B']
        with StringIO(newline='') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
            out = root/'joined.csv'
            payload = f.getvalue().encode()
            if out.exists():
                assert out.read_bytes()==payload
            else:
                out.write_bytes(payload)
        print('delayed keys and burst',[(r['stamp_ns'],r['flush_id'],r['ER_max_ms'],
              r['RD_min_ms'],r['DB_ms']) for r in rows if r['EB_ms']>15 or 52*period<=r['stamp_ns']<53*period])
        print('flush width ns',summary([r['R_hi']-r['R_lo'] for r in rows]),
              'overlaps',sum(r['R_hi']>=r['D'] for r in rows))
        sched(folder,events,by)
    # Exclude artificial delays and their drain periods from matched latency stats.
    regular = [r['EB_ms'] for r in rows if r['stamp_ns']//period in
               (*range(1,20), *range(26,40), *range(45,52), *range(54,65))]
    if label=='inject':
        regular = [r['EB_ms'] for r in rows[:8]]
        print('first eight ordinary E-B ms',summary(regular))
        print('queued span B ms',(rows[23]['B']-rows[20]['B'])/ms)
    trace = (folder/'sub.csv').read_bytes().splitlines(keepends=True)
    rd = [s for s in trace if s.startswith((b'R,',b'D,')) and s.split(b',')[1]!=b'0']
    assert len(rd)==(138 if enabled else 0)
    return dict(active_ms=active/ms, cpu_ms=cpu/ms, ordinary=regular, rd_bytes=sum(map(len,rd)),
                sub_bytes=sum(map(len,trace)), pub_bytes=(folder/'pub.csv').stat().st_size)


print('min median nearest-lower p99 max')
results = {k:audit(k) for k in ['inject','stock']+[f'{i}-{exe}' for i in range(6) for exe in ('base','probe')]}
for k,v in results.items():
    print(k,v['active_ms'],v['cpu_ms'],summary(v['ordinary']),v['rd_bytes'],v['sub_bytes'],v['pub_bytes'])
for exe in ('base','probe'):
    cases = [v for k,v in results.items() if k.endswith(exe)]
    print(exe,'ordinary EB ms',summary([x for v in cases for x in v['ordinary']]),
          'active ms',summary([v['active_ms'] for v in cases]))
deltas = [results[f'{i}-probe']['active_ms']-results[f'{i}-base']['active_ms'] for i in range(6)]
print('paired active CPU deltas ms',deltas, 'median',median(deltas))
print('R+D CSV bytes per pose',sum(results[f'{i}-probe']['rd_bytes'] for i in range(6))/(69*6))
print('PASS',len(results),'runs',len(results)*69,'poses',len(results)*2880,'competing callbacks')
