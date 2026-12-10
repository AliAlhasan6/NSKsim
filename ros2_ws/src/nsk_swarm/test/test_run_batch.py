"""Exercise the batch CLI in a temporary repository with a controlled run_one.py child."""
import fcntl
import json
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT/'experiments/corpus'))
import run_batch as batch
import run_one as one

# The child publishes the prepared journal and index row in the same order as
# run_one. It can also die, disagree with its journal, or interrupt its parent.
CHILD = """
import csv, json, os, signal, sys, time
from pathlib import Path
with Path('calls').open('a') as f:
    print(json.dumps([os.getcwd(), sys.argv]), file=f)
run = f'b3_{Path(sys.argv[2]).stem}_a{sys.argv[6]}_k{sys.argv[4]}'
reply = json.loads((Path('answers')/run).read_text())
folder = Path('experiments/logs/b3')
if reply.get('hold'):
    Path('child-ready').touch()
    deadline = time.monotonic() + 15
    while not Path('release').exists() and time.monotonic() < deadline:
        time.sleep(.02)
if reply.get('interrupt'):
    def stopped(sig, frame):
        Path('child-stopped').write_text(str(sig))
        sys.exit(130)
    signal.signal(signal.SIGTERM, stopped)
    os.kill(os.getppid(), signal.SIGTERM)
    signal.pause()
if reply['publish']:
    journal = folder/(run+'_record.json')
    with journal.open('x') as f:
        json.dump(reply['record'], f)
    path = folder/'runs.tsv'
    new = not path.exists()
    with path.open('a', newline='') as f:
        writer = csv.DictWriter(f, list(reply['row']), delimiter='\\t', lineterminator='\\n')
        if new:
            writer.writeheader()
        writer.writerow(reply['row'])
    if reply['record']['status'] == 'complete':
        (Path('answers')/(run+'_graphs')).rename(folder/(run+'_graphs'))
sys.exit(reply['rc'])
"""


class Rig:
    def __init__(self, root):
        self.root = root
        self.folder = root/'experiments/logs/b3'
        self.folder.mkdir(parents=True)
        child = root/'experiments/corpus/run_one.py'
        child.parent.mkdir()
        child.write_text(CHILD)
        (root/'answers').mkdir()
        (root/'calls').touch()

    def reply(self, room, robot, number=1, *, stage=None, code=1):
        a = batch.Attempt(room, robot, number)
        record = one.Attempt(self.root/a.world, robot, number, self.root,
                             SimpleNamespace(token='fixture', signals=[])).record
        for key, verdict in record['stages'].items():
            verdict.update(status='passed', exit=0, wall_s=1.)
            if key == stage:
                verdict.update(status='failed' if code != 130 else 'interrupted', exit=code)
                break
        refs = [f'b3_room_knowledge_a1_k{k}' for k in range(robot if room == 'knowledge' else 2)]
        record.update(draws=[dict(agent=k, dataset_index=7*k, nodes=10+k) for k in range(5)],
                      seed_references=refs, truth_sha256='fixture truth', failed_stage=stage,
                      status='failed' if stage else 'complete', exit_code=code if stage else 0)
        if code == 130:
            record['status'] = 'interrupted'
        if stage in ('strip', 'extfix'):
            record['tool_exits'] = {'build': code}
        if stage is None:
            for cut in (60, 120, 240, 1200):
                stem = f'{a.run}_cut{cut}_gated_extfix_robot{robot}'
                record['graphs'].append(dict(map=stem, edges=f'edges/{stem}.json', sha256=one.digest(stem.encode())))
            record['graph_record'] = str(self.folder/(a.run + '_graphs')/'graphs.json')
        return record

    def prepare(self, record, **changes):
        answer = dict(record=record, row=one.index_row(record), publish=True, rc=record['exit_code'])
        answer.update(changes)
        (self.root/'answers'/record['run']).write_text(json.dumps(answer))
        self.graph_files(self.root/'answers', record)

    def graph_files(self, folder, record):
        if record['status'] == 'complete':
            out = folder/(record['run'] + '_graphs')
            (out/'edges').mkdir(parents=True)
            for item in record['graphs']:
                (out/item['edges']).write_bytes(item['map'].encode())
            (out/'graphs.json').write_text(json.dumps(dict(run=record['run'], graphs=record['graphs'])))

    def prior(self, record):
        path = self.folder/record['record']
        path.write_text(json.dumps(record))
        one.index_records(self.folder, [record])
        self.graph_files(self.folder, record)
        return path

    def references(self):
        return [self.prior(self.reply('knowledge', k)) for k in (0, 1)]

    def invoke(self, phase):
        return batch.main(['--phase', phase], root=self.root)

    def calls(self):
        return [json.loads(line) for line in (self.root/'calls').read_text().splitlines()]

    def call(self, room, k, number=1):
        return [str(self.root), ['experiments/corpus/run_one.py', '--world-path', f'worlds/gen/room_{room}.sdf',
                                '--robot', str(k), '--attempt', str(number)]]


@pytest.fixture
def rig(tmp_path):
    return Rig(tmp_path)


def last(capsys):
    return json.loads(capsys.readouterr().out.splitlines()[-1])


def test_phase_required(rig):
    with pytest.raises(SystemExit) as exc:
        batch.main([], root=rig.root)
    assert exc.value.code == 2 and not rig.calls()


def test_order_boundary_and_restart(rig, capsys):
    shake = [('knowledge', k) for k in (0, 1)]
    trial = [(room, k) for room in ('74', '105', '842') for k in range(5)]
    for room, k in shake + trial:
        rig.prepare(rig.reply(room, k))
    assert rig.invoke('shakedown') == 0
    assert rig.calls() == [rig.call(*pair) for pair in shake]
    assert len(last(capsys)['runs']) == 2
    assert rig.invoke('shakedown') == 0
    before = {p: p.read_bytes() for p in rig.folder.rglob('*.json')}
    index = (rig.folder/'runs.tsv').read_bytes()
    assert rig.invoke('trial') == 0
    assert len(last(capsys)['runs']) == 15
    assert rig.invoke('trial') == 0
    assert rig.calls() == [rig.call(*pair) for pair in shake + trial]
    assert all(p.read_bytes() == b for p, b in before.items())
    assert (rig.folder/'runs.tsv').read_bytes().startswith(index)


@pytest.mark.parametrize('bad', ['missing K0', 'missing K1', 'references', 'different draw',
                                 'absent draws', 'bad agent', 'bool index', 'bad JSON'])
def test_seed_admission(rig, bad, capsys):
    first, second = [rig.reply('knowledge', k) for k in (0, 1)]
    if bad == 'references':
        second['seed_references'] = []
    elif bad == 'different draw':
        second['draws'][3]['nodes'] += 1
    elif bad == 'absent draws':
        second['draws'] = None
    elif bad == 'bad agent':
        second['draws'][0]['agent'] = 1
    elif bad == 'bool index':
        second['draws'][1]['dataset_index'] = True
    if bad != 'missing K0':
        rig.prior(first)
    if bad != 'missing K1':
        rig.prior(second)
    if bad == 'bad JSON':
        (rig.folder/second['record']).write_text('{')
    assert rig.invoke('trial') == 2 and not rig.calls()
    rec = first if bad == 'missing K0' else second
    assert last(capsys)['evidence'] == str(rig.folder/rec['record'])


def test_failed_shakedown_stops(rig):
    rig.prepare(rig.reply('knowledge', 0, stage='bag'))
    for _ in range(2):
        assert rig.invoke('shakedown') == 2
    assert rig.calls() == [rig.call('knowledge', 0)]


@pytest.mark.parametrize('restart', [True, False])
def test_retry_keeps_first_and_finishes(rig, restart):
    rig.references()
    failed = rig.reply('74', 0, stage='bag')
    for room in ('74', '105', '842'):
        for k in range(5):
            n = 2 if (room, k) == ('74', 0) else 1
            rig.prepare(rig.reply(room, k, n))
    if restart:
        rig.prior(failed)
    else:
        rig.prepare(failed)
    assert rig.invoke('trial') == 0
    assert rig.calls() == ([] if restart else [rig.call('74', 0)]) + [
        rig.call(r, k, 2 if (r, k) == ('74', 0) else 1) for r in ('74', '105', '842') for k in range(5)]
    assert json.loads((rig.folder/failed['record']).read_bytes()) == failed


@pytest.mark.parametrize('stage,measurement,referral', [
    ('coverage', 'shortfall', True), ('coverage', 'wrong replay', False),
    ('coverage', 'bad counts', False), ('coverage', None, False), ('health', None, False)])
def test_twice_failed_pause_survives_restart(rig, capsys, stage, measurement, referral):
    rig.references()
    first = rig.reply('74', 0, stage='bag')
    second = rig.reply('74', 0, 2, stage=stage)
    if measurement:
        second['stages']['coverage']['reason'] = 'cut1200 coverage below 99 percent'
        second['coverage'] = dict(robot=0, replay=second['run'] + '_cut1200_gated_extfix',
                                  inputs={'truth': {'sha256': second['truth_sha256']}},
                                  reachable=100, free=98, occupied=1, unknown=0, off_map=1, coverage=.98)
        if measurement == 'wrong replay':
            second['coverage']['replay'] = first['run'] + '_cut1200_gated_extfix'
        if measurement == 'bad counts':
            second['coverage']['free'] = 0
    rig.prepare(first)
    rig.prepare(second)
    for _ in range(2):
        assert rig.invoke('trial') == 2
        event = last(capsys)
        assert event['evidence'] == str(rig.folder/second['record'])
        assert 'chat ruling' in event['reason']
        assert ('step 0' in event['reason']) is referral
    assert rig.calls() == [rig.call('74', 0), rig.call('74', 0, 2)]


@pytest.mark.parametrize('code', [3, 4, 130])
def test_immediate_special_pause(rig, code, capsys):
    rig.references()
    failed = rig.reply('74', 0, stage='extfix', code=code)
    rig.prepare(failed)
    for _ in range(2):
        assert rig.invoke('trial') == (130 if code == 130 else 2)
        assert last(capsys)['evidence'] == str(rig.folder/failed['record'])
    assert rig.calls() == [rig.call('74', 0)]


def test_later_pause_blocks_earlier_gap(rig):
    rig.references()
    for a in (1, 2):
        rig.prior(rig.reply('842', 3, a, stage='health'))
    assert rig.invoke('trial') == 2 and not rig.calls()


@pytest.mark.parametrize('kind', ['bag', 'segment', 'map', 'tf', 'running', 'tsv only',
                                  'record only', 'bad index', 'duplicate', 'rc disagreement',
                                  'missing terminal', 'unfinished dispatch', 'wrong dispatch', 'attempt 2 alone',
                                  'missing graph', 'wrong edge', 'incomplete stages', 'wrong trial references'])
def test_ambiguous_evidence_stops_across_restart(rig, capsys, kind):
    rig.references()
    rec = rig.reply('74', 0)
    run = rec['run']
    path = rig.folder/rec['record']
    calls = []
    if kind in ('bag', 'segment', 'map', 'tf'):
        path = {'bag': rig.folder/run, 'segment': rig.folder/(run+'_cut60_gated_slamin'),
                'map': rig.root/'experiments/maps'/(run+'_map.pgm'),
                'tf': rig.folder.parent/('map_to_odom_'+run+'_cut60.txt')}[kind]
        path.parent.mkdir(exist_ok=True)
        path.touch()
    elif kind in ('record only', 'running'):
        if kind == 'running':
            rec.update(status='running', exit_code=None)
        path.write_text(json.dumps(rec))
    elif kind == 'tsv only':
        one.index_records(rig.folder, [rec])
        path = rig.folder/'runs.tsv'
    elif kind in ('bad index', 'duplicate'):
        rig.prior(rec)
        tsv = rig.folder/'runs.tsv'
        lines = tsv.read_text().splitlines(keepends=True)
        if kind == 'bad index':
            lines[-1] = lines[-1].replace('complete', 'failed', 1)
        else:
            lines.append(lines[-1])
            path = tsv
        tsv.write_text(''.join(lines))
    elif kind in ('rc disagreement', 'missing terminal'):
        rig.prepare(rec, rc=1, publish=kind == 'rc disagreement')
        calls = [rig.call('74', 0)]
        path = rig.folder/'.batch'/(run+'.json')
    elif kind == 'unfinished dispatch':
        path = rig.folder/'.batch'/(run+'.json')
        path.parent.mkdir()
        path.write_text('{"exit": null}')
    elif kind == 'wrong dispatch':
        rig.prior(rec)
        path = rig.folder/'.batch'/(run+'.json')
        path.parent.mkdir()
        path.write_text(json.dumps(dict(argv=[sys.executable, *rig.call('74', 1)[1]], exit=0, interrupted=None)))
    elif kind == 'attempt 2 alone':
        path = rig.prior(rig.reply('74', 0, 2))
    elif kind == 'missing graph':
        rig.prior(rec)
        path = Path(rec['graph_record'])
        path.unlink()
    elif kind == 'wrong edge':
        rig.prior(rec)
        path = Path(rec['graph_record']).parent/rec['graphs'][0]['edges']
        path.write_text('other replay')
    elif kind == 'incomplete stages':
        rec['stages']['extfix']['status'] = 'partial'
        rig.prior(rec)
    else:
        rec['seed_references'].pop()
        rig.prior(rec)
    for _ in range(2):
        assert rig.invoke('trial') == 2
        assert last(capsys)['evidence'] == str(path)
    assert rig.calls() == calls


@pytest.mark.parametrize('name', ['.batch.lock', '.runner.lock'])
def test_contention(rig, name, capsys):
    path = rig.folder/name
    with path.open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        assert rig.invoke('shakedown') == 2
    assert last(capsys)['evidence'] == str(path) and not rig.calls()


def test_interrupt_waits_for_child_and_stops(rig, capsys):
    rig.prepare(rig.reply('knowledge', 0), interrupt=True)
    assert rig.invoke('shakedown') == 130
    assert (rig.root/'child-stopped').read_text() == str(signal.SIGTERM.value)
    receipt = Path(last(capsys)['evidence'])
    assert json.loads(receipt.read_bytes())['exit'] == 130
    assert rig.invoke('shakedown') == 130
    assert rig.calls() == [rig.call('knowledge', 0)]


def test_parent_loss_keeps_lock_until_child_exits(rig, capsys):
    rig.prepare(rig.reply('knowledge', 0), hold=True)
    script = ("import sys; from pathlib import Path; sys.path.insert(0, sys.argv[1]); "
              "import run_batch; sys.exit(run_batch.main(['--phase', 'shakedown'], root=Path.cwd()))")
    parent = subprocess.Popen([sys.executable, '-c', script, str(ROOT/'experiments/corpus')], cwd=rig.root)
    lock = rig.folder/'.batch.lock'
    try:
        deadline = time.monotonic() + 15
        while not (rig.root/'child-ready').exists():
            assert parent.poll() is None and time.monotonic() < deadline
            time.sleep(.02)
        parent.kill()
        parent.wait(timeout=5)
        assert rig.invoke('shakedown') == 2
        assert last(capsys)['evidence'] == str(lock)
    finally:
        (rig.root/'release').touch()
        if parent.poll() is None:
            parent.terminate()
        parent.wait(timeout=5)
    # Once the inherited lock is released, the missing dispatch exit still
    # requires review, even though the child published a completed journal.
    deadline = time.monotonic() + 5
    while True:
        assert rig.invoke('shakedown') == 2
        reason = last(capsys)['reason']
        if reason != 'lock held by another invocation':
            break
        assert time.monotonic() < deadline
        time.sleep(.02)
    assert 'no child exit' in reason
    assert rig.calls() == [rig.call('knowledge', 0)]
