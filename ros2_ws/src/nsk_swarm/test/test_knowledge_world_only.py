"""X10's knowledge-world tools refuse corpus inputs (b5).

docs/specs/SPEC_b3_step2.md v1.3: X10 (§1.2), amendment 1, rulings 1.9 and
1.11, and amendment 3, ruling 3.1. Each knowledge-world tool that takes a path,
folder or stem on its command line passes each one to
bag_overlap.knowledge_world_only() right after parsing; so does each that reads
GW's default maps folder (graph_walls.MAPS_DIR_DEFAULT, which
NSK_TRINARY_MAPS_DIR sets), directly or by pointing RD's MAPS_DIR at it. A
corpus input -- a name starting b3_, or a path under experiments/logs/b3/ --
exits 2 with one "REFUSED:" line before anything is opened or written. A tool
whose inputs are all fixed paths has no check (ruling 1.9).

Every tool's main() runs in-process with its first readers replaced by stubs
that raise Reached: a refusal must exit 2 without reaching one, and an
accepted input must reach one. GW's default folder is set by patching
MAPS_DIR_DEFAULT, as GW's own tests do, and end to end by the variable, in a
subprocess that is refused before it reads anything. No ROS bag, no corpus;
git only for the test against the tools before b5, skipped where git cannot
read that commit.
"""

import ast
import importlib.util
import os
import subprocess
import sys
from pathlib import Path

import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = Path(__file__).resolve().parents[4]
B3_STEM = 'b3_room_74_a1_k0_cut1200_gated_extfix_robot0'
B3_PATH = 'experiments/logs/b3/x'          # no b3_ in its name: refused for where it is
BEFORE = 'b6f8318'                         # HEAD when b5 began (b4)


class Reached(Exception):
    """The tool got past its check to one of its first readers."""


def load(rel, name):
    spec = importlib.util.spec_from_file_location(name, REPO_ROOT / rel)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def tool_spec(rel, readers, accepted, b3test, corpus, folder, writes=()):
    """`readers` are (owner, attribute) pairs, owner 'tool' or a module name;
    `accepted`, `b3test` and each `corpus` entry's argv are functions of
    tmp_path; `writes` lists, as functions of tmp_path, what a refusal must
    not have created."""
    return dict(rel=rel, readers=readers, accepted=accepted, b3test=b3test,
                corpus=corpus, folder=folder, writes=writes)


def _bag(tmp, name):
    (tmp / name).mkdir(exist_ok=True)
    return str(tmp / name)


GW_READERS = [('graph_walls', a) for a in ('load_grid', 'graph_for_map',
                                           'graph_and_elements', 'read_bag')]
FWT_SPAWNS = [('fit_world_transform', 'resolve_spawn_poses')]
DW_STAGES = [('tool', f'run_{s}') for s in ('g2', 's5', 's6', 's7', 's8', 's9', 's10',
                                            's11', 's12', 's13')]
A_MAP, B_MAP = 'b2maps_k0_cut60_robot0', 'b2maps_k1_cut60_robot1'
T_MAP = 'b3test_b2rebuild_k0_cut60_robot0'

TOOLS = {
    'partial_maps.py': tool_spec(
        'experiments/analysis/partial_maps.py',
        [('tool', 'time_zero'), ('tool', 'read_streams')],
        lambda t: ['--bag', _bag(t, 'b2maps_k0'), '--out-dir', str(t / 'out')],
        lambda t: ['--bag', _bag(t, 'b3test_b2rebuild_k0'), '--out-dir', str(t / 'out')],
        [(lambda t: ['--bag', str(t / 'b3_room_74_a1_k0'), '--out-dir', str(t / 'out')],
          'b3_room_74_a1_k0'),
         (lambda t: ['--bag', _bag(t, 'b2maps_k0'), '--out-dir', B3_PATH], B3_PATH)],
        folder=False, writes=[lambda t: t / 'out']),
    'rewrite_odom_from_truth.py': tool_spec(
        'experiments/slam/rewrite_odom_from_truth.py',
        [('tool', 'check_c1'), ('tool', 'discover'), ('tool', 'resolve_spawn_poses')],
        lambda t: ['--in', _bag(t, 'b2maps_k0'), '--dry-run'],
        lambda t: ['--in', _bag(t, 'b3test_b2rebuild_k0'),
                   '--out', str(t / 'b3test_b2rebuild_k0_truth')],
        [(lambda t: ['--in', str(t / 'b3_room_74_a1_k0'), '--dry-run'], 'b3_room_74_a1_k0'),
         (lambda t: ['--in', _bag(t, 'b2maps_k0'), '--out', B3_PATH], B3_PATH)],
        folder=False, writes=[lambda t: t / 'b3test_b2rebuild_k0_truth']),
    'divergence_walls.py': tool_spec(
        'experiments/analysis/divergence_walls.py',
        [('tool', 'run_pair'), *DW_STAGES, *GW_READERS],
        lambda t: ['--a', A_MAP, '--b', B_MAP, '--out-dir', str(t / 'out')],
        lambda t: ['--a', T_MAP, '--b', B_MAP, '--out-dir', str(t / 'out')],
        [(lambda t: ['--a', B3_STEM, '--b', B_MAP, '--out-dir', str(t / 'out')], B3_STEM),
         (lambda t: ['--a', A_MAP, '--b', B_MAP, '--out-dir', B3_PATH], B3_PATH)],
        folder=True, writes=[lambda t: t / 'out']),
    'diagnose_dwell.py': tool_spec(
        'experiments/analysis/diagnose_dwell.py',
        [('tool', 'read_cmd_and_clock'), *GW_READERS],
        lambda t: [], None, [], folder=True),
    'diagnose_edge.py': tool_spec(
        'experiments/analysis/diagnose_edge.py',
        [*FWT_SPAWNS, ('diagnose_karto', 'rebuild'), *GW_READERS],
        lambda t: ['--map', A_MAP], lambda t: ['--map', T_MAP],
        [(lambda t: ['--map', B3_STEM], B3_STEM),
         (lambda t: ['--map', A_MAP, '--map', f'{B3_PATH}/{B_MAP}'], f'{B3_PATH}/{B_MAP}')],
        folder=True),
    'diagnose_phase.py': tool_spec(
        'experiments/analysis/diagnose_phase.py',
        [*FWT_SPAWNS, ('tool', 'diagnose'), *GW_READERS],
        lambda t: ['--map', A_MAP], lambda t: ['--map', T_MAP],
        [(lambda t: ['--map', B3_STEM], B3_STEM),
         (lambda t: ['--map', f'{B3_PATH}/{A_MAP}'], f'{B3_PATH}/{A_MAP}')],
        folder=True),
    'diagnose_karto.py': tool_spec(
        'experiments/analysis/diagnose_karto.py',
        [('tool', 'verify_tracer'), ('tool', 'rebuild'), *GW_READERS],
        lambda t: ['--map', A_MAP], lambda t: ['--map', T_MAP],
        [(lambda t: ['--map', B3_STEM], B3_STEM),
         (lambda t: ['--map', f'{B3_PATH}/{A_MAP}'], f'{B3_PATH}/{A_MAP}')],
        folder=True),
    'diagnose_extent.py': tool_spec(
        'experiments/analysis/diagnose_extent.py',
        [*FWT_SPAWNS, *GW_READERS],
        lambda t: ['--map', A_MAP, '--out', str(t / 'out.json')],
        lambda t: ['--map', T_MAP, '--out', str(t / 'out.json')],
        [(lambda t: ['--map', B3_STEM, '--out', str(t / 'out.json')], B3_STEM),
         (lambda t: ['--map', A_MAP, '--out', f'{B3_PATH}.json'], f'{B3_PATH}.json')],
        folder=True, writes=[lambda t: t / 'out.json']),
    'diagnose_extent_fix.py': tool_spec(
        'experiments/analysis/diagnose_extent_fix.py',
        [('graph_walls', 'die'), *FWT_SPAWNS, *GW_READERS],
        lambda t: [], None, [], folder=True),
}
FOLDER_TOOLS = [n for n, s in TOOLS.items() if s['folder']]
INPUT_TOOLS = [n for n, s in TOOLS.items() if s['corpus']]

MODULES = {name: load(spec['rel'], f'x10_{name[:-3]}') for name, spec in TOOLS.items()}
import graph_walls as gw                     # noqa: E402  (the tools' own, by their sys.path)
import diagnose_karto                        # noqa: E402,F401
import fit_world_transform                   # noqa: E402,F401


def stub_readers(monkeypatch, module, spec):
    """Every first reader raises Reached, naming itself."""
    hits = []
    for owner, attr in spec['readers']:
        target = module if owner == 'tool' else sys.modules[owner]

        def reached(*_a, _name=f'{owner}.{attr}', **_k):
            hits.append(_name)
            raise Reached(_name)
        monkeypatch.setattr(target, attr, reached)
    return hits


def run_tool(monkeypatch, capsys, module, name, argv):
    """(exit code or 'reached', stdout, stderr)."""
    monkeypatch.setattr(sys, 'argv', [name, *argv])
    capsys.readouterr()
    try:
        module.main()
        code = 'returned'
    except SystemExit as exc:
        code = exc.code
    except Reached:
        code = 'reached'
    out = capsys.readouterr()
    return code, out.out, out.err


def refused_line(name, x):
    return (f'REFUSED: {name} is a knowledge-world tool and takes no corpus input '
            f'(S2 §1.2, X10): {x}\n')


# ───────────── command-line inputs: refused, or let through ─────────────────

@pytest.mark.parametrize('name,case', [(n, i) for n in INPUT_TOOLS for i in (0, 1)],
                         ids=lambda v: str(v))
def test_a_corpus_input_is_refused_before_anything(name, case, tmp_path, monkeypatch,
                                                   capsys):
    spec = TOOLS[name]
    argv_of, says = spec['corpus'][case]
    argv = argv_of(tmp_path)
    for w in spec['writes']:
        assert not w(tmp_path).exists()
    hits = stub_readers(monkeypatch, MODULES[name], spec)
    code, out, err = run_tool(monkeypatch, capsys, MODULES[name], name, argv)
    assert code == 2, (code, err)
    assert err.startswith('REFUSED: ') and err.count('\n') == 1, err
    assert err.endswith(f': {says}\n') or err.endswith(f'/{says}\n'), err
    assert (out, hits) == ('', [])
    for w in spec['writes']:
        assert not w(tmp_path).exists()
    assert not (REPO_ROOT / B3_PATH).exists()


@pytest.mark.parametrize('name,which', [(n, w) for n in INPUT_TOOLS
                                        for w in ('b2maps', 'b3test')])
def test_a_b2maps_or_b3test_input_reaches_the_first_reader(name, which, tmp_path,
                                                           monkeypatch, capsys):
    spec = TOOLS[name]
    argv = spec['accepted' if which == 'b2maps' else 'b3test'](tmp_path)
    hits = stub_readers(monkeypatch, MODULES[name], spec)
    code, _out, err = run_tool(monkeypatch, capsys, MODULES[name], name, argv)
    assert (code, err) == ('reached', ''), (code, err)
    assert len(hits) == 1


# ─────────────── GW's default maps folder (amendment 3, ruling 3.1) ──────────

def corpus_folder(kind, tmp):
    return tmp / 'b3_room_74_maps' if kind == 'b3_' else REPO_ROOT / B3_PATH / 'maps'


@pytest.mark.parametrize('name,kind', [(n, k) for n in FOLDER_TOOLS
                                       for k in ('b3_', 'under logs/b3')])
def test_a_corpus_maps_folder_is_refused_before_any_map(name, kind, tmp_path,
                                                        monkeypatch, capsys):
    spec = TOOLS[name]
    folder = corpus_folder(kind, tmp_path)
    monkeypatch.setattr(gw, 'MAPS_DIR_DEFAULT', folder)
    hits = stub_readers(monkeypatch, MODULES[name], spec)
    code, out, err = run_tool(monkeypatch, capsys, MODULES[name], name,
                              spec['accepted'](tmp_path))
    assert (code, out, hits) == (2, '', [])
    assert err == refused_line(name, folder)
    for w in spec['writes']:
        assert not w(tmp_path).exists()


@pytest.mark.parametrize('name,folder', [(n, f) for n in FOLDER_TOOLS
                                         for f in ('maps', 'b3test_maps', 'b2maps')])
def test_another_maps_folder_is_accepted(name, folder, tmp_path, monkeypatch, capsys):
    spec = TOOLS[name]
    monkeypatch.setattr(gw, 'MAPS_DIR_DEFAULT', tmp_path / folder)
    hits = stub_readers(monkeypatch, MODULES[name], spec)
    code, _out, err = run_tool(monkeypatch, capsys, MODULES[name], name,
                               spec['accepted'](tmp_path))
    assert (code, err) == ('reached', ''), (code, err)
    assert len(hits) == 1


@pytest.mark.parametrize('name,kind', [(n, k) for n in FOLDER_TOOLS
                                       for k in ('b3_', 'under logs/b3')])
def test_nsk_trinary_maps_dir_naming_a_corpus_folder_is_refused(name, kind, tmp_path):
    """End to end, by the variable: the tool as a script, refused at exit 2
    with one line and nothing on stdout, before it reads anything."""
    folder = corpus_folder(kind, tmp_path)
    env = dict(os.environ, NSK_TRINARY_MAPS_DIR=str(folder), PYTHONDONTWRITEBYTECODE='1')
    p = subprocess.run([sys.executable, str(REPO_ROOT / TOOLS[name]['rel']),
                        *TOOLS[name]['accepted'](tmp_path)],
                       cwd=REPO_ROOT, env=env, capture_output=True, text=True,
                       timeout=120)
    assert (p.returncode, p.stdout) == (2, '')
    assert p.stderr == refused_line(name, folder)
    assert not folder.exists()


# ───────── without a corpus input: as before b5, up to the first reader ─────

def tool_before(rel):
    try:
        src = subprocess.run(['git', 'show', f'{BEFORE}:{rel}'], cwd=REPO_ROOT,
                             capture_output=True, text=True, check=True).stdout
    except (FileNotFoundError, subprocess.CalledProcessError):
        return None
    module = type(sys)(f'before_{Path(rel).stem}')
    module.__file__ = str(REPO_ROOT / rel)
    exec(compile(src, module.__file__, 'exec'), module.__dict__)
    return module


GIT_BEFORE = subprocess.run(['git', 'cat-file', '-e', f'{BEFORE}^{{commit}}'],
                            cwd=REPO_ROOT, capture_output=True).returncode == 0


@pytest.mark.skipif(not GIT_BEFORE, reason=f'git cannot read {BEFORE}')
@pytest.mark.parametrize('name', TOOLS)
def test_without_a_corpus_input_the_tool_is_as_before_b5(name, tmp_path, monkeypatch,
                                                         capsys):
    spec = TOOLS[name]
    runs = {}
    for which, module in (('before', tool_before(spec['rel'])), ('now', MODULES[name])):
        hits = stub_readers(monkeypatch, module, spec)
        runs[which] = (*run_tool(monkeypatch, capsys, module, name,
                                 spec['accepted'](tmp_path)), hits)
        monkeypatch.undo()
    assert runs['now'] == runs['before']
    assert runs['now'][0] == 'reached'


# ──────────── the tools with fixed inputs: no path to check (ruling 1.9) ─────

FIXED = {
    'experiments/analysis/bag_overlap.py': set(),
    'experiments/slam/wall_attribution.py': set(),
    'experiments/slam/invert_spawn_poses.py': {'--convention'},
    'experiments/analysis/bag_viewpoint_diversity.py': set(),
    'experiments/analysis/robot_divergence.py': {'--spawn-rev', '--break-gate',
                                                 '--swap-criterion', '--no-json'},
}


def main_options(rel):
    """The options main() declares, and whether it reads sys.argv otherwise."""
    tree = ast.parse((REPO_ROOT / rel).read_text())
    (main,) = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main']
    opts = {a.value for n in ast.walk(main) if isinstance(n, ast.Call)
            and getattr(n.func, 'attr', None) == 'add_argument'
            for a in n.args if isinstance(a, ast.Constant) and a.value.startswith('--')}
    argv = any(isinstance(n, ast.Attribute) and n.attr == 'argv' for n in ast.walk(tree))
    return opts, argv


@pytest.mark.parametrize('rel', FIXED)
def test_the_fixed_tools_take_no_path(rel):
    """BO's CLI, wall_attribution, invert_spawn_poses, bag_viewpoint_diversity
    and RD's CLI: no option names a path, folder or stem, and nothing else
    reads the command line; their maps folders are their own constants."""
    assert main_options(rel) == (FIXED[rel], False)
    assert 'knowledge_world_only(' not in (REPO_ROOT / rel).read_text().split(
        'def knowledge_world_only')[0]
    assert 'MAPS_DIR_DEFAULT' not in (REPO_ROOT / rel).read_text()
