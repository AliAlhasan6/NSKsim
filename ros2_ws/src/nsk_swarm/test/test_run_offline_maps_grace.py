"""run_offline_maps.sh's stopper grace is 60 s (SPEC_b3_step2 §1.9, D19).

stop_pids() sends SIGTERM to a registered process and everything below it,
polls, and SIGKILLs whatever is left. The grace was 20 polls of 0.5 s
(ROM:278-280, ROM:304-315 at ad2b7f4); §1.9 makes it 60 s, because B2's builds
SIGKILLed a relay three times and slam_toolbox once at 10 s, and a SIGKILL now
fails a build (X2).

No ROS is needed:
  - the text: stop_pids()'s poll loop is 120 polls of 0.5 s, between its
    SIGTERM and its SIGKILL;
  - the behaviour: ROM's own process functions, cut out of the script and
    sourced into bash with `sleep` replaced by a virtual clock, stop a real
    python3 child. A child that ignores SIGTERM is SIGKILLed after exactly 120
    polls, at 60 s. One that ignores it and exits by itself at 30 s is never
    SIGKILLed, though the old grace would have killed it at 10 s. One that
    obeys SIGTERM goes at once.
"""

import os
import re
import subprocess

import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
ROM = os.path.join(REPO_ROOT, 'experiments', 'slam', 'run_offline_maps.sh')


def rom_text():
    with open(ROM, encoding='utf-8') as f:
        return f.read()


def stop_pids_body():
    text = rom_text()
    head = text.index('\nstop_pids() {\n')
    return text[head:text.index('\n}\n', head)]


def rom_process_functions():
    """ROM from `CHILD_PIDS=()` to the end of stop_pids(): the registry and the
    seven functions that stop processes, and no trap."""
    text = rom_text()
    start = text.index('\nCHILD_PIDS=()\n') + 1
    head = text.index('\nstop_pids() {\n', start)
    return text[start:text.index('\n}\n', head) + 3]


def test_the_grace_is_120_polls_of_half_a_second():
    body = stop_pids_body()
    loops = re.findall(r'for _ in \$\(seq 1 (\d+)\); do(.*?)\n  done', body, re.S)
    assert len(loops) == 1
    polls, inner = loops[0]
    assert re.findall(r'\bsleep ([0-9.]+)', inner) == ['0.5']
    assert int(polls) == 120 and int(polls) * 0.5 == 60.0
    assert body.index('kill -TERM') < body.index('$(seq 1 ') < body.index('kill -KILL')


def test_the_comment_says_60_s():
    text = rom_text()
    head = text.index('\nstop_pids() {\n')
    comment = text[text.rindex('\n\n', 0, head):head]
    assert 'SIGKILL 60 s later (120 polls of 0.5 s)' in comment


CHILD = r'''
import os, signal, sys, time
flag, ready, mode = sys.argv[1], sys.argv[2], sys.argv[3]
if mode != 'obey':
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
open(ready, 'w').close()
while not os.path.exists(flag):
    time.sleep(0.005)
'''

HARNESS = r'''
# The virtual clock: each poll stop_pids() sleeps is counted, and 20 ms pass.
TICKS=0
SLEEP_ARGS=()
sleep() {
  SLEEP_ARGS+=("$1")
  TICKS=$((TICKS + 1))
  if (( RELEASE_AT > 0 && TICKS == RELEASE_AT )); then : > "$FLAG"; fi
  command sleep 0.02
}
kill() {
  if [[ "${1:-}" == "-KILL" ]]; then echo "KILL_AT_TICK $TICKS"; fi
  builtin kill "$@"
}
RELEASE_AT="$1"; FLAG="$2"; READY="$3"; MODE="$4"
python3 -c "$CHILD_CODE" "$FLAG" "$READY" "$MODE" &
CHILD=$!
for _ in $(seq 1 1000); do [[ -e "$READY" ]] && break; command sleep 0.01; done
[[ -e "$READY" ]] || { echo "CHILD_NEVER_READY"; exit 3; }
register_child "$CHILD"
echo "REGISTERED ${#CHILD_PIDS[@]} $CHILD"
stop_pids "$CHILD"
echo "TICKS $TICKS"
echo "SLEEP_ARGS ${SLEEP_ARGS[*]:-}"
if alive "$CHILD"; then echo "ALIVE"; builtin kill -KILL "$CHILD" 2>/dev/null; else echo "GONE"; fi
'''


def stop_one_child(tmp_path, release_at, mode='ignore'):
    """Stop a python3 child through ROM's stop_pids(); its output, parsed."""
    functions = rom_process_functions()
    assert 'trap ' not in functions and 'stop_pids() {' in functions
    script = tmp_path / 'harness.sh'
    script.write_text('set -uo pipefail\n' + functions + HARNESS)
    p = subprocess.run(
        ['bash', str(script), str(release_at), str(tmp_path / 'flag'),
         str(tmp_path / 'ready'), mode],
        capture_output=True, text=True, timeout=60,
        env=dict(os.environ, CHILD_CODE=CHILD))
    assert p.returncode == 0, p.stdout + p.stderr
    out = p.stdout
    pid = int(re.search(r'^REGISTERED 1 (\d+)$', out, re.M).group(1))
    return SimpleOut(
        out=out, pid=pid,
        ticks=int(re.search(r'^TICKS (\d+)$', out, re.M).group(1)),
        sleeps=re.search(r'^SLEEP_ARGS ?(.*)$', out, re.M).group(1).split(),
        kill_at=[int(t) for t in re.findall(r'^KILL_AT_TICK (\d+)$', out, re.M)],
        gone='\nGONE' in out,
        stopping=re.search(rf'^      stopping {pid}: ', out, re.M) is not None,
        sigkill=re.search(rf'^      SIGKILL {pid}: ', out, re.M) is not None)


class SimpleOut:
    def __init__(self, **kw):
        self.__dict__.update(kw)


linux_only = pytest.mark.skipif(not os.path.isdir('/proc/self'),
                                reason='ROM reads /proc (ROM:214-225)')


@linux_only
def test_a_child_deaf_to_sigterm_is_sigkilled_at_60_s(tmp_path):
    r = stop_one_child(tmp_path, release_at=0)
    assert r.stopping                      # SIGTERM first (ROM:303-304)
    assert r.ticks == 120 and r.sleeps == ['0.5'] * 120
    assert r.kill_at == [120]              # 120 x 0.5 s = 60 s, then SIGKILL
    assert r.sigkill and r.gone


@linux_only
def test_a_child_that_exits_by_itself_at_30_s_is_not_sigkilled(tmp_path):
    r = stop_one_child(tmp_path, release_at=60)    # 60 polls = 30 s
    assert r.stopping and r.gone
    assert r.kill_at == [] and not r.sigkill
    assert 60 <= r.ticks < 120
    assert r.ticks * 0.5 > 10.0            # past the old grace, which would have killed it


@linux_only
def test_a_child_that_obeys_sigterm_goes_at_once(tmp_path):
    r = stop_one_child(tmp_path, release_at=0, mode='obey')
    assert r.stopping and r.gone and r.kill_at == [] and not r.sigkill
    assert r.ticks <= 5
