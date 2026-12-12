#!/usr/bin/env python3
"""Run one registered B3 phase serially. Review the shakedown before selecting trial."""
import argparse
from contextlib import contextmanager
import csv
from dataclasses import dataclass
import fcntl
import json
import os
import signal
import subprocess
import sys

import run_one as one
import k3_recovery as recovery

SHAKEDOWN = [('knowledge', 0), ('knowledge', 1)]
TRIAL = [(room, k) for room in ('74', '105', '842') for k in range(5)]


@dataclass(frozen=True)
class Attempt:
    room: str
    robot: int
    number: int

    @property
    def run(self):
        return one.offline.run_name(f'b3_room_{self.room}_a{self.number}', self.robot)

    @property
    def world(self):
        return f'worlds/gen/room_{self.room}.sdf'

    def command(self):
        return ['experiments/corpus/run_one.py', '--world-path', self.world,
                '--robot', str(self.robot), '--attempt', str(self.number)]

    def journal(self, folder):
        return folder/(self.run + '_record.json')

    def receipt(self, folder):
        return folder/'.batch'/f'{self.run}.json'


class Pause(Exception):
    def __init__(self, path, reason, attempt=None, code=2):
        super().__init__(reason)
        self.path, self.attempt, self.code = path, attempt, code


@contextmanager
def locked(path):
    with path.open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise Pause(path, 'lock held by another invocation')
        yield lock


def read_index(folder, attempts):
    path = folder/'runs.tsv'
    rows = {}
    if path.exists():
        with path.open(newline='') as stream:
            reader = csv.DictReader(stream, delimiter='\t', strict=True)
            try:
                if reader.fieldnames != list(one.INDEX_COLUMNS):
                    raise Pause(path, 'unexpected index header')
                for row in reader:
                    run = row['run']
                    if not run or run in rows or None in row or None in row.values():
                        raise Pause(path, f'malformed or duplicate index row at line {reader.line_num}: {run}',
                                    attempts.get(run))
                    rows[run] = row
            except (csv.Error, UnicodeError) as exc:
                raise Pause(path, str(exc)) from exc
    return rows


def read_json(path, attempt):
    try:
        record = one.record_at(path)
        if not isinstance(record, dict):
            raise ValueError('expected a JSON object')
        return record
    except (OSError, ValueError) as exc:
        raise Pause(path, str(exc), attempt) from exc


def seed_reference(record, references):
    draws = record['draws']
    if type(record['engine_seed']) is not int or record['engine_seed'] != 0:
        raise ValueError('invalid engine seed')
    if not isinstance(draws, list) or len(draws) != 5:
        raise ValueError('expected five recorded per-agent draws')
    for k, draw in enumerate(draws):
        if (any(type(draw[field]) is not int for field in ('agent', 'dataset_index', 'nodes'))
                or draw['agent'] != k or draw['dataset_index'] < 0 or draw['nodes'] <= 0):
            raise ValueError(f'invalid recorded draw for agent {k}')
    if record['seed_references'] != [ref['run'] for ref in references]:
        raise ValueError('recorded seed references disagree with the completed shakedowns')
    for ref in references:
        if draws != ref['draws']:
            raise ValueError(f"draws differ from {ref['record']}")


def check_graph_record(folder, attempt, record):
    out = folder/(attempt.run + '_graphs')
    path = out/'graphs.json'
    graph = read_json(path, attempt)
    stems = [f'{attempt.run}_cut{cut}_gated_extfix_robot{attempt.robot}' for cut in one.offline.CUTS]
    if (record['graph_record'] != str(path) or graph['run'] != attempt.run
            or graph['graphs'] != record['graphs'] or [g['map'] for g in graph['graphs']] != stems):
        raise Pause(path, 'incomplete or conflicting four-cut record', attempt)
    for item in graph['graphs']:
        edge = out/'edges'/(item['map'] + '.json')
        if out/item['edges'] != edge or not edge.is_file() or one.digest(edge.read_bytes()) != item['sha256']:
            raise Pause(edge, 'missing or conflicting recorded edge file', attempt)


def load_attempt(root, folder, attempt, rows, references, *, inspect_k3=False):
    run, path = attempt.run, attempt.journal(folder)
    receipt = attempt.receipt(folder)
    dispatch = read_json(receipt, attempt) if receipt.exists() else None
    if dispatch is not None and type(dispatch.get('exit')) is not int:
        raise Pause(receipt, 'dispatch has no child exit; inspect the original attempt', attempt)
    if dispatch is not None and (not isinstance(dispatch.get('argv'), list)
                                 or dispatch['argv'][1:] != attempt.command()
                                 or 'interrupted' not in dispatch):
        raise Pause(receipt, 'malformed dispatch or child arguments disagree with attempt', attempt)
    if not path.exists():
        artifact = one.reserved_artifact(folder, root/'experiments/maps', run)
        if run in rows or artifact or dispatch is not None:
            evidence = artifact or (folder/'runs.tsv' if run in rows else receipt)
            exit_note = f" (child exit {dispatch['exit']})" if dispatch is not None else ''
            raise Pause(evidence, f'reserved attempt without terminal record {path}{exit_note}',
                        attempt, 130 if dispatch and dispatch['exit'] == 130 else 2)
        return None
    record = read_json(path, attempt)
    try:
        if (record['run'] != run or record['record'] != path.name
                or type(record['attempt']) is not int or record['attempt'] != attempt.number
                or type(record['robot']) is not int or record['robot'] != attempt.robot
                or record['world'] != str(root/attempt.world) or record['bag'] != str(folder/run)):
            raise ValueError('journal identity disagrees with run name or input paths')
        status, code = record['status'], record['exit_code']
        if status == 'running':
            raise ValueError('stale running journal; review single-runner recovery')
        if rows.get(run) != one.index_row(record):
            raise ValueError(f'missing or conflicting row in {folder/"runs.tsv"}; review single-runner index')
        if dispatch is not None:
            if dispatch['exit'] != code:
                raise Pause(receipt, f"child exit {dispatch['exit']} disagrees with {path} exit {code}", attempt)
            if dispatch['interrupted']:
                raise Pause(receipt, f'batch interrupted during {path}', attempt, 130)
        build_exit = record.get('tool_exits', {}).get('build')
        if status == 'interrupted' or 130 in (code, build_exit):
            raise Pause(path, 'interrupted attempt requires review', attempt, 130)
        if inspect_k3:
            if (run != recovery.RUN or not dispatch or status != 'failed' or code != 3
                    or build_exit != 3 or record['failed_stage'] != 'extfix'):
                raise Pause(path, 'recovery requires the original dispatched K3 stage-11 failure', attempt)
            seed_reference(record, references)
            return record
        for special in (one.offline.EXIT_THREE_FAILURES, one.offline.EXIT_LEFTOVER_SURVIVED):
            if special in (code, build_exit):
                raise Pause(path, f'build exit {special} requires a chat ruling; keep the original bag', attempt)
        stages = record['stages']
        if set(stages) != set(one.STAGES) or type(code) is not int:
            raise ValueError('invalid stage inventory or exit code')
        if stages['seed']['status'] == 'passed':
            seed_reference(record, references)
        elif record['failed_stage'] in one.STAGES[one.STAGES.index('bag'):]:
            raise ValueError('downstream verdict without a passed seed check')
        if status == 'complete' and code == 0 and record['failed_stage'] is None:
            if not all(s['status'] == 'passed' and type(s['exit']) is int and s['exit'] == 0
                       for s in stages.values()):
                raise ValueError('completion has an unfinished stage')
            check_graph_record(folder, attempt, record)
        elif status == 'failed' and code == 1:
            failed = stages[record['failed_stage']]
            if failed['status'] != 'failed' or type(failed['exit']) is not int or failed['exit'] == 0:
                raise ValueError('failed attempt lacks its failed stage verdict')
            if failed['exit'] == 130:
                raise Pause(path, 'interrupted stage requires review', attempt, 130)
            if record['failed_stage'] in ('strip', 'extfix') and failed['exit'] in (3, 4):
                raise Pause(path, f"build stage exit {failed['exit']} requires a chat ruling", attempt)
        else:
            raise ValueError(f'inconsistent terminal status {status!r} and exit {code!r}')
    except (KeyError, ValueError, TypeError, AttributeError) as exc:
        raise Pause(path, str(exc), attempt) from exc
    return record


def coverage_referral(record):
    # run_one saves the measurement only after checking its inputs and counts.
    if record['failed_stage'] != 'coverage':
        return ''
    m = record.get('coverage')
    try:
        if (record['stages']['coverage']['reason'] == 'cut1200 coverage below 99 percent'
                and m['replay'] == record['run'] + '_cut1200_gated_extfix'
                and type(m['robot']) is int and m['robot'] == record['robot']
                and m['inputs']['truth']['sha256'] == record['truth_sha256'] and not one.coverage_pass(m)):
            return f"; refer {record['record']} to step 0 (cut1200 free {m['free']}/{m['reachable']})"
    except (KeyError, TypeError, ValueError):
        pass
    return '; stage 13 has no confirmed measured shortfall'


def plan(root, folder, phase, *, recover=False, summary=None):
    """Inspect the entire selected phase before admitting even its first missing slot."""
    refs, completed, pending = [], [], []
    slots = SHAKEDOWN + (TRIAL if phase == 'trial' else [])
    pairs = [(Attempt(room, k, 1), Attempt(room, k, 2)) for room, k in slots]
    attempts = {attempt.run: attempt for pair in pairs for attempt in pair}
    rows = read_index(folder, attempts)
    reached_recovery = False
    for first, second in pairs:
        # A rewritten journal must not turn this registered build into an
        # ordinary attempt-2 retry, even before recovery has been reserved.
        inspect_k3 = first.run == recovery.RUN and (
            recover or os.path.lexists(recovery.directory(folder))
            or os.path.lexists(folder/f'{first.run}_build_offline.json'))
        original = load_attempt(root, folder, first, rows, refs, inspect_k3=inspect_k3)
        retry = load_attempt(root, folder, second, rows, refs)
        if reached_recovery and (original or retry):
            raise Pause(first.journal(folder), 'later trial evidence precedes formal K3 recovery', first)
        if inspect_k3:
            job = recovery.Recovery(root)
            if not original or retry:
                raise Pause(job.out, 'recovery requires K3 attempt 1 alone', first)
            if pending:
                raise Pause(pending[0].journal(folder), 'unresolved attempt before K3', pending[0])
            if recover:
                if os.path.lexists(job.out):
                    raise Pause(job.out, 'recovery already reserved; inspect its evidence', first)
                reached_recovery = True
                pending.append(first)
            else:
                if not os.path.lexists(job.out):
                    raise Pause(first.journal(folder), 'build exit 3; awaiting Amendment 5 recovery', first)
                try:
                    job.verify(original)
                except Exception as exc:
                    raise Pause(job.out, str(exc), first) from exc
                completed.append(first)
                if summary is not None:
                    summary.update(completed_result(phase, first, folder))
            continue
        if retry and (not original or original['status'] != 'failed' or first.room == 'knowledge'):
            raise Pause(second.journal(folder), 'unexpected second attempt; review both attempts', second)
        if first.room == 'knowledge':
            if original and original['status'] == 'failed':
                raise Pause(first.journal(folder), 'failed shakedown requires Work review', first)
            if not original and phase == 'trial':
                raise Pause(first.journal(folder), 'missing completed shakedown', first)
            if original and first.robot == 1 and not refs:
                raise Pause(first.journal(folder), 'K1 precedes the K0 reference', first)
            if original:
                refs.append(original)
        if retry and retry['status'] == 'failed':
            causes = ', '.join(f"{r['record']} at {r['failed_stage']}" for r in (original, retry))
            reason = f'both trial attempts failed ({causes}); pause the trial for a chat ruling'
            referrals = [coverage_referral(r) for r in (original, retry)]
            raise Pause(second.journal(folder), reason + ''.join(dict.fromkeys(referrals)), second)
        latest = retry or original
        if latest and latest['status'] == 'complete':
            if phase == 'shakedown' or first.room != 'knowledge':
                completed.append(second if retry else first)
        else:
            pending.append(second if original else first)

    # run_one repairs unindexed journals under its own lock. Never start a new
    # simulation as an implicit request to repair an unrelated prior attempt.
    for path in folder.glob('b3_*_record.json'):
        if path.name.removesuffix('_record.json') not in rows:
            raise Pause(path, 'unindexed journal; review single-runner recovery')
    return completed, next(iter(pending), None)


class Dispatcher:
    def __init__(self):
        self.interrupted = None
        self.child = None

    def stop(self, sig, _frame):
        self.interrupted = sig
        if self.child is not None:
            self.child.send_signal(sig)

    def launch(self, root, folder, attempt, lock):
        path = attempt.receipt(folder)
        path.parent.mkdir(exist_ok=True)
        args = [sys.executable, *attempt.command()]
        with path.open('x') as out:
            json.dump({'argv': args, 'exit': None}, out)
            out.flush()
            os.fsync(out.fileno())
        # Inherit the batch lock so even a hard-killed parent cannot be replaced
        # while its runner is alive. run_one independently owns .runner.lock.
        if self.interrupted:
            raise Pause(path, 'interrupted before dispatch', attempt, 130)
        self.child = subprocess.Popen(args, cwd=root, start_new_session=True, pass_fds=(lock.fileno(),))
        try:
            if self.interrupted:
                self.child.send_signal(self.interrupted)
            code = self.child.wait()
        finally:
            self.child = None
        one.atomic_text(path, json.dumps({'argv': args, 'exit': code, 'interrupted': self.interrupted}) + '\n')
        if self.interrupted:
            raise Pause(path, f'batch interrupted; child exited {code}', attempt, 130)
        return code


def result(phase, attempt, outcome, path, **details):
    return dict(phase=phase, room=f'room_{attempt.room}' if attempt else None,
                robot=attempt.robot if attempt else None, attempt=attempt.number if attempt else None,
                outcome=outcome, evidence=str(path), **details)


def completed_result(phase, attempt, folder):
    path = recovery.directory(folder)/'completion.json'
    if attempt.run == recovery.RUN and path.exists():
        return result(phase, attempt, 'complete', path, original=str(attempt.journal(folder)),
                      original_failures=3, original_rate=1.0, recovery_rate=0.5, recovery_outcome='passed')
    return result(phase, attempt, 'complete', attempt.journal(folder))


def recovery_pause(folder):
    """Report Amendment 5 provenance without treating an unverified marker as success."""
    out = recovery.directory(folder)
    if not os.path.lexists(out):
        return {}
    outcome = 'reserved; completion unverified'
    if (out/'outcome.json').is_file():
        outcome = 'paused'
    return dict(recovery=dict(id=recovery.ID, original_failures=3, original_rate=1.0,
                              recovery_rate=0.5, outcome=outcome, evidence=str(out)))


def main(argv=None, *, root=one.ROOT):
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--phase', choices=('shakedown', 'trial'))
    action.add_argument('--recover', choices=(recovery.ID,), help='run the single Amendment 5 recovery and stop')
    args = parser.parse_args(argv)
    phase = args.phase or 'recovery'
    folder = root/'experiments/logs/b3'
    dispatcher = Dispatcher()
    handlers = {sig: signal.signal(sig, dispatcher.stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    attempt = None
    recovery_summary = {}
    try:
        folder.mkdir(parents=True, exist_ok=True)
        with locked(folder/'.batch.lock') as lock:
            while True:
                with locked(folder/'.runner.lock') as runner_lock:
                    if args.recover:
                        _, attempt = plan(root, folder, 'trial', recover=True)
                        job = recovery.Recovery(root)
                        if not attempt or attempt.run != recovery.RUN:
                            raise Pause(job.out, 'K3 is not the next eligible trial slot', attempt)
                        try:
                            job.execute(read_json(attempt.journal(folder), attempt), (lock, runner_lock), dispatcher)
                        except Exception as exc:
                            raise Pause(job.out, str(exc), attempt, 130 if dispatcher.interrupted else 2) from exc
                        print(json.dumps(completed_result(phase, attempt, folder)))
                        return 0
                    recovery_summary.clear()
                    completed, attempt = plan(root, folder, phase, summary=recovery_summary)
                if dispatcher.interrupted:
                    raise Pause(folder/'.batch.lock', 'batch interrupted between attempts', attempt, 130)
                if attempt is None:
                    print(json.dumps(dict(phase=phase, outcome='complete', next_action='Work review', runs=[
                        completed_result(phase, a, folder) for a in completed])))
                    return 0
                print(json.dumps(result(phase, attempt, 'dispatch', attempt.receipt(folder))), flush=True)
                code = dispatcher.launch(root, folder, attempt, lock)
                print(json.dumps(result(phase, attempt, 'child exited', attempt.journal(folder),
                                        exit_code=code)), flush=True)
    except Pause as exc:
        details = recovery_pause(folder) if phase in ('trial', 'recovery') else {}
        if recovery_summary:
            details['recovery'] = recovery_summary
        print(json.dumps(result(phase, exc.attempt or attempt, 'paused', exc.path, reason=str(exc), **details)))
        return exc.code
    except OSError as exc:
        print(json.dumps(result(phase, attempt, 'paused', exc.filename or folder, reason=str(exc))))
        return 2
    finally:
        for sig, previous in handlers.items():
            signal.signal(sig, previous)


if __name__ == '__main__':
    sys.exit(main())
