"""Host checks and process ownership for the B3 single-run driver (Linux/Jazzy)."""
import hashlib
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time
import uuid

import psutil

import build_offline as offline

ROOT = Path(offline.REPO_ROOT)
PKG = Path('ros2_ws/src/nsk_swarm')
CONFLICT = re.compile(r'(?:gz-sim[^/]*|parameter_bridge|[^/]*slam_toolbox[^/]*|record_run\.sh|'
                      r'controller_server|lifecycle_manager|bt_navigator|planner_server|behavior_server|'
                      r'velocity_smoother|collision_monitor|waypoint_follower|smoother_server|'
                      r'robot_node|nsk_engine|free_space_relay)')


def conflicting_command(argv):
    """Match the running program, including interpreter scripts and ROS subcommands."""
    if not argv:
        return False
    program, *args = argv
    if re.fullmatch(r'python[0-9.]*|ruby[0-9.]*|bash|sh', Path(program).name):
        while args and args[0] in ('-u', '-B', '-O', '-E'):
            args = args[1:]
        if not args or args[0].startswith('-'):
            return False
        program, *args = args
    name = Path(program).name
    if name == 'ros2':
        return (args[:2] in (['bag', 'record'], ['bag', 'play']) or
                (args[:1] in (['launch'], ['run']) and len(args) >= 2
                 and args[1] in ('nsk_swarm', 'slam_toolbox', 'nav2_bringup')))
    # gz can rewrite argv[0] to a process title such as "gz sim server".
    return (name.startswith('gz sim ') or name == 'gz sim' or
            (name == 'gz' and args[:1] == ['sim']) or
            'nsk_swarm' in Path(program).parts or bool(CONFLICT.fullmatch(name)))


def digest(data):
    return hashlib.sha256(data).hexdigest()


def command(argv, **kwargs):
    return subprocess.check_output(argv, cwd=ROOT, timeout=60, **kwargs)


def sourced_env(extra=None):
    # Start with a clean search path. The root setup chains its build dependency
    # (nsk_swarm_interfaces) itself. The application must resolve to the root install.
    env = {k: v for k, v in os.environ.items() if not k.startswith(
        ('AMENT_', 'COLCON_', 'CMAKE_', 'PYTHON', 'LD_LIBRARY_', 'ROS_PACKAGE_'))}
    env.update(extra or {})
    env['PATH'] = '/usr/local/bin:/usr/bin:/bin'
    raw = command(['bash', '--noprofile', '--norc', '-c',
                   'source /opt/ros/jazzy/setup.bash >&2 && source install/setup.bash >&2 && env -0'],
                  env=env)
    env = dict(os.fsdecode(pair).split('=', 1) for pair in raw.split(b'\0') if pair)
    prefix = command(['ros2', 'pkg', 'prefix', 'nsk_swarm'], env=env, text=True).strip()
    if env.get('ROS_DISTRO') != 'jazzy' or Path(prefix) != ROOT/'install/nsk_swarm':
        raise ValueError(f'wrong ROS install: {prefix}')
    return dict(env, PYTHONUNBUFFERED='1', RCUTILS_LOGGING_BUFFERED_STREAM='0')


def version_list():
    raw = command(['dpkg-query', '-W', '-f=${db:Status-Status}\t${binary:Package}\t${Version}\n'],
                  text=True)
    names = ('ros-jazzy-', 'gz-', 'libgz-', 'sdformat', 'libsdformat', 'ignition-', 'libignition-',
             'gazebo', 'libgazebo')
    rows = sorted(f'{p}\t{v}' for state, p, v in (s.split('\t') for s in raw.splitlines())
                  if state == 'installed' and p.startswith(names))
    if not any(s.startswith('ros-jazzy-') for s in rows) or not any('gz-sim' in s for s in rows):
        raise ValueError('incomplete ROS/Gazebo package inventory')
    return '\n'.join(rows) + '\n'


def source_check(world):
    from room_gen import commit_check
    share = ROOT/'install/nsk_swarm/share/nsk_swarm'
    site, = (ROOT/'install/nsk_swarm/lib').glob('python*/site-packages')
    files = [world, world.with_suffix('.truth.json')]
    scripts = {
        'corpus': 'run_one.py run_runtime.py build_offline.py build_graphs.py stage_equiv.py',
        'gen': 'room_gen.py',
        'analysis': ('bag_overlap.py run_health.py room_truth.py room_coverage.py graph_walls.py '
                     'schema_walls.py edges_walls.py trinary_map.py divergence_walls.py '
                     'robot_divergence.py attribute_tf_drop.py'),
        'slam': ('record_run.sh check_run_bag.py strip_bag_for_offline_slam.py run_offline_maps.sh '
                 'offline_mapping.yaml.template offline_slam.launch.py fit_world_transform.py '
                 'bag_scan_facts.py bag_range_max.py save_map.py'),
    }
    for folder, names in scripts.items():
        files.extend(ROOT/'experiments'/folder/name for name in names.split())
    files.extend(ROOT/'experiments/nav'/f'{kind}_robot{k}.yaml'
                 for kind in ('nav2', 'slam') for k in range(5))
    # Include paths from HEAD as well as disk so deletions and local additions fail.
    specs = [('launch/*.py', share), ('config/*.yaml', share), ('worlds/*.sdf', share),
             ('nsk_swarm/*.py', site), ('nsk_engine/*.py', site)]
    for pattern, install in specs:
        source = ROOT/PKG
        paths = {ROOT/p for p in command(['git', 'ls-tree', '-r', '--name-only', 'HEAD', '--',
                                          str(PKG/pattern.split('/')[0])], text=True).splitlines()
                 if Path(p).match(pattern)}
        for p in paths | set(source.glob(pattern)):
            dest = install/p.relative_to(source)
            if p.read_bytes() != dest.read_bytes():
                raise ValueError(f'install differs from source: {dest}')
            files.append(p)
    iface = Path('ros2_ws/src/nsk_swarm_interfaces')
    for filename in command(['git', 'ls-tree', '-r', '--name-only', 'HEAD', '--', str(iface/'srv')],
                            text=True).splitlines():
        p = ROOT/filename
        installed = ROOT/'ros2_ws/install/nsk_swarm_interfaces/share/nsk_swarm_interfaces/srv'/p.name
        if p.read_bytes() != installed.read_bytes():
            raise ValueError(f'interface differs from source: {installed}')
        files.append(p)
    return commit_check([str(p.relative_to(ROOT)) for p in files])


class Runtime:
    now = staticmethod(time.time)
    monotonic = staticmethod(time.monotonic)
    sleep = staticmethod(time.sleep)

    def __init__(self):
        self.token = uuid.uuid4().hex
        self.env = None
        self.interrupted = None
        self.children = {}
        self.signals = []

    def preflight(self, world):
        self.env = sourced_env()
        head = source_check(world)
        offline.check_overlay(self.env)
        if shutil.disk_usage(ROOT).free < 10_000_000_000:
            raise ValueError('less than 10 GB free')
        left = self.conflicts()
        if left:
            raise ValueError(f'conflicting processes: {left}')
        return head, version_list()

    def conflicts(self):
        found = {}
        for proc in psutil.process_iter(['pid', 'cmdline']):
            argv = proc.info['cmdline']
            if conflicting_command(argv):
                found[proc.pid] = ' '.join(argv)
        return found

    def start(self, role, argv, logfile, extra=None):
        env = dict(self.env, NSK_RUN_OWNER=self.token, NSK_RUN_ROLE=role, **(extra or {}))
        with logfile.open('xb') as log:
            self.children[role] = subprocess.Popen(argv, cwd=ROOT, env=env, stdout=log,
                                                  stderr=subprocess.STDOUT, start_new_session=True)
        return self.children[role]

    def members(self, role):
        child = self.children.get(role)
        members = {}
        if child and child.poll() is None:
            try:
                members[child.pid] = psutil.Process(child.pid)
            except psutil.NoSuchProcess:
                pass
        for proc in psutil.process_iter(['uids']):
            if not proc.info['uids'] or proc.info['uids'].real != os.getuid():
                continue
            try:
                env = proc.environ()
                if env.get('NSK_RUN_OWNER') == self.token and env.get('NSK_RUN_ROLE') == role:
                    members[proc.pid] = proc
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        return list(members.values())

    def recover(self, record):
        roles = list(dict.fromkeys(['record', 'explore', 'sim', *record.get('commands', {})]))
        token = self.token
        self.token = record['owner']
        previous, self.signals = self.signals, []
        try:
            for role in roles:
                if self.members(role):
                    flush = None
                    if role == 'record':
                        def flush():
                            log = Path(record['logs']['record'])
                            return (log.is_file() and 'Recording stopped' in log.read_text(errors='replace')
                                    and (Path(record['bag'])/'metadata.yaml').is_file())
                    self.stop(role, flush=flush, leader=record.get('leaders', {}).get(role))
            return self.signals
        finally:
            self.token = token
            self.signals = previous

    def stop(self, role, flush=None, leader=None):
        child = self.children.get(role)

        def send(proc, sig):
            try:
                proc.send_signal(sig)
                self.signals.append([role, proc.pid, sig.name])
            except (psutil.NoSuchProcess, ProcessLookupError):
                pass

        # Signal launch first: it coordinates its children. For sim, defer
        # orphaned bridges until gz exits, so /clock is available to shutdown.
        if child and child.poll() is None:
            send(child, signal.SIGINT)
        elif leader:
            for proc in self.members(role):
                if proc.pid == leader:
                    send(proc, signal.SIGINT)

        def remaining(bridges):
            members = self.members(role)
            if role != 'sim' or bridges:
                return members
            result = []
            for p in members:
                try:
                    if 'parameter_bridge' not in ' '.join(p.cmdline()):
                        result.append(p)
                except psutil.NoSuchProcess:
                    pass
            return result

        def wait_until(done, seconds):
            deadline = self.monotonic() + seconds
            while not done() and self.monotonic() < deadline:
                self.sleep(0.25)

        if flush:
            wait_until(lambda: flush() or not remaining(True), 120)
        else:
            wait_until(lambda: not remaining(False), 60)
        for bridges in ([False, True] if role == 'sim' else [True]):
            if bridges and role == 'sim':
                for proc in remaining(True):
                    send(proc, signal.SIGINT)
                wait_until(lambda: not remaining(True), 5)
            for sig, grace in ((signal.SIGTERM, 30), (signal.SIGKILL, 5)):
                live = remaining(bridges)
                if not live:
                    break
                for proc in live:
                    send(proc, sig)
                wait_until(lambda: not remaining(bridges), grace)
            if remaining(bridges):
                raise ValueError(f'{role}: processes survived SIGKILL')
