#!/usr/bin/python3 -B
"""Record one headless G1 course on the validated T9. Select smoke or full explicitly."""
import argparse
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import secrets
import shutil
import signal
import subprocess
import time
from datetime import datetime, timezone

BASE = Path(__file__).resolve().parents[1]
PHASE = BASE / 'phase4'
MOUNT = Path(os.environ.get('G1_RECORD_MOUNT', '/'))
UUID = os.environ.get('G1_RECORD_UUID', '')
SIM = Path(os.environ.get('ISAAC_SIM_DIR_62', Path.home() / 'Downloads/isaac-sim-standalone-6.2.0-linux-x86_64')).resolve()
LAB = Path(os.environ.get('ISAACLAB_DIR_30', BASE.parents[1] / 'IsaacLab_3_0')).resolve()
GIB = 1024 ** 3
DIR = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW


def volume(fd, reserve):
    """Check the live host mount and the already-open filesystem independently."""
    fs = os.fstatvfs(fd)
    dev = os.fstat(fd).st_dev
    if (os.stat(MOUNT).st_dev != dev or os.stat('/').st_dev == dev
            or os.stat('/dev/disk/by-uuid/' + UUID).st_rdev != dev
            or fs.f_flag & os.ST_RDONLY):
        raise RuntimeError('T9 disconnected, replaced, or read-only')
    if fs.f_bavail * fs.f_frsize < reserve * GIB:
        raise RuntimeError(f'T9 has less than {reserve} GiB available')


def write_json(name, data):
    target = Path(name)
    temp = target.with_suffix('.pending')
    temp.write_text(json.dumps(data, indent=2) + '\n')
    temp.replace(target)


def stop_group(proc, first):
    if proc is None:
        return
    for sig, delay in [(first, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 2)]:
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            break
        end = time.monotonic() + delay
        while time.monotonic() < end:
            proc.poll()
            try:
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(.1)
    proc.wait(timeout=3)


def record(mode):
    if not MOUNT.is_absolute() or MOUNT == Path('/') or not UUID or '/' in UUID or UUID in ('.', '..'):
        raise ValueError('Set G1_RECORD_MOUNT and G1_RECORD_UUID to the dedicated external volume')
    seconds = 8 if mode == 'smoke' else 240
    limit = 8 if mode == 'smoke' else 60
    mount = json.loads(subprocess.check_output(
        ['findmnt', '-J', '-M', MOUNT, '-o', 'TARGET,SOURCE,FSTYPE,OPTIONS,MAJ:MIN']
    ))['filesystems'][0]
    if mount['target'] != str(MOUNT) or mount['fstype'] != 'exfat' or 'rw' not in mount['options'].split(','):
        raise RuntimeError('Expected an exact, writable T9 exFAT mount')
    with contextlib.ExitStack() as stack:
        def directory(name, parent=None, create=False):
            if create:
                try:
                    os.mkdir(name, dir_fd=parent)
                except FileExistsError:
                    pass
            fd = os.open(name, DIR, dir_fd=parent)
            stack.callback(os.close, fd)
            return fd

        root = directory(MOUNT)
        if os.fstat(root).st_dev != os.makedev(*map(int, mount['maj:min'].split(':'))):
            raise RuntimeError('T9 mount changed during preflight')
        volume(root, limit)
        project = directory('EECE5554', root, True)
        bags = directory('rosbag2', project, True)
        if os.fstat(bags).st_dev != os.fstat(root).st_dev:
            raise RuntimeError('Destination is not on T9')
        fcntl.flock(bags, fcntl.LOCK_EX | fcntl.LOCK_NB)
        tag = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        name = f'G1_course_{mode}_{tag}_{secrets.token_hex(3)}'
        os.mkdir(name, dir_fd=bags)
        run = directory(name, bags)
        os.fchdir(run)
        print(MOUNT / 'EECE5554/rosbag2' / name, flush=True)
        for sub in ('sim62_runs', 'logs', 'logs/kit', 'logs/ros', 'config'):
            Path(sub).mkdir()
        # Every output of either child uses a mount pinned by fd. A vanished
        # /media automount can never reveal a writable root-disk fallback.
        bindings = [(run, '/mnt'), (directory('sim62_runs'), BASE/'sim62_runs'),
                    (directory('logs'), BASE/'sim62_logs'), (directory('logs/kit'), SIM/'kit/logs')]
        wrapper = ['bwrap', '--die-with-parent', '--dev-bind', '/', '/']
        for fd, dest in bindings:
            wrapper.extend(['--bind-fd', str(fd), str(dest)])
        wrapper += ['--chdir', '/mnt', '--']
        environment = dict(os.environ, HEADLESS='1', LIVESTREAM='0', G1_PHASE1_SENSORS='1',
                           G1_PHASE3='1', G1_PHASE4='1', G1_PHASE3_CALIBRATION='0',
                           G1_T9_HEADLESS_RTX='1', G1_PHASE1_EVIDENCE='/mnt', ROS_DOMAIN_ID='81',
                           ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_LOG_DIR='/mnt/logs/ros',
                           RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ISAAC_SIM_DIR_62=str(SIM),
                           PYTHONOPTIMIZE='0', PYTHONDONTWRITEBYTECODE='1', PYTHONUNBUFFERED='1')
        sim_args = [str(BASE/'sim62/sensors_phase1/run.sh'), '--scenario', 'course',
                    '--viz', 'none', '--livestream', '0', '--experience',
                    str(LAB/'apps/isaaclab.python.headless.rendering.kit'),
                    '--real-time', '--speed', '0.3', '--stair-speed', '0.3',
                    '--turn-speed', '1.0', '--max-seconds', str(seconds)]
        rec_args = [str(PHASE/'record.sh'), '/mnt/bag']
        sources = [PHASE/'record.sh', PHASE/'qos.yaml', PHASE/'acquisition.py',
                   BASE/'phase3/Mid360Approx.usda', BASE/'phase3/ground_truth.py',
                   BASE/'sim62/sensors_phase1/rig.usda', BASE/'sim62/sensors_phase1/graph.py',
                   BASE/'sim62/sensors_phase1/run.sh', BASE/'course_controller.py',
                   BASE/'sim62/course_cfg.py', BASE/'sim62/joint_order.json', BASE.parent/'course_route.json',
                   BASE.parents[1]/'recording_reference.json', PHASE/'verify.py', PHASE/'check_course_playback.py', Path(__file__).resolve()]
        for src in sources:
            shutil.copyfile(src, Path('config') / src.name)
        write_json('config/recording.json', dict(mode=mode, mount=mount, uuid=UUID,
                   simulation=sim_args, recorder=rec_args, sim_version=(SIM/'VERSION').read_text().strip(),
                   ros_domain=81, headless=True, initial_required_gib=limit, stop_below_gib=4))
        def spawn(args, log):
            with Path('logs', log).open('xb') as sink:
                return subprocess.Popen(wrapper + args, env=environment, pass_fds=tuple(fd for fd,_ in bindings),
                                        stdin=subprocess.DEVNULL, stdout=sink, stderr=subprocess.STDOUT,
                                        start_new_session=True)

        def alive():
            volume(root, 4)

        sim = rec = worker = None
        status = {'mode': mode, 'stage': 'recording', 'verified': False}
        write_json('status.json', status)
        try:
            # Signal the recorder itself so bwrap can reap it after metadata is flushed.
            rec = spawn(['bash', '-c', 'echo $$ > logs/recorder.pid; exec "$@"', 'rec', *rec_args], 'record.log')
            deadline = time.monotonic() + 25
            while 'waiting for /clock' not in Path('logs/record.log').read_text(errors='replace'):
                alive()
                if rec.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Recorder not ready; inspect logs/record.log')
                time.sleep(.25)
            sim = spawn(sim_args, 'simulation.log')
            deadline = time.monotonic() + (360 if mode == 'smoke' else 5400)
            while sim.poll() is None:
                alive()
                if rec.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Recorder stopped early or wall time limit reached')
                time.sleep(.4)
            if rec.poll() is not None:
                raise RuntimeError('Recorder stopped before flush')
            recorder_pid = int(Path('logs/recorder.pid').read_text())
            if os.getpgid(recorder_pid) != rec.pid:
                raise RuntimeError('Recorder process group changed')
            os.kill(recorder_pid, signal.SIGINT)
            rec.wait(timeout=45)
            if rec.returncode != 0:
                raise RuntimeError(f'Recorder exit {rec.returncode}')
            rec = None
            alive()
            runs = list(Path('sim62_runs').glob('*/run.json'))
            if len(runs) != 1:
                raise RuntimeError('Missing unique simulation report')
            report = json.loads(runs[0].read_text())
            status.update(sim_exit=sim.returncode, route_status=report['status'])
            if sim.returncode and not (mode == 'smoke' and sim.returncode == 1
                                       and report['status'] == 'TIME_LIMIT_INCOMPLETE'):
                raise RuntimeError('Simulation exited unsuccessfully')
            # Preserve the original data and make the verification path portable.
            Path('run_directory.txt').write_text(str(runs[0].parent) + '\n')
            status['stage'] = 'validation'
            write_json('status.json', status)
            commands = [('verification.log', ['/usr/bin/python3', '-B', str(PHASE/'verify.py'), '.', mode])]
            if mode == 'smoke':
                commands.append(('playback.log', ['/usr/bin/python3', '-B', str(PHASE/'check_course_playback.py')]))
            for log, args in commands:
                worker = spawn(['bash','-c','source /opt/ros/jazzy/setup.bash && exec "$@"','ros',*args], log)
                while worker.poll() is None:
                    alive()
                    time.sleep(.5)
                if worker.returncode:
                    raise RuntimeError(f'{log}: exit {worker.returncode}')
                worker = None
            status.update(stage='complete', verified=True)
            # Hash in chunks, monitoring capacity and mount even for a full-length bag.
            with Path('SHA256SUMS').open('x') as sums:
                for path in sorted(Path('.').rglob('*')):
                    if path.is_file() and path.name not in ('SHA256SUMS','status.json'):
                        digest = hashlib.sha256()
                        with path.open('rb') as data:
                            while chunk := data.read(16 << 20):
                                alive()
                                digest.update(chunk)
                        sums.write(f'{digest.hexdigest()}  {path}\n')
            write_json('status.json', status)
        except BaseException as error:
            status.update(stage='aborted', verified=False, error=repr(error))
            try:
                write_json('status.json', status)
            except OSError:
                pass
            raise
        finally:
            stop_group(sim if sim and sim.poll() is None else None, signal.SIGTERM)
            stop_group(rec, signal.SIGINT)
            stop_group(worker, signal.SIGTERM)


if __name__ == '__main__':
    opts = argparse.ArgumentParser(description=__doc__)
    opts.add_argument('mode', choices=['smoke','full'])
    def interrupted(signum, frame):
        raise KeyboardInterrupt(f'signal {signum}')
    signal.signal(signal.SIGTERM, interrupted)
    record(opts.parse_args().mode)
