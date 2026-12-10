"""Run a frozen paired block serially and retain each attempt and its receipt."""
import argparse
from contextlib import ExitStack
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from check_config_72 import import_check, runtime_env, verify_gate
from prepare_72 import EVALUATOR, EXP67, EXP71, OUT, ROOT, SRC, load, save, sha

sys.path.insert(0, str(ROOT / 'tools/scene_video'))
from view_session import allocate

MARKER = f'SA_EXP72_ROOT={OUT}'.encode()


def owned_processes():
    owned = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            if MARKER not in (proc / 'environ').read_bytes().split(b'\0'):
                continue
            cmd = (proc / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
            if cmd:
                owned.append(dict(pid=int(proc.name), command=cmd.rstrip()))
        except OSError:
            continue
    return owned


def stop(child):
    """Signal the process group and reap its leader, including when it exited first."""
    for sig, limit in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(child.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + limit
        while time.monotonic() < deadline:
            child.poll()
            try:
                os.killpg(child.pid, 0)
            except ProcessLookupError:
                child.wait()
                return
            time.sleep(.05)
    child.wait(timeout=2)


def setup_trial(entry, dest, config, domain, port, manifest):
    scene = entry['scenario']
    dest.mkdir(parents=True)
    save(dest / 'trial_spec.json', entry)
    for name in ('config.yaml', 'integration_config.yaml', 'prediction_config.yaml', 'lidar_config.yaml'):
        shutil.copyfile(config / name, dest / (name if name == 'lidar_config.yaml' else 'mpc_' + name))
    shutil.copyfile(ROOT / 'sa_srm_mpc_gazebo/maps/scene1.txt', dest / 'map.txt')
    shutil.copyfile(EXP71 / 'frozen_source_sha256.json', dest / 'source_sha256.json')
    save(dest / 'trial.json', dict(entry, config_name=entry['variant'], scene='scene1', mode='motion',
         robot_radius_m=.3, speed_limit_mps=.28, dt=.1, horizon=20, horizon_s=2.,
         rtf=1., plan_steps=3, executable_prefix_s=.3, lease_s=.1, solve_budget_s=.15,
         escape_budget_s=.085, max_observation_age_s=.3, max_wall_seconds=90,
         seconds_limit_wall=90, post_goal_seconds=0, control_scheduler='Frozen Exp 71 controller'))
    names = {'crossing': ['r3_a'], 'dual': ['r3_a', 'r3_b'], 'mixed': ['r3_a', 'r3_static']}[scene]
    imp = entry['scan_impairment']
    recorder = [sys.executable, str(SRC / 'scene_tools/moving_lidar_record.py'),
                '--output', str(dest / 'recording.jsonl'), '--names', *names, '--seconds', '160']
    arguments = dict(stage1_root=config, world=EXP67 / 'scene1_rtf10.world', lidar_config=config / 'lidar_config.yaml',
                     scenario=scene, trial_spec=dest / 'trial_spec.json', gazebo_seed=entry['gazebo_seed'],
                     spawn_x=entry['spawn'][0], spawn_y=entry['spawn'][1], spawn_yaw=entry['yaw'],
                     goal_x=entry['goal'][0], goal_y=entry['goal'][1], scan_noise_std=imp['noise_std_m'],
                     scan_delay=imp['delay_sim_s'], scan_seed=imp['seed'], solve_budget=.15, speed_limit=.28,
                     dry_run='false', shadow_mode='false', gui='false', trace_path=dest / 'controller.jsonl')
    simulation = ['ros2', 'launch', 'sa_srm_mpc_gazebo', 'wall_dynamic.launch.py',
                  *(f'{k}:={v}' for k, v in arguments.items())]
    commands = dict(recorder=recorder, simulation=simulation)
    save(dest / 'commands.json', dict(commands=commands, ros_domain=domain, gazebo_port=port,
         manifest_sha256=sha(manifest)))
    return commands


def run_simulation(commands, dest, config, env):
    offset, tail = 0, b''
    trace = dest / 'controller.jsonl'
    started = time.monotonic()
    outcome = 'timed_out'
    try:
        with ExitStack() as stack:
            children = []
            for name, command in commands.items():
                log = stack.enter_context((dest / f'{name}.log').open('x'))
                child = subprocess.Popen(command, cwd=config, env=env, stdout=log,
                                         stderr=subprocess.STDOUT, start_new_session=True)
                stack.callback(stop, child)
                children.append(child)
            while time.monotonic() - started < 90:
                if any(child.poll() is not None for child in children):
                    outcome = 'process_exited'
                    break
                if trace.exists():
                    with trace.open('rb') as stream:
                        stream.seek(offset)
                        chunk = tail + stream.read()
                        offset = stream.tell()
                    if b'"event": "goal_reached"' in chunk:
                        outcome = 'goal_reached'
                        break
                    tail = chunk[-100:]
                time.sleep(.25)
    except BaseException as exc:
        save(dest / 'outcome.json', dict(outcome='interrupted', wall_seconds=time.monotonic() - started,
                                        error=repr(exc)))
        raise
    save(dest / 'outcome.json', dict(outcome=outcome, wall_seconds=time.monotonic() - started))


def evaluate(entry, dest, config, env):
    codes = {}
    for name, script, output in (
        ('evaluation', EVALUATOR, 'summary.json'),
        ('posthoc', EXP67 / 'posthoc_metrics.py', 'posthoc_metrics.json'),
    ):
        previous = dest / f'{name}_exit.json'
        if previous.exists():
            codes[f'{name}_exit'] = load(previous)
            continue
        # A prior interrupted runner may have completed this evaluator before
        # writing its exit receipt. Preserve that output and re-evaluate the saved traces.
        if (dest / output).exists():
            archive = dest / f'unreceipted_{output}'
            assert not archive.exists(), archive
            (dest / output).rename(archive)
        with (dest / f'{name}.log').open('a') as log:
            code = subprocess.run([sys.executable, str(script), str(dest)], cwd=config, env=env,
                                  stdout=log, stderr=subprocess.STDOUT).returncode
        save(previous, code)
        codes[f'{name}_exit'] = code
    return {k: entry[k] for k in ('trial_id', 'scenario', 'group', 'seed_id', 'variant')} | load(dest / 'outcome.json') | codes


def run_block(manifest, entries, group, resume):
    from ament_index_python.packages import get_package_prefix

    gate = verify_gate()
    assert sha(manifest) == gate['declared_artifacts'][manifest.name]
    receipt = OUT / f'trial_execution_{group}.jsonl'
    if receipt.exists() and not resume:
        raise FileExistsError(f'{receipt.name} already exists. Use --resume.')
    completed = [json.loads(line) for line in receipt.read_text().splitlines()] if receipt.exists() else []
    assert [r['trial_id'] for r in completed] == [e['trial_id'] for e in entries[:len(completed)]]
    for entry in entries[:len(completed)]:
        assert load(OUT / 'trials' / entry['trial_id'] / 'trial_spec.json') == entry

    env = runtime_env()
    env['CASTOR_EXP_GAZEBO_PLUGIN_PATH'] = str(Path(get_package_prefix('sa_srm_mpc_gazebo')) / 'lib')
    env['AMENT_PREFIX_PATH'] = str(EXP67 / 'launch_overlay') + os.pathsep + env.get('AMENT_PREFIX_PATH', '')
    for variant in sorted({entry['variant'] for entry in entries}):
        import_check(env, OUT / 'configs' / variant)
    assert not owned_processes(), 'Experiment processes already running'
    domain, port, locks = allocate(OUT / 'session_locks')
    try:
        for entry in entries[len(completed):]:
            dest = OUT / 'trials' / entry['trial_id']
            config = OUT / 'configs' / entry['variant']
            trial_env = dict(env, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
                             GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}', GAZEBO_MODEL_DATABASE_URI='',
                             ROS_LOG_DIR=str(dest / 'ros'), GAZEBO_LOG_PATH=str(dest / 'gazebo'),
                             CASTOR_EXP_RTF='1.0', SA_EXP72_ROOT=str(OUT))
            if dest.exists():
                if not resume or load(dest / 'trial_spec.json') != entry:
                    raise FileExistsError(dest)
                if not (dest / 'outcome.json').exists():
                    save(dest / 'outcome.json', dict(outcome='interrupted', wall_seconds=None))
                print('RETAIN', entry['trial_id'], flush=True)
            else:
                commands = setup_trial(entry, dest, config, domain, port, manifest)
                print('START', entry['trial_id'], flush=True)
                run_simulation(commands, dest, config, trial_env)
            result = evaluate(entry, dest, config, trial_env)
            with receipt.open('a') as stream:
                stream.write(json.dumps(result, allow_nan=False) + '\n')
                stream.flush()
                os.fsync(stream.fileno())
            print('DONE', result['trial_id'], result['outcome'], result['evaluation_exit'],
                  result['posthoc_exit'], flush=True)
            assert not owned_processes(), f"Lingering children after {entry['trial_id']}"
        verify_gate()
    finally:
        remaining = owned_processes()
        save(OUT / f'cleanup_{group}.json', dict(clean=not remaining, remaining_owned_children=remaining,
                                                ros_domain=domain, gazebo_port=port))
        for lock in locks:
            lock.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, default=Path('ablation_manifest_nominal.json'))
    parser.add_argument('--resume', action='store_true')
    args = parser.parse_args()
    manifest = (OUT / args.manifest).resolve()
    data = load(manifest)
    group = data['group']
    if group not in ('nominal', 'impaired') or manifest != OUT / f'ablation_manifest_{group}.json':
        parser.error('Use an Experiment 72 preflight-frozen block manifest.')
    with (OUT / 'serial_execution.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run_block(manifest, data['entries'], group, args.resume)


if __name__ == '__main__':
    main()
