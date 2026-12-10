from pathlib import Path
import json, os, signal, subprocess, time

root = Path(__file__).resolve().parents[2]
out = Path(__file__).resolve().parent
env = dict(os.environ, SA_VIEW_MPC_ROOT=str(root/'results/85_triple_ratio_and_bubble_tuning/mpc_roots/AB1_synergy_mid'))
with (out/'viewer_retry.log').open('x') as log:
    p = subprocess.Popen(['bash', str(root/'tools/view_gazebo_scene.sh'), 'crossing'],
                         cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT,
                         start_new_session=True)
    try:
        time.sleep(20)
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
        code = p.wait(timeout=35)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGTERM)
        code = p.wait(timeout=10)
        raise
(out/'viewer_retry_result.json').write_text(json.dumps({'exit_code':code}, indent=2)+'\n')
print('viewer exit',code,flush=True)
