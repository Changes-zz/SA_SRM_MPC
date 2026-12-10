"""Run mandatory gates with source precedence explicitly pinned to the experiment."""
import sys,json
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[1];SRC=OUT/'experiment_src'
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(SRC))
import mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.srm_shadow
for module in (mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.srm_shadow):
 assert Path(module.__file__).resolve().is_relative_to(SRC),module.__file__
if __name__ == '__main__':
    import pytest
    paths=[OUT/'tests/test_nonuniform_grid.py',ROOT/'sa_srm_mpc_ros/test/test_core.py',ROOT/'sa_srm_mpc_ros/test/test_srm_shadow.py',
     ROOT/'tests/test_escape_terminal_seeds.py',ROOT/'tests/test_condensed_dynamic.py']
    code=pytest.main(['-q',*[str(p) for p in paths]])
    if not code:(OUT/'gates_passed.json').write_text(json.dumps({'mandatory_gates_passed':True,'source_root':str(SRC)})+'\n')
    sys.exit(code)
