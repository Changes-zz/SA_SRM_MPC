import sys
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[1];SRC=OUT/'experiment_src'
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(SRC))
import mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.srm_shadow
for m in (mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.srm_shadow):assert Path(m.__file__).resolve().is_relative_to(SRC)
if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main(['-q',str(ROOT/'tests'),str(ROOT/'sa_srm_mpc_ros/test'),str(OUT/'tests')]))
