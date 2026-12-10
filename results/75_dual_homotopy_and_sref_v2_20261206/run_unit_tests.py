from pathlib import Path
import sys, pytest
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(OUT/'experiment_src'))
if __name__ == '__main__':
 sys.exit(pytest.main(['-q',str(ROOT/'tests'),str(ROOT/'sa_srm_mpc_ros/test'), '--ignore='+str(ROOT/'sa_srm_mpc_ros/test/test_r3_closed_loop.py'),str(OUT/'tests/test_r3_closed_loop.py')]))
