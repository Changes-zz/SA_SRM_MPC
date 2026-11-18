"""Create a temporary Stage 1 copy that returns one injected solver failure.

For isolated Gazebo tests only. No project algorithm files are modified.
"""
import argparse
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
INJECTION = '''
# TEST COPY ONLY: inject one explicit unsuccessful solver result.
from pathlib import Path as _TestPath
_test_original_solve = AnalyticMPCSolver.solve
def _test_injected_solve(self, *args, **kwargs):
    result = _test_original_solve(self, *args, **kwargs)
    marker = _TestPath(__file__).resolve().parents[1] / 'inject_solver_failure'
    if marker.exists():
        marker.unlink()
        result.accepted = False
        result.solver_success = False
        result.message = 'injected explicit solver failure'
    return result
AnalyticMPCSolver.solve = _test_injected_solve
'''

def main():
    parser = argparse.ArgumentParser(); parser.add_argument('directory'); args = parser.parse_args()
    out = Path(args.directory).resolve()
    if not out.is_relative_to(Path('/tmp')) or out == Path('/tmp'):
        raise ValueError('fixture must be a new directory inside /tmp')
    out.mkdir(parents=True, exist_ok=False)
    for name in ('config.yaml', 'settings.py'):
        shutil.copy2(ROOT / name, out / name)
    shutil.copytree(ROOT/'mpc', out/'mpc', ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    with (out/'mpc/analytic_solver.py').open('a') as stream:
        stream.write(INJECTION)
    print(out)

if __name__ == '__main__':
    main()
