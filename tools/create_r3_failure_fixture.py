"""Temporary Stage 4 test fixture that forces one solver failure on request."""
import argparse
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
INJECTION = '''
# TEST COPY ONLY: turn one completed Stage 4 result into a solver failure.
from pathlib import Path as _FaultPath
_original_srm_solve = IntegratedSolver.solve
def _injected_srm_solve(self, *args, **kwargs):
    result = _original_srm_solve(self, *args, **kwargs)
    marker = _FaultPath(__file__).resolve().parents[1] / 'inject_solver_failure'
    if marker.exists():
        marker.unlink()
        result.accepted = False
        result.solver_success = False
        result.fallback_reason = 'injected_solver_failure'
        result.message = 'injected explicit Stage 4 solver failure'
    return result
IntegratedSolver.solve = _injected_srm_solve
'''


def main():
    p = argparse.ArgumentParser(); p.add_argument('directory'); args = p.parse_args()
    out = Path(args.directory).resolve()
    if not out.is_relative_to(Path('/tmp')) or out == Path('/tmp'):
        raise ValueError('fixture must be a new directory inside /tmp')
    out.mkdir(parents=True, exist_ok=False)
    for name in ('config.yaml', 'integration_config.yaml', 'settings.py'):
        shutil.copy2(ROOT/name, out/name)
    for name in ('mpc', 'integration', 'prediction', 'risk', 'environment'):
        shutil.copytree(ROOT/name, out/name, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    with (out/'integration/solver.py').open('a') as stream: stream.write(INJECTION)
    print(out)


if __name__ == '__main__': main()
