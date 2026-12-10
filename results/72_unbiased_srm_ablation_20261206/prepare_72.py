"""Materialize the predeclared Experiment 72 design from frozen inputs."""
import hashlib
import json
from pathlib import Path
import shutil
import sys

sys.dont_write_bytecode = True
OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
EXP67 = OUT.parent / '67_statistical_eval_framework_20261204'
EXP71 = OUT.parent / '71_isolated_engineering_fixes_20261205'
SRC = EXP71 / 'experiment_src'
BASE = EXP71 / 'configs/71_fixed'
VARIANTS = ('adaptive', 'theta0', 'theta5', 'no_srm')
SCENARIOS = ('crossing', 'dual', 'mixed')
GROUPS = ('nominal', 'impaired')
EVALUATOR = EXP67 / 'experiment_src/scene_tools/evaluate_wall_dynamic.py'
POLICY = {
    'order': 'seed_id, scenario, design variant order (adaptive, theta0, theta5, no_srm)',
    'spotlight': 'Require 3+ safe variants and four valid CPA records. Rank by descending circle-gap spread, '
                 'then descending peak-risk spread, then scenario and seed. List every variant in selected cells.',
    'wall_limit_s': 90, 'target_rtf': 1.0,
}


def load(path):
    return json.loads(path.read_text())


def save(path, value):
    pending = path.with_suffix(path.suffix + '.tmp')
    pending.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
    pending.replace(path)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def fingerprint(path):
    return 'link:' + str(path.readlink()) if path.is_symlink() else sha(path)


def check_hashes(directory, expected):
    bad = [name for name, value in expected.items()
           if not (directory / name).exists() or fingerprint(directory / name) != value]
    if bad:
        raise ValueError(f'Hash verification failed in {directory}: {bad}')


def verify_frozen():
    protected_path = EXP67 / 'protected_sha256.json'
    protected = load(protected_path)
    frozen = load(EXP71 / 'frozen_source_sha256.json')
    assert len(protected) == frozen['protected_entries'] == 230
    assert sha(protected_path) == frozen['protected_manifest_sha256']
    check_hashes(ROOT, protected)
    check_hashes(EXP71, frozen['files'])
    check_hashes(EXP67, load(EXP67 / 'frozen_source_sha256.json'))
    assert sha(EXP67 / 'trials_manifest.json') == load(EXP67 / 'manifest_sha256.json')['sha256']
    return {'protected_entries': len(protected), 'exp71_frozen_entries': len(frozen['files']),
            'exp71_source_entries': sum(n.startswith('experiment_src/') for n in frozen['files'])}


def design(group):
    manifest = EXP67 / 'trials_manifest.json'
    cells = sorted((e for e in load(manifest)['entries']
                    if e['group'] == group and e['scenario'] in SCENARIOS and e['seed_id'] in range(4)),
                   key=lambda e: (e['seed_id'], e['scenario']))
    assert [(e['seed_id'], e['scenario']) for e in cells] == [
        (seed, scene) for seed in range(4) for scene in SCENARIOS]
    return dict(schema=1, group=group, source_sha256=sha(manifest), policy=POLICY,
                variants=list(VARIANTS), entries=[
                    dict(e, trial_id=f"{e['trial_id']}_{variant}", variant=variant)
                    for e in cells for variant in VARIANTS])


def integration_text(variant):
    source = (BASE / 'integration_config.yaml').read_text()
    if variant in ('theta0', 'theta5'):
        return source.replace('\nloss:', f'\n  fixed_theta: {variant[-1]}.0\nloss:', 1)
    if variant == 'no_srm':
        return source.replace('  weight: 2.0 # lambda_R', '  weight: 0.0 # lambda_R', 1)
    return source


def main():
    verify_frozen()
    for variant in VARIANTS:
        dest = OUT / 'configs' / variant
        if not dest.exists():
            shutil.copytree(BASE, dest, symlinks=True)
            (dest / 'integration_config.yaml').write_text(integration_text(variant))
    for group in GROUPS:
        path = OUT / f'ablation_manifest_{group}.json'
        if path.exists():
            assert load(path) == design(group), path
        else:
            save(path, design(group))
    print('Declared 48 nominal and 48 impaired trials in separate manifests.')


if __name__ == '__main__':
    main()
