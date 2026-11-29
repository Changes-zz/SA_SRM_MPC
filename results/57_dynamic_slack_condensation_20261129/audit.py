"""Verify frozen source, protected modules, and completeness of this batch."""
from pathlib import Path
import argparse
import hashlib
import json

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--require-complete', action='store_true')
    args = parser.parse_args()
    after = json.loads((ROOT / 'after_sha256.json').read_text())
    protected = json.loads((ROOT / 'protected_sources.json').read_text())
    problems = []
    for name, expected in after.items():
        if digest(REPO / name) != expected:
            problems.append('current source differs from after snapshot: ' + name)
    for name, record in protected.items():
        if digest(REPO / name) != record['before']:
            problems.append('protected source changed: ' + name)
    trials = []
    for group, repetitions in [('nominal', 3), ('impaired', 1)]:
        for scene in ['crossing', 'dual', 'mixed', 'occlusion']:
            for rep in range(1, repetitions+1):
                directory = ROOT / group / f'{scene}_{rep:02}'
                source = directory / 'source_sha256.json'
                summary = directory / 'summary.json'
                if not summary.exists():
                    if args.require_complete:
                        problems.append('incomplete trial: ' + str(directory.relative_to(ROOT)))
                    continue
                hashes = json.loads(source.read_text())
                mismatches = [name for name, expected in hashes.items() if digest(REPO / name) != expected]
                if mismatches:
                    problems.append(f'{directory.relative_to(ROOT)} source mismatch: {mismatches}')
                for name in after:
                    if name.startswith(('tests/', 'sa_srm_mpc_ros/test/')):
                        continue
                    if hashes.get(name) != after[name]:
                        problems.append(f'{directory.relative_to(ROOT)} runtime snapshot mismatch: {name}')
                trials.append(dict(trial=str(directory.relative_to(ROOT)), source_files=len(hashes),
                                   matches_current=not mismatches))
    result = dict(completed=len(trials), expected=16, protected_files=len(protected),
                  after_snapshot_files=len(after), trials=trials, problems=problems)
    (ROOT / 'source_audit.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'trials'}, ensure_ascii=False))
    if problems:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
