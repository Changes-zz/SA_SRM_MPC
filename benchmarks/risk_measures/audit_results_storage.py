#!/usr/bin/env python3
"""Measure results storage without modifying it; write a reproducible cleanup audit."""
from pathlib import Path
import os
import re
import subprocess

ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT/'results'
OUT = ROOT/'paper_results/risk_comparison/RESULTS_CLEANUP_PLAN.md'
MILESTONES = ('58_fragmented_lidar_geometry_20261129','85_triple_ratio_and_bubble_tuning','88_ab1_neighborhood_and_multiseed','89_risk_measure_comparison','90_multiseed_and_stress_comparison','91_occlusion_risk_comparison')
CALLER_ROOTS = ('tools','sa_srm_mpc_ros','sa_srm_mpc_gazebo','integration','mpc','risk','prediction')

def main():
    tracked=set(subprocess.check_output(['git','ls-files','-z','--','results'],cwd=ROOT).decode().split('\0'))
    entries=sorted(RESULTS.iterdir()); sizes={}; counts={}; heavy={}; trial_jsonl={}
    for entry in entries:
        files = [entry] if entry.is_file() else [Path(base)/n for base,ds,fs in os.walk(entry,followlinks=False) for n in fs]
        sizes[entry.name]=sum(p.lstat().st_size for p in files if not p.is_symlink())
        counts[entry.name]=len(files)
        heavy[entry.name]=sum(p.lstat().st_size for p in files if not p.is_symlink() and p.suffix.lower() in ('.jsonl','.log','.mp4','.gif'))
        trial_jsonl[entry.name]=sum(p.lstat().st_size for p in files if not p.is_symlink() and p.suffix.lower()=='.jsonl' and 'trials' in p.relative_to(RESULTS).parts)
    refs={e.name:[] for e in entries}
    for directory in CALLER_ROOTS:
        base=ROOT/directory
        for path in base.rglob('*') if base.exists() else []:
            if not path.is_file() or path.is_symlink() or path.suffix not in ('.py','.sh','.bash','.yaml','.yml','.xml','.launch','.md','.json'): continue
            try: content=path.read_text(errors='ignore')
            except OSError: continue
            for name in refs:
                if name in content: refs[name].append(str(path.relative_to(ROOT)))
    is_tracked=lambda n:any(x=='results/'+n or x.startswith('results/'+n+'/') for x in tracked)
    category=lambda n: 'Core milestone' if n in MILESTONES else ('Legacy referenced' if refs[n] else 'Redundant process / debugging')
    redundant=[e.name for e in entries if category(e.name)=='Redundant process / debugging']
    total=sum(sizes.values()); raw=sum(heavy.values()); strip=sum(trial_jsonl[n] for n in sizes if n in MILESTONES)
    gb=lambda n:f'{n/1e9:.6f}'
    lines=['# Results storage cleanup audit','','Read-only measurement: no files in results/ were changed. Sizes are logical file bytes (decimal MB and GB), excluding symlink targets; counts include symlinks. Git status means at least one currently tracked path under the entry. References are literal entry-name matches in source/config scripts under the seven requested trees; dynamically constructed paths may be missed.','',f'Total: **{sum(counts.values()):,} files, {gb(total)} GB**. Raw .jsonl/.log/.mp4/.gif: **{gb(raw)} GB**; all other files (including summaries, configs, code and other artifacts): **{gb(total-raw)} GB**. These categories are extension-based, not a claim that all remaining files are lightweight.','', '## Inventory','','| Entry | Files | MB | Git tracked | Category | Exact callers |','|---|---:|---:|---|---|---|']
    for e in entries:
        n=e.name; callers=', '.join('`'+v+'`' for v in sorted(refs[n])) or '—'
        lines.append(f'| `{n}` | {counts[n]:,} | {sizes[n]/1e6:.6f} | {"yes" if is_tracked(n) else "no"} | {category(n)} | {callers} |')
    lines += ['', '## Core milestones','', '- `85_triple_ratio_and_bubble_tuning`: AB1 final parameter tuning.', '- `88_ab1_neighborhood_and_multiseed`: AB1 neighborhood and four-scenario multiseed verification.', '- `89_risk_measure_comparison`, `90_multiseed_and_stress_comparison`, and upcoming `91_occlusion_risk_comparison`: raw Gazebo evidence comparing five risk-measure baselines against SA_SRM_MPC. Reusable code is in `benchmarks/risk_measures/`; lightweight publication output belongs in `paper_results/risk_comparison/`.', '- `58_fragmented_lidar_geometry_20261129`: optional historical baseline, superseded by AB1.', '', 'The inventory lists legacy tool-referenced entries and their exact literal callers. Review references and any dynamic paths before removal. All tracked historical files are preserved in Git commit `9cc91d38` to the extent they existed in that commit; untracked files require separate backup.', '', '## Reversible options', '', f'**Option A:** archive the {len(redundant)} redundant process/debug entries outside the repository, verify the archive, then use `git rm -r` for their tracked paths in a separate cleanup commit. Estimated logical working-tree reduction: **{gb(sum(sizes[n] for n in redundant))} GB**; repository object storage remains. Referenced entries and milestones stay.', '', f'**Option B:** archive every non-milestone entry externally, then back up and remove only `.jsonl` files beneath `trials/` within milestone entries while retaining their other files. Estimated logical working-tree reduction: **{gb(sum(sizes[n] for n in sizes if n not in MILESTONES)+strip)} GB** ({gb(strip)} GB is milestone trial JSONL). This option also removes legacy-referenced entries: inspect the callers first. Keep summaries, CSV, JSON, Markdown and figures in retained milestones. Both options require verified external backups; neither has been executed.', '', 'These are logical-byte reductions, not guaranteed physical disk reclamation; compression, sparse files, hard links, Git objects and filesystem allocation affect actual savings.']
    OUT.parent.mkdir(parents=True,exist_ok=True); OUT.write_text('\n'.join(lines)+'\n'); print(f'Wrote {OUT}; {len(entries)} entries, {gb(total)} GB')
if __name__=='__main__': main()
