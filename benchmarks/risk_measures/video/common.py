"""Shared defaults for recording and packaging comparison runs."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
METHODS = ('SA_SRM_MPC', 'Zhu2019_CC_MPC', 'Hakobyan2019_CVaR_MPC', 'Hakobyan2023_DR_MPC_a80', 'Groot2021_S_MPCC', 'Hakobyan2023_DR_MPC')
TITLES = ('SA-SRM-MPC (Ours)', 'Zhu2019 (CC-MPC)', 'Hakobyan2019 (CVaR)', 'Hakobyan2023 (DR α=0.80)', 'Groot2021 (S-MPCC)', 'Hakobyan2023 (DR α=0.95)')
SEEDS = {'crossing': 6402, 'dual': 6502, 'mixed': 6604}
CONDITIONS = {'nominal': (0, 0), 'impaired': (.01, .05), 'moderate': (.025, .08), 'stress': (.04, .12)}
DEFAULT_OUTPUT = ROOT / 'results/95_advisor_comparison_videos'

def seeds_arg(value):
    if not value:
        return dict(SEEDS)
    try:
        data = json.loads(value) if value.lstrip().startswith('{') else dict(item.split(':', 1) for item in value.split(','))
        return {str(k): int(v) for k, v in data.items()}
    except (ValueError, TypeError) as exc:
        raise ValueError('Seeds must be JSON or scene:seed pairs') from exc

def lines(path):
    with path.open() as f:
        return [json.loads(line) for line in f if line.strip()]
