"""Build isolated controller roots; never write to upstream source files."""
from pathlib import Path
import shutil
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SOURCE = HERE / 'configs' / 'AB1_synergy_mid'
DEST = HERE / 'mpc_roots'
LINKS = ('mpc', 'prediction', 'risk', 'environment', 'sa_srm_mpc_gazebo', 'sa_srm_mpc_ros', 'settings.py')
BASELINES = {
    'Zhu2019_CC_MPC': dict(method='zhu2019', delta=.03, d_min=0., potential_weight=.6, potential_lambda=10., potential_buffer=1.4),
    'Groot2021_S_MPCC': dict(method='groot2021', epsilon=.0111, beta=1e-6, s_bar=20, removal_count=50, checked_constraints=150, sample_size=53050, polygon_range=3., d_min=0., boundary_weight=.5, boundary_buffer=.2),
    'Hakobyan2019_CVaR_MPC': dict(method='hakobyan2019', alpha=.95, delta=.02, sample_count=64, d_min=0.),
    'Hakobyan2023_DR_MPC': dict(method='hakobyan2023', alpha=.95, theta=.01, r_s=.01, delta_ratio=.01),
    'Hakobyan2023_DR_MPC_a80': dict(method='hakobyan2023', alpha=.8, theta=.05, r_s=.01, delta_ratio=.01),
}

ABLATIONS = {
    'SRM_Fixed_Low': {'theta_min': 0.0, 'theta_max': 0.0},
    'SRM_Fixed_High': {'theta_min': 5.0, 'theta_max': 5.0},
    'SA_SRM_NoClosing': {'kappa': 0.0},
}

def link(path, target):
    if path.is_symlink():
        path.unlink()
    elif path.exists():
        raise RuntimeError('refusing to replace non-symlink ' + str(path))
    path.symlink_to(target, target_is_directory=target.is_dir())

def build():
    DEST.mkdir(parents=True, exist_ok=True)
    for name in ['SA_SRM_MPC', *BASELINES, *ABLATIONS]:
        root = DEST / name
        root.mkdir(exist_ok=True)
        shutil.copyfile(SOURCE / 'config.yaml', root / 'config.yaml')
        original = (SOURCE / 'integration_config.yaml').read_text()
        if name == 'SA_SRM_MPC' or name in ABLATIONS:
            if name in ABLATIONS:
                data = yaml.safe_load(original)
                for key, value in ABLATIONS[name].items():
                    data['loss' if key == 'kappa' else 'risk'][key] = value
                original = yaml.safe_dump(data, sort_keys=False)
            (root / 'integration_config.yaml').write_text(original)
            link(root / 'integration', REPO / 'integration')
        else:
            if original.count('  weight: 0.6\n') != 1:
                raise RuntimeError('unexpected source risk weight')
            text = original.replace('  weight: 0.6\n', '  weight: 0.0\n')
            (root / 'integration_config.yaml').write_text(text + yaml.safe_dump({'baseline': BASELINES[name]}, sort_keys=False))
            package = root / 'integration'
            if package.is_symlink():
                raise RuntimeError('baseline integration must be a real directory')
            package.mkdir(exist_ok=True)
            (package / '__init__.py').write_text('')
            preamble = ('import sys\nfrom pathlib import Path\n'
                        'sys.path.insert(0, str(Path(__file__).resolve().parents[3]))\n')
            (package / 'settings.py').write_text(preamble + 'from risk_baselines.repo import settings as _source\nload_config = _source.load_config\nserializable_config = _source.serializable_config\n')
            (package / 'evaluation.py').write_text(preamble + 'from risk_baselines.repo import evaluation as _source\nglobals().update({k: v for k, v in vars(_source).items() if not k.startswith("_")})\n')
            (package / 'solver.py').write_text(preamble + 'from risk_baselines.repo import solver as _source\nglobals().update({k: v for k, v in vars(_source).items() if not k.startswith("_")})\nfrom risk_baselines.common_solver import BaselineIntegratedSolver as IntegratedSolver\n')
        for item in LINKS:
            link(root / item, REPO / item)
        print(name)

if __name__ == '__main__':
    build()
