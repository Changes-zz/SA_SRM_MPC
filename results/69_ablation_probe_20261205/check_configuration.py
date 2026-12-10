from pathlib import Path
import yaml,sys
P=Path(__file__).resolve().parent
sys.path.insert(0,str(P.parents[1]))
import numpy as np
from risk.monte_carlo import prepare_risk_context
cfg={p.parent.name:yaml.safe_load(p.read_text()) for p in (P/'configs').glob('*/integration_config.yaml')}
assert set(cfg)=={'adaptive','theta0','theta5','no_srm'}
base=cfg['adaptive']
for name in ('theta0','theta5','no_srm'):
 x=yaml.safe_load(yaml.safe_dump(cfg[name]));x['risk'].pop('fixed_theta',None);x['risk']['weight']=base['risk']['weight'];assert x==base
assert cfg['theta0']['risk']['fixed_theta']==0 and cfg['theta5']['risk']['fixed_theta']==5 and cfg['no_srm']['risk']['weight']==0
pred={'mean_states':np.zeros((2,4)), 'cov_states':np.stack([np.eye(4)*.01,np.eye(4)*.04])}
contexts=[prepare_risk_context([pred],64,np.random.default_rng(42),fixed_theta=t) for t in [None,0,5]]
assert all(np.array_equal(contexts[0].samples,c.samples) for c in contexts)
assert np.all(contexts[1].theta==0) and np.all(contexts[2].theta==5)
assert np.allclose(contexts[1].weights,1/64) and not np.allclose(contexts[2].weights,1/64)
print('PASS: isolated config overrides; shared seeded 4D samples; fixed theta and spectral weights')
