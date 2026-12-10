from pathlib import Path
import numpy as np
import pytest
from integration.settings import load_config
from integration.evaluation import CycleProblem
from risk.monte_carlo import prepare_risk_context

ROOT=Path(__file__).resolve().parents[2]


def context(cfg):
    predictions=[{'mean_states':np.tile([2.,0.,0.,0.],(20,1)),
                  'cov_states':np.tile(np.eye(4)[None,:,:]*.001,(20,1,1))} for _ in range(2)]
    return prepare_risk_context(predictions,cfg['model']['sample_count'],np.random.default_rng(1),
        **{k:cfg['risk'][k] for k in ('theta_min','theta_max','sigma_ref')})


def test_radii_increase_clearance_and_risk_independently():
    cfg=load_config(ROOT/'integration_config.yaml'); ctx=context(cfg)
    a=CycleProblem([0,0,0,0],[2,0],[0,0],ctx,cfg,obstacle_radii=[.2,.2])
    b=CycleProblem([0,0,0,0],[2,0],[0,0],ctx,cfg,obstacle_radii=[.2,.5])
    np.testing.assert_allclose(b.clearance[0],a.clearance[0]);np.testing.assert_allclose(b.clearance[1]-a.clearance[1],.3)
    x=np.zeros(2*a.n+2*a.n)
    va,vb=a.evaluate(x),b.evaluate(x)
    assert vb['risk_cost']>va['risk_cost']
    assert np.max(np.abs(vb['gradient']-va['gradient']))>0
    np.testing.assert_allclose(CycleProblem([0,0,0,0],[2,0],[0,0],ctx,cfg).clearance,a.clearance)


@pytest.mark.parametrize('radii', [[.2], [.2,-.1], [.2,float('nan')]])
def test_invalid_radius_rejected(radii):
    cfg=load_config(ROOT/'integration_config.yaml')
    with pytest.raises(ValueError): CycleProblem([0,0,0,0],[2,0],[0,0],context(cfg),cfg,obstacle_radii=radii)
