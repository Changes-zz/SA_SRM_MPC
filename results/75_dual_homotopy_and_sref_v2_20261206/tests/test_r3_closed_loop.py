from dataclasses import replace
from pathlib import Path
import hashlib

import numpy as np
import pytest

from sa_srm_mpc_ros.core import State, Supervisor
from sa_srm_mpc_ros.worker import stage4_solve


ROOT = Path(__file__).resolve().parents[1]/'configs/T2.0_u010'


def test_real_stage4_worker_reuses_solver_and_keeps_prediction_deadline():
    sup = Supervisor(plan_steps=3, command_step=.05, expiry_margin=0.)
    sup.observe_clock(1., 10.)
    sup.set_state(State(1., 10., 0., 0., 0., 0.))
    req = sup.request(1., 10., (1., 0.))
    obs = {'id': 'a', 'frame': 'world', 'stamp': .99, 'valid': True,
           'valid_until': 1.2, 'acceleration_std': .05, 'forecast_dt': .1,
           'mean': [2.5, -1.8, 0., .1], 'covariance': (np.eye(4)*.001).tolist()}
    req = replace(req, obstacles=(obs,), prediction_deadline=1.2, speed_limit=.25,
                  integration_digest=hashlib.sha256((ROOT/'integration_config.yaml').read_bytes()).hexdigest())
    result = stage4_solve(req, str(ROOT))
    assert result.accepted and result.success and result.risk_cost >= 0
    assert len(result.controls) == 3
    # Import and initial solver construction are part of the real worker's
    # deadline; isolate the supervisor contract from this cold-start cost.
    result = replace(result, elapsed=.01)
    assert sup.accept(result, 1.01, 10.01)
    assert sup.plan_end(result) == pytest.approx(1.2)
    assert not sup.accept(replace(result, request=replace(req, plan_id=req.plan_id+1)), 1.11, 10.02)


def test_prediction_end_is_never_rebased_to_robot_plan_end():
    sup = Supervisor(plan_steps=3, state_age=.3, expiry_margin=0.)
    sup.observe_clock(1., 10.)
    sup.set_state(State(1., 10., 0., 0., 0., .1))
    req = replace(sup.request(1., 10., (1., 0.)), prediction_deadline=1.2)
    from sa_srm_mpc_ros.core import Result
    result = Result(req, True, True, .2, 0., .01, controls=((.2, 0.),)*3)
    assert sup.accept(result, 1.01, 10.01)
    assert sup.watchdog(1.2, 10.1)
    assert sup.reason == 'prediction expiry guard'


def test_short_replacement_preserves_only_the_still_valid_old_plan():
    from sa_srm_mpc_ros.core import Result
    sup = Supervisor(plan_steps=3, expiry_margin=0.)
    sup.observe_clock(1., 10.)
    sup.set_state(State(1., 10., 0., 0., 0., .1))
    old_req = replace(sup.request(1., 10., (1., 0.)), prediction_deadline=1.2)
    old = Result(old_req, True, True, .2, 0., .01, controls=((.2, 0.),)*3)
    assert sup.accept(old, 1., 10.01)
    sup.set_state(State(1.1, 10.1, .01, 0., 0., .1))
    new_req = replace(sup.request(1.1, 10.1, (1., 0.)), prediction_deadline=1.2)
    new = replace(old, request=new_req)
    assert not sup.accept(new, 1.11, 10.11)
    assert sup.plan is old and sup.reason == 'replacement too short for lease'
    assert sup.watchdog(1.2, 10.2)
    assert sup.plan is None


def test_line_search_retention_requires_unchanged_predictions_and_original_deadline():
    from sa_srm_mpc_ros.core import Result
    sup = Supervisor(plan_steps=3, state_age=.1, expiry_margin=0.)
    sup.observe_clock(1., 10.)
    sup.set_state(State(1., 10., 0., 0., 0., .1))
    obstacle = {'id': 'a', 'valid': True, 'stamp': 1., 'valid_until': 1.3}
    old_req = replace(sup.request(1., 10., (1., 0.)), obstacles=(obstacle,), prediction_deadline=1.3)
    old = Result(old_req, True, True, .1, .2, .01, controls=((.1, .2), (.2, .3), (.3, .4)))
    assert sup.accept(old, 1.01, 10.01)
    sup.set_state(State(1.1, 10.1, .01, 0., 0., .1))
    req = replace(sup.request(1.1, 10.1, (1., 0.)), obstacles=(obstacle,), prediction_deadline=1.3)
    failed = Result(req, False, False, 0., 0., .02, status=8,
                    fallback_reason='solver_failure', first_step_slack=0.)
    changed = ({**obstacle, 'stamp': 1.01},)
    proof = (old, sup.state, sup.plan_end(old))
    assert not sup.retain_after_linesearch_failure(failed, 1.11, 10.11, changed, .02)
    assert not sup.retain_after_linesearch_failure(replace(failed, first_step_slack=.021), 1.11, 10.11, (obstacle,), .02, *proof)
    assert not sup.retain_after_linesearch_failure(replace(failed, status=-1), 1.11, 10.11, (obstacle,), .02, *proof)
    assert not sup.retain_after_linesearch_failure(replace(failed, fallback_reason='first_step_slack_guard'), 1.11, 10.11, (obstacle,), .02, *proof)
    assert sup.retain_after_linesearch_failure(failed, 1.11, 10.11, changed, .02, *proof)
    assert sup.plan is old and sup.plan_retained and sup.plan_end(old) == pytest.approx(1.3)
    assert sup.control_at(old, 1.11) == (.2, .3)
    assert sup.watchdog(1.3, 10.3) and sup.plan is None and not sup.plan_retained


def test_stage4_worker_preloads_engine_before_first_request():
    import time
    from sa_srm_mpc_ros.worker import SolverWorker, stage4_solve
    digest = hashlib.sha256((ROOT / 'integration_config.yaml').read_bytes()).hexdigest()
    config_digest = hashlib.sha256((ROOT / 'config.yaml').read_bytes()).hexdigest()
    worker = SolverWorker(str(ROOT), timeout=0.5, solver=stage4_solve,
                          config_digest=config_digest, integration_digest=digest)
    try:
        assert worker.wait_ready(timeout=10.0)
        assert worker.ready()
        sup = Supervisor(plan_steps=3, command_step=.05, expiry_margin=0.)
        sup.observe_clock(1., 10.)
        sup.set_state(State(1., 10., 0., 0., 0., 0.))
        obs = {'id': 'a', 'frame': 'world', 'stamp': .99, 'valid': True,
               'valid_until': 1.2, 'acceleration_std': .05, 'forecast_dt': .1,
               'mean': [2.5, -1.8, 0., .1], 'covariance': (np.eye(4) * .001).tolist()}
        req = replace(sup.request(1., 10., (1., 0.)), obstacles=(obs,),
                      prediction_deadline=1.2, speed_limit=.25, integration_digest=digest)
        worker.submit(req)
        deadline = time.monotonic() + 2.0
        result = None
        while time.monotonic() < deadline:
            result = worker.poll()
            if result is not None:
                break
            time.sleep(0.005)
        assert result is not None and result.accepted and result.success
        assert result.elapsed < 0.1
    finally:
        worker.close()


def test_stage4_worker_preload_rejects_mismatched_integration_digest():
    from sa_srm_mpc_ros.worker import SolverWorker, stage4_solve
    config_digest = hashlib.sha256((ROOT / 'config.yaml').read_bytes()).hexdigest()
    worker = SolverWorker(str(ROOT), timeout=0.5, solver=stage4_solve,
                          config_digest=config_digest, integration_digest='bad-digest')
    try:
        with pytest.raises(RuntimeError, match='Stage 4 configuration changed'):
            worker.wait_ready(timeout=5.0)
    finally:
        worker.close()
