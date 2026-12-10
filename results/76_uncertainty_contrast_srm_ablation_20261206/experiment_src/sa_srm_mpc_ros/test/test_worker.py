import os
import time
from pathlib import Path

from sa_srm_mpc_ros.core import Request, Result, State, Supervisor
from sa_srm_mpc_ros.worker import SolverWorker, stage1_solve


def hanging_solver(request, root):
    time.sleep(5)
    return Result(request, True, True, .5, 0., 5.)


def crashing_solver(request, root):
    os._exit(3)


def immediate_solver(request, root):
    return Result(request, True, True, .5, 0., .001)


def request(i=1):
    return Request(i, 0, 0, State(1., 10., 0., 0., 0., 0.), (1., 0.), (0., 0.), time.monotonic())


def wait_result(worker, timeout=4.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = worker.poll()
        if result is not None:
            return result
        time.sleep(.01)
    raise AssertionError('worker did not report result')


def test_hung_worker_does_not_block_controller_and_reports_timeout():
    worker = SolverWorker('.', timeout=.3, solver=hanging_solver)
    try:
        worker.submit(request())
        sup = Supervisor()
        start = time.monotonic()
        for i in range(1000):
            assert sup.tick(1.+i*.00001, 10.+i*.00001) == (0., 0.)
        assert time.monotonic()-start < .25
        result = wait_result(worker)
        assert not result.accepted and 'timeout' in result.message
    finally:
        worker.close()


def test_crashed_worker_reports_failure():
    worker = SolverWorker('.', timeout=1., solver=crashing_solver)
    try:
        worker.submit(request())
        assert not wait_result(worker).accepted
    finally:
        worker.close()


def test_bounded_latest_request_replaces_older():
    worker = SolverWorker('.', timeout=.3, solver=hanging_solver)
    try:
        worker.submit(request(1))
        deadline = time.monotonic() + 1.0
        while not worker.requests.empty() and time.monotonic() < deadline:
            time.sleep(.005)
        assert worker.requests.empty()
        worker.submit(request(2))
        worker.submit(request(3))
        assert worker.requests.qsize() <= 1
        first = wait_result(worker)
        second = wait_result(worker)
        assert (first.request.plan_id, second.request.plan_id) == (1, 3)
    finally:
        worker.close()


def test_real_stage1_solver_boundary():
    root = Path(__file__).resolve().parents[2]
    result = stage1_solve(request(), str(root))
    assert result.request.plan_id == 1
    assert result.accepted and result.success
    assert len(result.predicted) == 21


def hang_first_solver(request, root):
    if request.plan_id == 1:
        time.sleep(5)
    return Result(request, True, True, .5, 0., .001)


def test_worker_restarts_after_timeout():
    worker = SolverWorker('.', timeout=.5, solver=hang_first_solver)
    try:
        worker.submit(request(1))
        assert not wait_result(worker).accepted
        worker.submit(request(2))
        result = wait_result(worker)
        assert result.request.plan_id == 2 and result.accepted
    finally:
        worker.close()


def test_configuration_change_rejects_request():
    root = Path(__file__).resolve().parents[2]
    worker = SolverWorker(str(root), timeout=1., solver=immediate_solver, config_digest='not-the-current-hash')
    try:
        worker.submit(request())
        result = wait_result(worker)
        assert not result.accepted and 'configuration changed' in result.message
    finally:
        worker.close()


def test_hung_worker_cannot_extend_an_already_active_segment():
    from sa_srm_mpc_ros.core import Result
    sup = Supervisor()
    sup.observe_clock(1., 10.)
    sup.set_state(State(1., 10., 0., 0., 0., 0.4))
    req = sup.request(1., 10., (1., 0.))
    assert sup.accept(Result(req, True, True, .5, .2, .01), 1., 10.01)
    assert sup.tick(1.05, 10.05)[0] > 0.
    worker = SolverWorker('.', timeout=.5, solver=hanging_solver)
    try:
        worker.submit(request(2))
        # Old segment expires while solve is still running. Timer remains independent.
        started = time.monotonic()
        assert sup.tick(1.1, 10.1) == (0., 0.)
        assert time.monotonic() - started < .1
        assert not wait_result(worker).accepted
        assert sup.tick(1.15, 10.15) == (0., 0.)
    finally:
        worker.close()
