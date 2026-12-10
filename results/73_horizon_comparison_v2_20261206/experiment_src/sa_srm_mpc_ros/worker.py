"""One running solve plus one replaceable request; all process management off timer."""
import hashlib
from dataclasses import replace
import multiprocessing as mp
import queue
import sys
import threading
import time
from pathlib import Path

from .core import Result


def stage1_solve(request, root):
    # Explicit root; never select an MPC module from an unrelated overlay.
    root = Path(root).resolve(strict=True)
    if not (root / 'mpc' / 'mpc_solver.py').is_file() or not (root / 'config.yaml').is_file():
        raise ValueError('invalid Stage 1 root')
    sys.path.insert(0, str(root))
    from settings import Config
    from mpc.analytic_solver import AnalyticMPCSolver
    config = Config.load(root / 'config.yaml')
    s = request.state
    # Cold start remains intentional: rejected or overridden plans cannot seed later solves.
    result = AnalyticMPCSolver(config).solve((s.x, s.y, s.yaw, s.v), request.goal, request.previous,
                                             allow_negative_initial=True)
    return Result(request, result.accepted, result.solver_success, float(result.controls[0, 0]),
                  float(result.controls[0, 1]), result.solve_seconds, result.status, result.message,
                  tuple(tuple(float(x) for x in row) for row in result.predicted_states),
                  nfev=result.nfev, njev=result.njev,
                  costs=(('goal', float(result.goal_cost)), ('control', float(result.control_cost)),
                         ('risk', 0.), ('slack', 0.), ('total', float(result.objective))),
                  controls=tuple(tuple(float(x) for x in row) for row in result.controls[:getattr(request, 'plan_steps', 3)]))


_srm_engine = None


def _preload_stage4(root, integration_digest=None):
    """Import, construct, and warm up Stage 4 ShadowEngine inside the child process."""
    global _srm_engine
    root = Path(root).resolve(strict=True)
    if _srm_engine is None:
        digest = hashlib.sha256((root/'integration_config.yaml').read_bytes()).hexdigest()
        if integration_digest is not None and digest != integration_digest:
            raise ValueError('Stage 4 configuration changed; restart required')
        sys.path.insert(0, str(root))
        from .srm_shadow import ShadowEngine
        _srm_engine = ShadowEngine(root/'integration_config.yaml')
        dt = float(_srm_engine.config['model']['dt'])
        obs = {
            'id': '_warmup', 'frame': 'world', 'stamp': 1., 'valid': True,
            'valid_until': 2., 'acceleration_std': float(_srm_engine.config['filter']['acceleration_std']),
            'forecast_dt': dt, 'mean': [5., 5., 0., 0.],
            'covariance': [[.01 if i == j else 0. for j in range(4)] for i in range(4)],
        }
        _srm_engine.solve({
            'state': [0., 0., 0., 0.], 'stamp': 1., 'goal': (1., 0.),
            'previous': (0., 0.), 'speed_limit': _srm_engine.maximum_speed,
            'obstacles': (obs,), 'seed': int(_srm_engine.config['simulation']['sampling_seed']),
        })
        _srm_engine.solver.seed_solver._last_controls = None
        _srm_engine.solver.last_slack = None
    return _srm_engine


def stage4_solve(request, root):
    """Reuse one Stage 4 instance in the existing isolated worker process."""
    started = time.monotonic()
    engine = _preload_stage4(root, request.integration_digest)
    s = request.state
    budget = request.solve_budget
    if request.stamp_basis == 'lidar_scan' and budget is not None:
        # Queueing/import time consumes the submission-time freshness budget.
        budget = max(.001, budget-max(0., time.monotonic()-request.submitted))
    out = engine.solve({'state': [s.x, s.y, s.yaw, s.v], 'stamp': s.stamp,
        'goal': request.goal, 'previous': request.previous, 'speed_limit': request.speed_limit,
        'solve_budget': budget, 'static_obstacles': request.static_obstacles,
        'stamp_basis': request.stamp_basis, 'expected_acceleration_std': request.expected_acceleration_std,
        'fixed_frame': request.fixed_frame, 'obstacles': request.obstacles, 'seed': engine.config['simulation']['sampling_seed'] + request.plan_id})
    controls = tuple(tuple(float(x) for x in row) for row in out['controls'][:getattr(request, 'plan_steps', 3)])
    usable = out['solver_success'] or (out['accepted'] and out['fallback_reason'] in ('budget_candidate', 'escape_candidate'))
    return Result(request, out['accepted'], usable, controls[0][0], controls[0][1],
        time.monotonic()-started, status=out['status'], message=out['message'],
        predicted=tuple(tuple(float(x) for x in row) for row in out['states']), controls=controls,
        solver_success=out['solver_success'], solver_elapsed=out.get('solve_seconds'),
        decision_variables=out.get('decision_variables'),
        cost_terms=tuple((key, float(out[key])) for key in (
            'total_cost', 'goal_cost', 'control_cost', 'weighted_risk_cost', 'slack_cost',
            'dynamic_slack_cost', 'static_slack_cost') if key in out),
        sigma_end=tuple(out.get('sigma_end', ())), clearance_end=tuple(out.get('clearance_end', ())),
        theta_end=tuple(out.get('theta_end', ())),
        homotopy=out.get('homotopy'),
        sigma=tuple(tuple(float(x) for x in row) for row in out.get('sigma', ())),
        risk_cost=float(out['risk_cost']), theta=tuple(tuple(float(x) for x in row) for row in out['theta']),
        fallback_reason=out['fallback_reason'], raw_violation=out['raw_violation'],
        first_step_slack=out['first_step_slack'], iterations=out['iterations'], warm_started=out['warm_started'],
        costs=tuple((key, float(value)) for key, value in out.get('costs', {}).items()))


def _child(conn, solver, root, config_digest, integration_digest=None, preload=False):
    try:
        if preload:
            try:
                if config_digest is not None:
                    current = hashlib.sha256((Path(root) / 'config.yaml').read_bytes()).hexdigest()
                    if current != config_digest:
                        raise ValueError('Stage 1 configuration changed; restart required')
                if solver is stage4_solve or integration_digest is not None:
                    _preload_stage4(root, integration_digest)
                conn.send(('ready', True, ''))
            except Exception as exc:
                conn.send(('ready', False, str(exc)))
                return
        startup_error = None
        if not preload and config_digest is not None:
            current = hashlib.sha256((Path(root) / 'config.yaml').read_bytes()).hexdigest()
            if current != config_digest:
                startup_error = 'Stage 1 configuration changed; restart required'
        while True:
            request = conn.recv()
            start = time.monotonic()
            try:
                if startup_error:
                    raise ValueError(startup_error)
                result = solver(request, root)
            except Exception as exc:
                result = Result(request, False, False, 0., 0., time.monotonic()-start, -1, str(exc))
            result = replace(result, worker_started=start, worker_finished=time.monotonic())
            conn.send(result)
    except (EOFError, BrokenPipeError, OSError):
        pass
    finally:
        conn.close()


def _replace(q, value):
    try:
        q.put_nowait(value)
    except queue.Full:
        try:
            q.get_nowait()
        except queue.Empty:
            pass
        try:
            q.put_nowait(value)
        except queue.Full:
            pass


def _cleanup_child(process, conn):
    if process is not None:
        if process.is_alive():
            process.terminate()
            process.join(timeout=0.1)
            if process.is_alive():
                process.kill()
                process.join(timeout=0.1)
    if conn is not None:
        try:
            conn.close()
        except OSError:
            pass


class SolverWorker:
    def __init__(self, root, timeout=0.5, solver=stage1_solve, config_digest=None,
                 integration_digest=None, preload=None, preload_timeout=10.0):
        self.root, self.timeout, self.solver = root, timeout, solver
        self.config_digest, self.integration_digest = config_digest, integration_digest
        self.preload = (solver is stage4_solve or integration_digest is not None) if preload is None else bool(preload)
        self.preload_timeout = preload_timeout
        self.requests, self.results = queue.Queue(maxsize=1), queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.ready_event = threading.Event()
        self._preload_error = None
        if not self.preload:
            self.ready_event.set()
        self.thread = threading.Thread(target=self._manage, daemon=True, name='mpc-worker-manager')
        self.thread.start()

    def ready(self):
        return self.ready_event.is_set() and self._preload_error is None

    def wait_ready(self, timeout=None):
        limit = self.preload_timeout if timeout is None else timeout
        if not self.ready_event.wait(limit):
            raise TimeoutError('MPC worker preload timed out')
        if self._preload_error is not None:
            raise RuntimeError(self._preload_error)
        return True

    def submit(self, request):
        _replace(self.requests, request)

    def poll(self):
        try:
            return self.results.get_nowait()
        except queue.Empty:
            return None

    def close(self):
        # Never joins from a ROS callback. The manager terminates the child.
        self.stop_event.set()

    def _start_child(self, ctx):
        parent, child = ctx.Pipe()
        process = ctx.Process(
            target=_child,
            args=(child, self.solver, self.root, self.config_digest, self.integration_digest, self.preload),
            daemon=True,
        )
        process.start()
        child.close()
        if self.preload:
            deadline = time.monotonic() + self.preload_timeout
            while not self.stop_event.is_set() and time.monotonic() < deadline:
                if parent.poll(0.02):
                    kind, ok, err = parent.recv()
                    if kind != 'ready' or not ok:
                        _cleanup_child(process, parent)
                        raise RuntimeError(err or 'worker preload failed')
                    break
                if not process.is_alive():
                    _cleanup_child(process, parent)
                    raise EOFError('worker exited during preload')
            else:
                _cleanup_child(process, parent)
                if self.stop_event.is_set():
                    return None, None
                raise TimeoutError('worker preload timed out')
        return process, parent

    def _manage(self):
        ctx = mp.get_context('spawn')
        process = conn = None
        try:
            if self.preload:
                try:
                    process, conn = self._start_child(ctx)
                except Exception as exc:
                    self._preload_error = str(exc)
                    self.ready_event.set()
                    return
                self.ready_event.set()
            while not self.stop_event.is_set():
                try:
                    req = self.requests.get(timeout=0.02)
                except queue.Empty:
                    continue
                if process is None or not process.is_alive():
                    _cleanup_child(None, conn)
                    conn = process = None
                    try:
                        process, conn = self._start_child(ctx)
                    except (EOFError, BrokenPipeError, OSError, RuntimeError, TimeoutError) as exc:
                        _replace(self.results, Result(req, False, False, 0., 0., 0., -1, str(exc)))
                        continue
                    if process is None:
                        break
                try:
                    conn.send(req)
                    deadline = time.monotonic() + self.timeout
                    while not self.stop_event.is_set() and time.monotonic() < deadline:
                        if conn.poll(0.01):
                            result = conn.recv()
                            _replace(self.results, replace(result, parent_received=time.monotonic()))
                            break
                        if not process.is_alive():
                            raise EOFError('worker exited')
                    else:
                        if not self.stop_event.is_set():
                            _replace(self.results, Result(req, False, False, 0., 0., self.timeout, -1, 'worker timeout'))
                        _cleanup_child(process, conn)
                        conn = process = None
                except (EOFError, BrokenPipeError, OSError) as exc:
                    _replace(self.results, Result(req, False, False, 0., 0., 0., -1, str(exc)))
                    _cleanup_child(process, conn)
                    conn = process = None
        finally:
            _cleanup_child(process, conn)
