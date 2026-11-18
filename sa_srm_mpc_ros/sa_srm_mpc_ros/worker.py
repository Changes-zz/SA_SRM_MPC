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
                  nfev=result.nfev, njev=result.njev)


def _child(conn, solver, root, config_digest):
    try:
        while True:
            request = conn.recv()
            start = time.monotonic()
            try:
                if config_digest is not None:
                    current = hashlib.sha256((Path(root) / 'config.yaml').read_bytes()).hexdigest()
                    if current != config_digest:
                        raise ValueError('Stage 1 configuration changed; restart required')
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


class SolverWorker:
    def __init__(self, root, timeout=0.5, solver=stage1_solve, config_digest=None):
        self.root, self.timeout, self.solver, self.config_digest = root, timeout, solver, config_digest
        self.requests, self.results = queue.Queue(maxsize=1), queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._manage, daemon=True, name='mpc-worker-manager')
        self.thread.start()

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

    def _manage(self):
        ctx = mp.get_context('spawn')
        process = conn = None
        try:
            while not self.stop_event.is_set():
                try:
                    req = self.requests.get(timeout=0.02)
                except queue.Empty:
                    continue
                if process is None or not process.is_alive():
                    if conn is not None:
                        conn.close()
                    parent, child = ctx.Pipe()
                    process = ctx.Process(target=_child, args=(child, self.solver, self.root, self.config_digest), daemon=True)
                    process.start()
                    child.close()
                    conn = parent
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
                        process.terminate()
                        process.join(timeout=0.1)
                        if process.is_alive():
                            process.kill()
                            process.join(timeout=0.1)
                        conn.close()
                        conn = process = None
                except (EOFError, BrokenPipeError, OSError) as exc:
                    _replace(self.results, Result(req, False, False, 0., 0., 0., -1, str(exc)))
                    if process.is_alive():
                        process.terminate()
                    process.join(timeout=0.1)
                    conn.close()
                    conn = process = None
        finally:
            if process is not None:
                if process.is_alive():
                    process.terminate()
                    process.join(timeout=0.1)
                    if process.is_alive():
                        process.kill()
                        process.join(timeout=0.1)
                if conn is not None:
                    conn.close()
