"""Apply the opt-in nonuniform grid changes to isolated sources, exactly once."""
from pathlib import Path
from prepare import SRC,OUT

def edit(name,fn):
 p=SRC/name;p.write_text(fn(p.read_text()))
def replace_once(s,a,b):
 assert s.count(a)==1,(a,s.count(a));return s.replace(a,b)

def dynamics(s):
 insert='''
def step_schedule(model_cfg):
    """Opt-in grid; the three executable controls remain exactly 0.10 s."""
    n = model_cfg['horizon']
    if 'dt_schedule' not in model_cfg:
        return np.full(n, float(model_cfg['dt']))
    h = np.asarray(model_cfg['dt_schedule'], dtype=float)
    if (h.shape != (n,) or n < 3 or not np.isfinite(h).all() or np.any(h <= 0) or
            np.any(np.abs(h[:3]-.1) > 1e-12) or
            np.any(np.abs(h/.1-np.rint(h/.1)) > 1e-12)):
        raise ValueError('dt_schedule must have N positive 0.10 s multiples and first three steps 0.10 s')
    return h.copy()


def shift_indices(model_cfg):
    """Advance the original warm-start by 0.10 s on physical midpoint times."""
    h = step_schedule(model_cfg)
    if np.all(h == h[0]):
        return np.minimum(np.arange(len(h))+1, len(h)-1)
    edges = np.r_[0., np.cumsum(h)]
    query = edges[:-1]+.5*h+.1
    return np.minimum(np.searchsorted(edges, query+1e-12, side='right')-1, len(h)-1)

'''
 s=s.replace('\ndef step(state',insert+'\ndef step(state',1)
 s=s.replace('    for k, control in enumerate(controls):\n        states[k + 1] = step(states[k], control, dt)', '''    h = np.full(len(controls), float(dt)) if np.ndim(dt) == 0 else np.asarray(dt, dtype=float)
    if h.shape != (len(controls),) or not np.isfinite(h).all() or np.any(h <= 0):
        raise ValueError('expected one finite positive step per control')
    for k, control in enumerate(controls):
        states[k + 1] = step(states[k], control, h[k])''')
 return s
edit('mpc/robot_dynamics.py',dynamics)

def constraints(s):
 s=s.replace('from scipy.optimize import Bounds, LinearConstraint','from scipy.optimize import Bounds, LinearConstraint\nfrom .robot_dynamics import step_schedule')
 s=s.replace('np.tril(np.ones((n, n))) * dt','np.tril(np.ones((n, n))) * step_schedule(config.model)[None, :]')
 s=s.replace('def project_controls(controls, speed, config):','def project_controls(controls, speed, config, step_sizes=None):')
 s=s.replace('    dt = config.model["dt"]\n    for u in out:', '''    h = step_schedule(config.model)[:len(out)] if step_sizes is None else np.asarray(step_sizes, dtype=float)
    if h.shape != (len(out),) or not np.isfinite(h).all() or np.any(h <= 0):
        raise ValueError('one finite positive duration per projected control is required')
    for u, dt in zip(out, h):''')
 return s
edit('mpc/constraints.py',constraints)

def mpc(s):
 s=s.replace('from .robot_dynamics import rollout, step','from .robot_dynamics import rollout, step, step_schedule, shift_indices')
 s=s.replace('shifted = np.vstack([self._last_controls[1:], self._last_controls[-1]])','shifted = self._last_controls[shift_indices(cfg.model)]')
 s=s.replace('for _ in range(cfg.model["horizon"]):','for dt in step_schedule(cfg.model):')
 s=s.replace('error / cfg.model["dt"]','error / dt').replace('(desired_v - s[3]) / cfg.model["dt"]','(desired_v - s[3]) / dt')
 s=s.replace('project_controls(candidate, s[3], cfg)[0]','project_controls(candidate, s[3], cfg, [dt])[0]')
 s=s.replace('step(s, u, cfg.model["dt"])','step(s, u, dt)')
 s=s.replace('rollout(state, candidate, cfg.model["dt"])','rollout(state, candidate, step_schedule(cfg.model))').replace('rollout(state, controls, cfg.model["dt"])','rollout(state, controls, step_schedule(cfg.model))')
 return s
edit('mpc/mpc_solver.py',mpc)
edit('mpc/mpc_objective.py',lambda s:s.replace('import rollout','import rollout, step_schedule').replace('config.model["dt"])','step_schedule(config.model))'))

def analytic(s):
 s=s.replace('from .robot_dynamics import rollout','from .robot_dynamics import rollout, step_schedule')
 s=s.replace('states = rollout(self.state, controls, dt)','h = step_schedule(cfg.model)\n        states = rollout(self.state, controls, h)')
 s=s.replace('for k in range(n):','for k, dt in enumerate(h):')
 s=s.replace("rollout(state, candidate, cfg.model['dt'])","rollout(state, candidate, step_schedule(cfg.model))").replace("rollout(state, controls, cfg.model['dt'])","rollout(state, controls, step_schedule(cfg.model))")
 return s
edit('mpc/analytic_solver.py',analytic)

def evaluation(s):
 s=s.replace('from mpc.robot_dynamics import rollout','from mpc.robot_dynamics import rollout, step_schedule')
 s=s.replace('def rollout_sensitivities(', 'def _uniform_rollout_sensitivities(',1)
 wrapper='''
def rollout_sensitivities(state, controls, dt):
    """Exact chain rule, including each column's own control duration h_j."""
    controls = np.asarray(controls, dtype=float)
    n = len(controls)
    h = np.full(n, float(dt)) if np.ndim(dt) == 0 else np.asarray(dt, dtype=float)
    if h.shape != (n,) or not np.isfinite(h).all() or np.any(h <= 0):
        raise ValueError('invalid time grid')
    if not n or np.all(h == h[0]):
        return _uniform_rollout_sensitivities(state, controls, float(h[0]) if n else .1)
    state = np.asarray(state, dtype=float)
    if state.shape != (4,) or controls.shape != (n, 2) or not np.isfinite(state).all() or not np.isfinite(controls).all():
        raise ValueError('invalid state or controls')
    psi = np.r_[state[2], state[2]+np.cumsum(controls[:, 1]*h)]
    v = np.r_[state[3], state[3]+np.cumsum(controls[:, 0]*h)]
    c, si = np.cos(psi[:-1]), np.sin(psi[:-1])
    states = np.empty((n+1, 4));states[0] = state
    states[1:, 0] = state[0]+np.cumsum(v[:-1]*c*h)
    states[1:, 1] = state[1]+np.cumsum(v[:-1]*si*h)
    states[1:, 2], states[1:, 3] = psi[1:], v[1:]
    sensitivity = np.zeros((n+1, 4, 2*n))
    incl = np.tril(np.ones((n,n), dtype=bool))
    strict = np.tril(np.ones((n,n), dtype=bool), k=-1)
    sensitivity[1:, 2, 1::2] = np.where(incl, h[None, :], 0.)
    sensitivity[1:, 3, 0::2] = np.where(incl, h[None, :], 0.)
    k = np.arange(1,n+1)[:,None];j = np.arange(1,n+1)[None,:]
    for component, columns, values, sign in [(0,0,c,1),(0,1,v[:-1]*si,-1),(1,0,si,1),(1,1,v[:-1]*c,1)]:
        cumulative = np.r_[0., np.cumsum(h*values)]
        sensitivity[1:, component, columns::2] = np.where(strict, sign*(cumulative[k]-cumulative[j])*h[None,:],0.)
    return states, sensitivity

'''
 s=s.replace('\ndef batched_risk(',wrapper+'\ndef batched_risk(',1)
 s=s.replace('rollout_sensitivities(self.state, controls, base.model["dt"])','rollout_sensitivities(self.state, controls, step_schedule(base.model))')
 s=s.replace('                 "states": states, "controls": controls, "slack": slack, "static_slack": static_slack,', '''                 "dynamic_slack_cost": float(cfg["safety"]["slack_weight"] * np.sum(slack*slack)),
                 "static_slack_cost": float(cfg["safety"]["slack_weight"] * np.sum(static_slack*static_slack)),
                 "weighted_risk_cost": float(cfg["risk"]["weight"] * jr), "clearance": self.clearance,
                 "states": states, "controls": controls, "slack": slack, "static_slack": static_slack,''')
 return s
edit('integration/evaluation.py',evaluation)

def settings(s):
 s=s.replace('from settings import Config','from settings import Config\nfrom mpc.robot_dynamics import step_schedule')
 s=s.replace('    base.validate()','    base.validate()\n    step_schedule(base.model)')
 return s
edit('integration/settings.py',settings)

def solver(s):
 s=s.replace('from mpc.robot_dynamics import rollout, step','from mpc.robot_dynamics import rollout, step, step_schedule, shift_indices')
 s=s.replace('def dynamic_escape_floors(', 'def _uniform_dynamic_escape_floors(',1)
 wrapper='''
def dynamic_escape_floors(first_gaps, nominal_gaps, hard_gap, horizon, dt=.1):
    h = np.full(horizon, float(dt)) if np.ndim(dt) == 0 else np.asarray(dt, dtype=float)
    if h.shape != (horizon,) or not np.isfinite(h).all() or np.any(h <= 0):
        raise ValueError('invalid recovery time grid')
    if np.all(h == h[0]):
        return _uniform_dynamic_escape_floors(first_gaps, nominal_gaps, hard_gap, horizon, float(h[0]))
    first, nominal = np.asarray(first_gaps), np.asarray(nominal_gaps)
    escaping = (first >= hard_gap) & (first < nominal)
    floors = np.repeat(nominal[:,None], horizon, axis=1)
    fraction = np.clip((np.cumsum(h)-.5)/3.5, 0., 1.)
    floors[escaping] = hard_gap+(nominal[escaping,None]-hard_gap)*fraction
    return floors, escaping

'''
 s=s.replace('\ndef terminal_alignment_seed(',wrapper+'\ndef terminal_alignment_seed(',1)
 s=s.replace("    dt, n = base.model['dt'], base.model['horizon']", "    dt, n = base.model['dt'], base.model['horizon']\n    h = step_schedule(base.model)",1)
 s=s.replace('    for k in range(n):\n        vector = goal-state[:2]','    for k, dt in enumerate(h):\n        vector = goal-state[:2]',1)
 s=s.replace('project_controls([u], state[3], base)[0]','project_controls([u], state[3], base, [dt])[0]',1)
 s=s.replace('        base, cfg = self.config["base"], self.config','        base, cfg = self.config["base"], self.config\n        h = step_schedule(base.model)',1)
 s=s.replace('np.arange(n_h) * base.limits["acceleration"][1] * dt_h','np.r_[0., np.cumsum(h[:-1])] * base.limits["acceleration"][1]')
 s=s.replace('float(np.sum(v_upper) * dt_h)','float(np.sum(v_upper*h))')
 # All prediction rollouts use the schedule; first-step/lease guards keep scalar dt=0.10.
 import re
 s=re.sub(r'rollout\(([^\n]*?), base.model\[("dt"|\'dt\')\]\)',r'rollout(\1, h)',s)
 s=s.replace("hold = min(3, n)*base.model['dt']",'hold = float(np.sum(h[:min(3,n)]))')
 s=s.replace("hard_gap, n, base.model['dt'])",'hard_gap, n, h)')
 s=s.replace('np.column_stack([self.last_slack[:, 1:], self.last_slack[:, -1]])','self.last_slack[:, shift_indices(base.model)]')
 # The far-heading geometric seed uses physical yaw duration; uniform branch unchanged.
 old='''                turn_steps = min(n, int(np.ceil(abs(goal_diff)/(abs(yaw)*dt))))'''
 new=old+'''
                if not np.all(h == h[0]):
                    turn_steps = min(n, int(np.searchsorted(np.cumsum(h), abs(goal_diff)/abs(yaw), side='left'))+1)'''
 s=replace_once(s,old,new)
 old='''                    seed[turn_steps-1, 1] = (goal_diff - yaw*dt*(turn_steps-1))/dt'''
 new='''                    seed[turn_steps-1, 1] = ((goal_diff - yaw*dt*(turn_steps-1))/dt if np.all(h == h[0]) else
                        (goal_diff-yaw*np.sum(h[:turn_steps-1]))/h[turn_steps-1])'''
 s=replace_once(s,old,new)
 s=s.replace('seed_states = rollout(state, seed, dt)','seed_states = rollout(state, seed, h)')
 return s
edit('integration/solver.py',solver)

def shadow(s):
 s=s.replace('from mpc.robot_dynamics import step','from mpc.robot_dynamics import step, step_schedule')
 old='''    for _ in range(config['model']['horizon']):
        mean = a @ mean
        cov = a @ cov @ a.T + process
        cov = (cov + cov.T) / 2
        means.append(mean.copy())
        covariances.append(cov.copy())'''
 new='''    h = step_schedule(config['base'].model) if 'base' in config else step_schedule(config['model'])
    for duration in h:
        substeps = int(round(duration/dt))
        if abs(substeps*dt-duration) > 1e-12 or substeps < 1:
            raise ValueError('prediction grid is not an integer base-step multiple')
        for _ in range(substeps):
            mean = a @ mean
            cov = a @ cov @ a.T + process
            cov = (cov + cov.T) / 2
        means.append(mean.copy())
        covariances.append(cov.copy())'''
 return replace_once(s,old,new)
edit('sa_srm_mpc_ros/srm_shadow.py',shadow)
(OUT/'adapted.ok').write_text('Nonuniform experiment adaptations applied.\n')
