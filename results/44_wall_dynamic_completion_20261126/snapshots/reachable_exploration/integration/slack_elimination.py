"""Exact elimination of nonnegative quadratic safety slacks for lidar solves.

For fixed controls, optimal slack is max(clearance-distance, 0). Its upper
bound becomes distance-clearance+upper >= 0. No geometric constraint or
penalty is removed; the independent solver guards still see expanded vectors.
"""
import numpy as np
from scipy.optimize import Bounds, LinearConstraint
from mpc.robot_dynamics import rollout


class SlackElimination:
    def __init__(self, problem, bounds):
        self.problem, self.bounds = problem, bounds
        self.k = 2*problem.n
        self.finite = np.isfinite(bounds.ub[self.k:])
        self.last_u, self.last_x = None, None

    def expand(self, u):
        if self.last_u is not None and np.array_equal(u, self.last_u):
            return self.last_x
        p = self.problem
        states = rollout(p.state, np.asarray(u).reshape(p.n,2), p.config['base'].model['dt'])
        dynamic = p.clearance-np.linalg.norm(states[None,1:,:2]-p.context.mean_states[...,:2],axis=-1) if p.no else np.empty((0,p.n))
        static_clearance = (p.config['loss']['robot_radius']+p.static_obstacles[:,None,2]+
                            p.config['safety']['d_min']+p.config['safety'].get('static_knot_margin',.005))
        static = static_clearance-np.linalg.norm(states[None,1:,:2]-p.static_obstacles[:,None,:2],axis=-1)
        self.last_u = np.array(u,copy=True)
        self.last_x = np.r_[u,np.maximum(dynamic,0.).ravel(),np.maximum(static,0.).ravel()]
        return self.last_x

    def chain(self, u):
        value = self.problem.evaluate(self.expand(u))
        active = self.last_x[self.k:] > 0.
        return np.vstack((np.eye(self.k), -value['constraint_jac'][:,:self.k]*active[:,None]))

    def upper_constraint(self, u):
        x = self.expand(u)
        value = self.problem.evaluate(x)
        return (value['constraint']-x[self.k:]+self.bounds.ub[self.k:])[self.finite]

    def upper_jac(self, u):
        return self.problem.evaluate(self.expand(u))['constraint_jac'][self.finite,:self.k]

    def minimize(self, optimizer, fun, x0, *, jac, bounds, constraints, **kwargs):
        # Velocity is linear in controls. Replace the original geometric
        # inequalities with the equivalent finite slack upper constraints.
        linear = constraints[0]
        reduced = [LinearConstraint(linear.A[:,:self.k],linear.lb,linear.ub),
                   {'type':'ineq','fun':self.upper_constraint,'jac':self.upper_jac}]
        for original in constraints[2:]:
            reduced.append({'type':original['type'],
                'fun':lambda u,c=original:c['fun'](self.expand(u)),
                'jac':lambda u,c=original:c['jac'](self.expand(u)) @ self.chain(u)})
        raw = optimizer(lambda u:fun(self.expand(u)),np.asarray(x0[:self.k]),
            jac=lambda u:jac(self.expand(u)) @ self.chain(u),
            bounds=Bounds(bounds.lb[:self.k],bounds.ub[:self.k]),constraints=reduced,**kwargs)
        raw.x = self.expand(raw.x).copy()
        return raw
