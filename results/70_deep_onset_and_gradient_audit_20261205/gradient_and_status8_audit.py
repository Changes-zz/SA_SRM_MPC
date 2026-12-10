"""Controlled offline SLSQP solves, finite differences, and full trial exposure counts."""
import sys
sys.dont_write_bytecode = True
from replay import (np, json, OUT, NOMINAL, TRIALS, MIX, load_trace, capture, dump, write_csv,
                    digest, controls, history_to, online_reference, solver, CycleProblem)
from onset_forensics import gaps
from collections import Counter, defaultdict
from unittest.mock import patch
from scipy.optimize import _slsqp_py
from time import perf_counter
from scipy.optimize import Bounds, LinearConstraint, minimize
from integration.evaluation import rollout_sensitivities, batched_risk
import scipy


def select(timelines):
    """Earliest status 8 in the incident window per run, plus first natural cold case.
    Pair to nearest accepted clean result in time. Crossing supplies a near-wall control.
    """
    chosen = []
    candidates = []
    pools = {}
    for name,t in timelines.items():
        peak = t['anchor'] if name==NOMINAL[0] else t['peak']
        stamp = next(f['ros'] for f in t['frames'] if f['plan_id']==peak)
        pool = [f for f in t['frames'] if stamp-15<=f['ros'] and f['plan_id']<=peak and f['dynamic']
                and f['static'] and min(o['first_step_gap'] for o in f['dynamic'])>=.02
                and f['static'][0]['surface_gap']>=.02]
        pools[name] = pool
        found = [f for f in pool if f['result']['status']==8]
        candidates.extend((name,f['plan_id'],f['result']['warm_started']) for f in found)
        if found:
            chosen.append((name,found[0]['plan_id']))
    cold = next((n,i) for n,i,w in candidates if not w and (n,i) not in chosen)
    chosen.append(cold)
    for n,pool in pools.items():
        refs = [i for name,i in chosen if name==n]
        target = refs[0] if refs else timelines[n]['first_static_hard'] or timelines[n]['anchor']
        clean = [f for f in pool if f['result']['status']==0 and f['result']['accepted']
                 and not f['result']['fallback_reason']]
        if clean:
            f = min(clean,key=lambda f:(abs(target-f['plan_id']),f['plan_id']))
            chosen.append((n,f['plan_id']))
    # Crossing has no pre-trap status 8 with both measured gaps above the floor.
    # Include the first qualifying recovery frame as a separately labelled comparison.
    t=timelines[NOMINAL[0]]
    recovery=next(f for f in t['frames'] if f['plan_id']>t['anchor'] and f['result']['status']==8 and
                  f['dynamic'] and f['static'] and min(o['first_step_gap'] for o in f['dynamic'])>=.02 and
                  f['static'][0]['surface_gap']>=.02)
    chosen.append((NOMINAL[0],recovery['plan_id']))
    return chosen,candidates


def analytic(p,x):
    v = p.evaluate(x)
    u = v['controls']
    s,t = rollout_sensitivities(p.state,u,.1)
    cfg = p.config
    risk = batched_risk(s,p.context,cfg['loss'],p.obstacle_radii)[1]
    du = np.diff(u,axis=0,prepend=p.previous[None,:])
    change = 2*du*p._change_diag
    effort = 2*u*p._control_diag+change
    effort[:-1] -= change[1:]
    weight = cfg['safety']['slack_weight']
    deriv = dict(total=v['gradient'],goal=2*cfg['base'].cost['goal_weight']*np.einsum(
        'ni,nik->k',s[1:,:2]-p.goal,t[1:,:2]),control=effort.ravel(),
        risk=cfg['risk']['weight']*np.einsum('ni,nik->k',risk,t[1:]))
    for name,centers,slack in [('static_slack',p.static_obstacles[:,None,:2],v['static_slack']),
                               ('dynamic_slack',p.context.mean_states[:,:,:2],v['slack'])]:
        diff = s[None,1:,:2]-centers
        lengths = np.linalg.norm(diff,axis=-1,keepdims=True)
        unit = np.divide(diff,lengths,out=np.zeros_like(diff),where=lengths>0)
        deriv[name] = -2*weight*np.einsum('on,oni,nik->k',slack,unit,t[1:,:2])
    np.testing.assert_allclose(sum(v for k,v in deriv.items() if k!='total'),deriv['total'],atol=1e-9,rtol=1e-11)
    deriv['dynamic_jac'] = v['constraint_jac'][:p.no*p.n]
    deriv['static_KS_jac'] = v['constraint_jac'][p.no*p.n:]
    deriv['rollout_jac'] = t
    return deriv


def values(p,x):
    v = p.evaluate(x)
    w = p.config['safety']['slack_weight']
    return dict(total=v['objective'],goal=v['goal_cost'],control=v['control_cost'],
                risk=p.config['risk']['weight']*v['risk_cost'],static_slack=w*np.sum(v['static_slack']**2),
                dynamic_slack=w*np.sum(v['slack']**2),dynamic_jac=v['constraint'][:p.no*p.n],
                static_KS_jac=v['constraint'][p.no*p.n:],rollout_jac=v['states'])


def switches(p,x):
    v = p.evaluate(x)
    s = v['states'][1:]
    velocity = s[:,3,None]*np.stack((np.cos(s[:,2]),np.sin(s[:,2])),axis=1)
    samples = p.context.samples
    dot = np.sum((s[None,:,None,:2]-samples[...,:2])*(velocity[None,:,None,:]-samples[...,2:]),axis=-1)
    return dict(order=np.argsort(v['losses'],axis=-1),closing=dot<0,dynamic_hinge=v['slack']>0,
                static_hinge=v['static_slack']>0)


def finite_difference(p,x,labels):
    derivatives = analytic(p,x)
    jac = derivatives['static_KS_jac']
    sv = np.linalg.svd(jac,compute_uv=False)
    positive = sv[sv>1e-12]
    details = dict(beta=max(100.,np.log(p.nstatic)/.001),ks_spectral_norm=sv[0],
                   ks_rank_gt_1e_12=len(positive),ks_positive_condition=positive[0]/positive[-1] if len(positive) else None,
                   ks_row_norms=np.linalg.norm(jac,axis=1),gradient_norms={k:np.linalg.norm(v) for k,v in derivatives.items()})
    rows = []
    for eps in (1e-6,1e-7):
        columns = defaultdict(list)
        flips = defaultdict(list)
        for j in range(len(x)):
            plus,minus = x.copy(),x.copy()
            plus[j]+=eps
            minus[j]-=eps
            right = values(p,plus)
            sr = switches(p,plus)
            left = values(p,minus)
            sl = switches(p,minus)
            for k in right:
                columns[k].append((right[k]-left[k])/(2*eps))
            for k in sr:
                flips[k].append(int(np.count_nonzero(sr[k]!=sl[k])))
        details[str(eps)] = dict(switch_counts_by_control=flips)
        for k,a in derivatives.items():
            b = np.stack(columns[k],axis=-1)
            delta = abs(b-a)
            norm = np.linalg.norm(a)*np.linalg.norm(b)
            cosine = float((a.ravel() @ b.ravel())/norm) if norm else float(np.array_equal(a,b))
            rows.append(dict(**labels,eps=eps,quantity=k,max_abs=delta.max(),
                    max_rel=(delta/np.maximum(np.maximum(abs(a),abs(b)),1e-12)).max(),
                    rel_inf=delta.max()/max(1e-12,abs(a).max(),abs(b).max()),cosine=cosine,
                    analytic_max=abs(a).max(),fd_max=abs(b).max()))
    return rows,details


def explicit_solve(c,x):
    """Replace KS by individual floor constraints, lift slacks; keep all physical floors.
    Caps encode the condensed dynamic and static floor exactly (including no-worsening).
    """
    p=c['problem']
    ep=CycleProblem(p.state,p.goal,p.previous,p.context,p.config,p.static_obstacles,p.obstacle_radii,
                    condense_static=False,condense_dynamic=False)
    ep.clearance=p.clearance.copy()
    v=p.evaluate(x)
    static_clear=.3+p.static_obstacles[:,None,2]+p.config['safety']['d_min']+p.config['safety'].get('static_knot_margin',.005)
    caps=np.r_[(p.clearance-p.dynamic_floor).ravel(),(static_clear-p.static_floor).ravel()]
    caps=np.maximum(caps,0.)
    z=np.r_[x,np.minimum(np.r_[v['slack'].ravel(),v['static_slack'].ravel()],caps)]
    kw=c['kwargs']
    bounds=Bounds(np.r_[kw['bounds'].lb,np.zeros_like(caps)],np.r_[kw['bounds'].ub,caps])
    lin=kw['constraints'][0]
    con=[LinearConstraint(np.pad(lin.A,((0,0),(0,len(caps)))),lin.lb,lin.ub),
         dict(type='ineq',fun=lambda z:ep.evaluate(z)['constraint'],jac=lambda z:ep.evaluate(z)['constraint_jac'])]
    def objective(z):
        # Offer the physical trajectory to the same incumbent guard as native
        # objective evaluations. The lifted SLSQP still sees its own slack cost.
        c['fun'](z[:2*p.n])
        return ep.evaluate(z)['objective']
    r=minimize(objective,z,method='SLSQP',jac=lambda z:ep.evaluate(z)['gradient'],
               constraints=con,bounds=bounds,options=kw['options'])
    val=ep.evaluate(r.x)
    violation=solver.IntegratedSolver._violation(val,c['base'],c['future_only'])
    violation=max(violation,float(np.max(np.maximum(bounds.lb-r.x,r.x-bounds.ub))))
    return r,violation


def instrument_slsqp(fn):
    """Record the installed SciPy 1.8 reverse-communication exit state."""
    original = _slsqp_py.slsqp
    last = {}
    calls = Counter()
    def observed(*args):
        result = original(*args)
        mode = int(args[11])
        calls[mode] += 1
        if mode not in (1,-1):
            last.update(mode=mode, major_iteration=int(args[10]), alpha=float(args[14]),
                        gs=float(args[16]), h3=float(args[19]), ireset=int(args[26]), line=int(args[28]))
        return result
    with patch.object(_slsqp_py,'slsqp',observed):
        result = fn()
    return result,dict(exit=last,calls_by_mode=calls)


def feasibility_certificate(c,r):
    p = c['problem']
    dt = p.config['model']['dt']
    k = np.arange(p.n)
    limits = c['base'].limits
    vmax = np.minimum(limits['speed'][1],np.maximum(0.,p.state[3])+k*dt*limits['acceleration'][1])
    vmax[0] = abs(p.state[3])
    # Triangle inequality upper bound on ANY robot-to-mean distance at knot k.
    max_margin = (np.linalg.norm(p.context.mean_states[:,:,:2]-p.state[:2],axis=-1)
                  +dt*np.cumsum(vmax)-p.dynamic_floor)
    u = controls(r).ravel()
    v = p.evaluate(u)
    return dict(logged_path_passes_guard=c['guarded_candidate'](u,v),
                logged_path_violation=solver.IntegratedSolver._violation(v,c['base'],c['future_only']),
                immutable_first_constraints=v['constraint'][::p.n],
                reachable_dynamic_margin_upper_bound=max_margin)


def replay_variant(name,q,rs,mode,probe,shared=None,cold=False,history=None):
    def run(c):
        p=c['problem']
        x=c['x0'] if shared is None else shared.copy()
        c['start_used']=x.copy()
        kw=dict(c['kwargs'])
        kw['options']=dict(kw['options'])
        divisor=1000. if probe in ('scale1000','scale1000_matched_ftol') else 1.
        if probe=='scale1000_matched_ftol':
            kw['options']['ftol']/=divisor
        if probe=='unaggregated':
            # Same eliminated slacks and distance floors. Expose each static
            # circle directly to isolate KS from explicit slack lifting.
            def circle_constraints(u):
                val=p.evaluate(u)
                delta=val['states'][None,1:,:2]-p.static_obstacles[:,None,:2]
                return np.r_[val['constraint'][:p.no*p.n],
                             (np.linalg.norm(delta,axis=-1)-p.static_floor).ravel()]
            def circle_jacobian(u):
                val=p.evaluate(u)
                states,sens=rollout_sensitivities(p.state,val['controls'],p.config['model']['dt'])
                delta=states[None,1:,:2]-p.static_obstacles[:,None,:2]
                norm=np.linalg.norm(delta,axis=-1,keepdims=True)
                units=np.divide(delta,norm,out=np.zeros_like(delta),where=norm>0)
                return np.vstack((val['constraint_jac'][:p.no*p.n],
                    np.einsum('oni,nik->onk',units,sens[1:,:2]).reshape(-1,len(u))))
            kw['constraints']=[kw['constraints'][0],dict(type='ineq',fun=circle_constraints,jac=circle_jacobian)]
        if probe=='explicit':
            (raw,violation),trace=instrument_slsqp(lambda:explicit_solve(c,x))
            final=raw.x[:2*p.n].copy()
        else:
            jac=kw.pop('jac')
            raw,trace=instrument_slsqp(lambda:minimize(lambda u:c['fun'](u)/divisor,x,jac=lambda u:jac(u)/divisor,**kw))
            final=raw.x.copy()
            violation=solver.IntegratedSolver._violation(p.evaluate(final),c['base'],c['future_only'])
        if probe=='unaggregated':
            physical=solver.constraint_violation(p.evaluate(final)['states'][1:] if c['future_only'] else p.evaluate(final)['states'],
                                                  final.reshape(-1,2),c['base'])
            violation=max(physical,0.,-np.min(circle_constraints(final)))
        c['final']=final
        val=p.evaluate(final)
        physical=solver.constraint_violation(val['states'][1:] if c['future_only'] else val['states'],val['controls'],c['base'])
        c['metrics']=dict(raw_physical_violation=physical,
            condensed_geometry_violation=max(0.,-min(val['constraint'])),reverse_communication=trace, native_seed_offset=float(np.max(abs(c['x0']-x))),mode=mode,probe=probe,status=int(raw.status),success=bool(raw.success),
            nit=int(raw.nit),nfev=int(raw.nfev),objective=float(raw.fun*divisor),raw_violation=violation,
            returned_control_objective=val['objective'],raw_passes_guard=c['guarded_candidate'](final,val),
            ftol=kw['options']['ftol'],decision_variables=len(raw.x),start_hash=digest(x),
            sample_hash=digest(p.context.samples),returned_decision=raw.x.tolist(),
            min_immutable_constraint=min(val['constraint'][::p.n]),
            x0_objective=p.evaluate(x)['objective'])
        # Feed the raw trajectory to the same repair/fallback machinery in native units.
        if probe=='explicit' and violation>max(1e-4,p.config['solver']['constraint_tolerance']):
            raw.success=False
        raw.x=final
        raw.fun=val['objective']
        return raw
    start=perf_counter()
    c=capture(name,q,rs,run,mode,cold,history)
    m=c['metrics']
    m.update(wall_ms=(perf_counter()-start)*1000,accepted=c['result']['accepted'],
             fallback_reason=c['result']['fallback_reason'],accepted_objective=c['result']['costs']['total'])
    return c


def census():
    out={}
    for seed in ('02','06'):
        for mode in ('adaptive','theta0','theta5','no_srm'):
            name=f'dual_seed{seed}_impaired_{mode}'
            q,rs,_=load_trace(name)
            counts=Counter()
            first={}
            elapsed=[]
            samples=[]
            for i,r in rs.items():
                if r.get('status') is None:
                    continue
                sg,obs=gaps(q[i])
                hard=(min(sg,default=1.)<.02 or any(o['first_step_gap']<.02 for o in obs))
                k='hard_breach' if hard else 'above_floor'
                counts[k]+=1
                if r.get('elapsed') is not None:
                    elapsed.append(1000*r['elapsed'])
                if r['status']==8:
                    counts[k+'_8']+=1
                    first.setdefault(k,dict(plan_id=i,ros=q[i]['ros'],result_line=r['line']))
                samples.append(dict(plan_id=i,ros=q[i]['ros'],status=r['status'],hard_breach=hard))
            out[name]=dict(counts=counts,first_status8=first,elapsed_p50_ms=float(np.median(elapsed)),frames=samples)
    return out


def main():
    timelines=json.loads((OUT/'onset_timelines.json').read_text())
    chosen,eligible=select(timelines)
    frames=[]
    rows=[]
    histories={}
    for name,i in chosen:
        q,rs,_=load_trace(name)
        if name not in histories:
            last=max(j for n,j in chosen if n==name)
            histories[name]=history_to(name,q,rs,last-1)
        history,sources=histories[name]
        r=rs[i]
        f=next(f for f in timelines[name]['frames'] if f['plan_id']==i)
        natural=replay_variant(name,q[i],rs,'original','baseline',history=history)
        p=natural['problem']
        ref=online_reference(p,r)
        entry=dict(sample_role='post-trap comparison' if name==NOMINAL[0] and i>timelines[name]['anchor'] else 'incident window',
                   history_source=sources.get(natural['prior'],'cold'),
                   online_replay_path_max_error=np.max(abs(np.array(natural['result']['states'])-r['predicted'])),trial=name,plan_id=i,ros=q[i]['ros'],request_line=q[i]['line'],result_line=r['line'],
                   online_status=r['status'],online_accepted=r['accepted'],online_warm=r['warm_started'],
                   feasibility=feasibility_certificate(natural,r),prior=natural['prior'],min_dyn_gap1=min(o['first_step_gap'] for o in f['dynamic']),
                   min_static_gap0=f['static'][0]['surface_gap'],reference=ref,diagnostics=[],variants=[])
        for init,c in [('logged',natural)]+([('cold',replay_variant(name,q[i],rs,'original','baseline',cold=True))] if r['warm_started'] else []):
            d=dict(seed=init,baseline=c['metrics'],points={})
            for point,x in [('x0',c['start_used']),('x_final',c['final'])]:
                checks,info=finite_difference(c['problem'],x,dict(trial=name,plan_id=i,seed=init,point=point))
                rows.extend(checks)
                d['points'][point]=dict(x=x,**info)
            entry['diagnostics'].append(d)
        for mode,probe in [('adaptive','baseline'),('theta0','baseline'),('theta5','baseline'),('no_srm','baseline'),
                           ('adaptive','scale1000'),('adaptive','scale1000_matched_ftol'),('adaptive','explicit'),('adaptive','unaggregated')]:
            c=replay_variant(name,q[i],rs,mode,probe,natural['start_used'],history=history)
            entry['variants'].append(c['metrics'])
        frames.append(entry)
        print(name,i,r['status'],[m['status'] for m in entry['variants']],flush=True)
    dump('status8_audit.json',dict(scipy=scipy.__version__,numpy=np.__version__,eligible_status8=eligible,frames=frames,census=census()))
    write_csv('gradient_check.csv',rows)


if __name__=='__main__':
    main()
