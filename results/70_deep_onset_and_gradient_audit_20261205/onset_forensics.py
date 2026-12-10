"""Extract request-clock timelines, supported truth, raw segment provenance and escape replays."""
import sys
sys.dont_write_bytecode = True
from replay import (np, json, defaultdict, OUT, NOMINAL, TRIALS, MIX, directory, read_rows, load_trace,
                    config_path, ShadowEngine, align_prediction, dump, write_csv, capture, solver, history_to)
from scipy.optimize import minimize
from unittest.mock import patch
from sa_srm_mpc_ros.lidar_scene_policy import dynamic_supported_static_indices, refine_fragmented_circles, wall_supported_circle_indices


def gaps(q):
    state = np.array(q['state'])
    static = np.array(q['static_obstacles']).reshape(-1,3)
    sg = np.linalg.norm(static[:, :2]-state[:2], axis=1)-.3-static[:, 2]
    p1 = state[:2]+.1*state[3]*np.array([np.cos(state[2]), np.sin(state[2])])
    dynamic = []
    for o in q['obstacles']:
        mean = np.array(o['mean'])
        vel = mean[2:]
        pos = mean[:2]+vel*(q['state_stamp']-o['stamp'])
        radius = o['radius']
        g0 = np.linalg.norm(pos-state[:2])-.3-radius
        g1 = np.linalg.norm(pos+.1*vel-p1)-.3-radius
        nominal = .1+.3*(q['speed_limit']+np.linalg.norm(vel))
        direction = (pos-state[:2])/max(1e-12,np.linalg.norm(pos-state[:2]))
        robot_velocity = state[3]*np.array([np.cos(state[2]),np.sin(state[2])])
        dynamic.append(dict(posterior_gap0=np.linalg.norm(mean[:2]-state[:2])-.3-radius,
                            robot_toward_obstacle=float(robot_velocity @ direction),
                            obstacle_toward_robot=float(-vel @ direction),id=o['id'], pos=pos, vel=vel, radius=radius, gap0=g0, first_step_gap=g1,
                            nominal_gap=nominal, escaping=.02<=g1<nominal, posterior_stamp=o['stamp'],
                            posterior_pos=mean[:2], status=o['status']))
    return sg, dynamic


def conditions(q, r):
    sg, obs = gaps(q)
    tests = {'fallback':bool(r.get('fallback_reason')), 'rejected':r.get('accepted') is False,
             'dynamic_intrusion':any(o['gap0']<o['nominal_gap'] for o in obs),
             'static_intrusion':bool(len(sg) and sg.min()<.1)}
    return [k for k,b in tests.items() if b]


class Recording:
    def __init__(self, name):
        self.rows = defaultdict(list)
        for r in read_rows(directory(name)/'recording.jsonl'):
            self.rows[r['type']].append(r)
        self.truth = {}
        for ident in sorted({r['id'] for r in self.rows['truth']}):
            rr = [r for r in self.rows['truth'] if r['id']==ident and r['frame']=='world']
            source = [r for r in rr if r.get('stamp_basis')!='clock_at_model_states_receipt']
            if not source:
                if ident!='r3_static' or np.ptp([r['position'] for r in rr],axis=0).max()>1e-9:
                    continue
                source = rr
            by_t = {r['stamp']:r for r in source}
            ts = np.array(sorted(by_t))
            self.truth[ident] = (ts, np.array([by_t[t]['position'][:2] for t in ts]),
                                 np.array([by_t[t]['line'] for t in ts]))
        grid = np.loadtxt(directory(name)/'map.txt')
        h,w = grid.shape
        self.boxes = np.array([(c-w/2,h/2-r-1,c+1-w/2,h/2-r) for r,c in np.argwhere(grid==1)])
        self.raw = {round(r['stamp'],8):r for r in self.rows['raw']}
        self.scenes = defaultdict(list)
        for r in self.rows['scene']:
            if r.get('valid'):
                self.scenes[repr(r['static_obstacles'])].append(r)

    def wall(self, pos):
        d = np.maximum(np.maximum(self.boxes[:,:2]-pos, pos-self.boxes[:,2:]),0)
        return float(np.linalg.norm(d,axis=1).min())

    def at(self, t):
        ans = {}
        for ident,(ts,xy,lines) in self.truth.items():
            i = np.searchsorted(ts,t)
            if i<len(ts) and ts[i]==t and (i==0 or ts[i]-ts[i-1]>.25) and i+1<len(ts):
                i += 1
            if 0<i<len(ts) and ts[i]-ts[i-1]<=.25 and ts[i-1]<=t<=ts[i]:
                v = (xy[i]-xy[i-1])/(ts[i]-ts[i-1])
                ans[ident] = dict(pos=xy[i-1]+v*(t-ts[i-1]), vel=v, support=ts[i-1:i+1],
                                  lines=lines[i-1:i+1])
            elif i<len(ts) and ts[i]==t:
                ans[ident] = dict(pos=xy[i],vel=None,support=[t],lines=[lines[i]])
        return ans

    def closest(self, lo, hi):
        best = None
        for r in self.rows['odom']:
            t = r['stamp']
            if lo<=t<=hi:
                for ident,o in self.at(t).items():
                    g = np.linalg.norm(np.array(r['position'][:2])-o['pos'])-.5
                    if best is None or g<best['gap']:
                        best = dict(stamp=t, id=ident, gap=g, robot_speed=np.linalg.norm(r['velocity'][:2]), line=r['line'])
        return best

    def raw_match(self, q, circle):
        scenes = self.scenes.get(repr(q['static_obstacles']),[])
        scenes = [s for s in scenes if s['stamp']<=q['ros']+1e-9 and s['obstacles']==q['obstacles']]
        if not scenes:
            return None
        sc = max(scenes,key=lambda s:s['stamp'])
        raw = self.raw.get(round(sc['stamp'],8))
        if not raw:
            return None
        segs = np.array(raw['segment_endpoints']).reshape(-1,2,2)
        circles = np.array(raw['circles']).reshape(-1,4)
        walls = wall_supported_circle_indices(circles[:,:3],segs,raw['sensor_world'])
        kept = np.array([i for i in range(len(circles)) if i not in walls],dtype=int)
        refined = refine_fragmented_circles(circles[kept,:3],segs,circles[kept,2]-circles[kept,3])
        _,duplicate = dynamic_supported_static_indices([],segs,sc['obstacles'],sc['stamp'])
        for i,(a,b) in enumerate(segs):
            length = np.linalg.norm(b-a)
            n = max(1,int(np.ceil(length)))  # frozen segment_spacing = 1 m
            for j in range(n+1):
                center = a+(b-a)*j/n
                err = np.max(abs(np.r_[center,max(length/(2*n),1e-6)]-circle))
                if err<1e-7:
                    support = []
                    for o in sc['obstacles']:
                        pp = np.array(o['mean'][:2])
                        support.append(dict(id=o['id'], mean=o['mean'], center_distance=np.linalg.norm(center-pp),
                            endpoint_distances=np.linalg.norm(segs[i]-pp,axis=1), support_radius=o['radius']+.03,
                            speed=np.linalg.norm(o['mean'][2:]), status=o['status'],
                            fresh=abs(sc['stamp']-o['last_observation_stamp'])<1e-6))
                    return dict(stamp=sc['stamp'], raw_line=raw['line'],scene_line=sc['line'],segment=i,
                                endpoints=[a,b], length=length, subdivisions=n, vertex=j, error=err,
                                removed=i in duplicate, supports=support, raw_circles=circles, refined_circles=refined,
                                diagnostics=sc['diagnostics'])
        return None


def frame(q,r,ticks,rec,cfg,raw_window):
    sg,obs = gaps(q)
    truth = rec.at(q['state_stamp'])
    static = np.array(q['static_obstacles']).reshape(-1,3)
    nearest = []
    for i in np.argsort(sg)[:3]:
        c = static[i]
        dist = {k:np.linalg.norm(c[:2]-v['pos']) for k,v in truth.items() if k!='r3_static'}
        wall = rec.wall(c[:2])
        item = dict(x=c[0],y=c[1],r=c[2],surface_gap=sg[i],wall_distance=wall,
                    near_wall=wall<=.35,moving_center_distances=dist,
                    near_moving_ids=[k for k,v in dist.items() if v<=.35])
        if raw_window and raw_window[0]<=q['ros']<=raw_window[1]:
            item['segment_origin'] = rec.raw_match(q,c)
        nearest.append(item)
    for o,posterior in zip(obs,q['obstacles']):
        pred = align_prediction(posterior,q['state_stamp'],cfg,.4)
        sigma = np.sqrt(np.linalg.eigvalsh(pred['cov_states'][:,:2,:2])[:,-1])
        o['sigma_max'] = sigma.max()
        o['theta_max'] = cfg['risk'].get('fixed_theta',min(10*sigma.max(),5))
    path = np.asarray(r.get('predicted',[]))
    future = []
    for k,s in enumerate(path[1:6],1):
        dg = [np.linalg.norm(s[:2]-o['pos']-.1*k*o['vel'])-.3-o['radius'] for o in obs]
        st = np.linalg.norm(s[:2]-static[:,:2],axis=1)-.3-static[:,2]
        future.append(dict(step=k,min_dyn_gap=min(dg,default=None),min_static_gap=min(st,default=None)))
    keys = ('accepted','solver_accepted','solver_success','status','fallback_reason','iterations','warm_started',
            'costs','first_step_slack','raw_violation','message','a','omega','control_outcome')
    return dict(plan_id=q['plan_id'],ros=q['ros'],state_stamp=q['state_stamp'],state=q['state'],
                request_line=q['line'],result_line=r.get('line'),result_ros=r.get('ros'),
                speed_limit=q['speed_limit'],effective_speed_limit=q['effective_speed_limit'],truth=truth,
                true_wall_gap=rec.wall(np.array(q['state'][:2]))-.3,
                dynamic=obs,static=nearest,predicted=future,result={k:r.get(k) for k in keys},
                elapsed_ms=1000*r['elapsed'] if r.get('elapsed') is not None else None,
                solver_elapsed_ms=1000*r['solver_elapsed'] if r.get('solver_elapsed') is not None else None,
                executed=[{k:t.get(k) for k in ('event','line','ros','a','omega','v','reason')} for t in ticks],
                triggers=conditions(q,r))


def escape_replay(name,q,rs,history,sources):
    r = rs[q['plan_id']]
    def run(c):
        p = c['problem']
        brake = c['brake_states']
        def debt(path):
            if not p.no:
                return []
            return np.maximum(p.clearance[:,1:5]-np.linalg.norm(path[None,2:6,:2]-p.context.mean_states[:,1:5,:2],axis=-1),0)
        candidates = []
        for j,x in enumerate(c['candidates']):
            v = p.evaluate(x)
            match = np.max(abs(v['states']-r['predicted']))
            candidates.append(dict(index=j,objective=v['objective'],guard=c['guarded_candidate'](x,v),
                              first_control=x[:2],logged_path_max_error=match,
                              preset_spec='initial guess' if j==0 else dict(acceleration=c['base'].limits['acceleration'][(j-1)//6],
                                  turn_steps=(8,14)[((j-1)%6)//3],yaw=(-1.5,0.,1.5)[(j-1)%3])))
        # Identify every evaluated trajectory which, after production projection,
        # yields the online path. This works even for optima that are not presets.
        closest = dict(error=1e10)
        seen = set()
        evaluate = p.evaluate
        def observed(x):
            v = evaluate(x)
            key = x.tobytes()
            if key not in seen:
                seen.add(key)
                projected = solver.project_controls(v['controls'],p.state[3],c['base'])
                path = solver.rollout(p.state,projected,.1)
                error = float(np.max(abs(path-r['predicted'])))
                if error<closest['error']:
                    closest.update(error=error,distinct_evaluation=len(seen),objective=v['objective'],
                                   guarded=c['guarded_candidate'](x,v),first_control=x[:2].tolist())
            return v
        with patch.object(p,'evaluate',observed):
            raw = minimize(c['fun'], c['x0'], **c['kwargs'])
        v = p.evaluate(raw.x)
        logpath = np.array(r['predicted'])
        raw_physical=solver.constraint_violation(v['states'][1:] if c['future_only'] else v['states'],v['controls'],c['base'])
        c['details'] = dict(closest_offline_evaluation=closest,raw_physical_violation=raw_physical,
                raw_geometric_violation=max(0.,-min(v['constraint'],default=0.)),
                raw_first_step_slack=max(v['slack'][:,0],default=0.),
                raw_passes_guard=c['guarded_candidate'](raw.x,v),prior=c['prior'],presets=candidates, best_preset_before_minimize=next((j for j,x in
                enumerate(c['candidates']) if c['best'] is not None and np.array_equal(x,c['best'][0])),None),
                matching_presets=[s['index'] for s in candidates if s['logged_path_max_error']<1e-9],
                raw_status=int(raw.status),raw_message=raw.message,nit=raw.nit,raw_violation=solver.IntegratedSolver._violation(v,c['base'],c['future_only']),
                logged_debt=debt(logpath),braking_debt=debt(brake),
                logged_beats_braking=solver.escape_better_than_braking(logpath,brake,p.context,p.clearance,
                     .3+p.obstacle_radii,.02,.1) if p.no else None,logged_message=r.get('message'))
        return raw
    c=capture(name,q,rs,run,history=history)
    out=c['details']
    out.update(history_source=sources.get(c['prior'],'cold'),replay_reason=c['result']['fallback_reason'], replay_accepted=c['result']['accepted'],
               replay_logged_path_max_error=np.max(abs(np.array(c['result']['states'])-r['predicted'])))
    return out


def reachability(q,r,name):
    """A conservative box containing every input-bounded Euler trajectory at each knot.
    A negative upper bound on distance minus a floor proves infeasibility.
    """
    c=capture(name,q,r)
    p=c['problem']
    dt=p.config['model']['dt']
    limits=c['base'].limits
    lo=hi=p.state[:2].copy()
    dyn,wall=[],[]
    for k in range(p.n):
        yaw=p.state[2]+k*dt*np.array(limits['yaw_rate'])
        speeds=np.clip(p.state[3]+k*dt*np.array(limits['acceleration']),*limits['speed']) if k else [p.state[3]]
        # sin and cos extrema occur at multiples of pi/2 or at endpoints.
        crit=np.arange(np.ceil(yaw[0]*2/np.pi),np.floor(yaw[1]*2/np.pi)+1)*np.pi/2
        angles=np.r_[yaw,crit]
        dirs=np.array([np.cos(angles),np.sin(angles)]).T
        velocities=dirs[:,None,:]*np.array(speeds)[None,:,None]
        lo=lo+dt*velocities.min(axis=(0,1))
        hi=hi+dt*velocities.max(axis=(0,1))
        def upper(centers,floor):
            return np.linalg.norm(np.maximum(abs(centers-lo),abs(centers-hi)),axis=1)-floor
        if p.no:
            dyn.append(upper(p.context.mean_states[:,k,:2],p.dynamic_floor[:,k]))
        if p.nstatic:
            wall.append(upper(p.static_obstacles[:,:2],p.static_floor[:,k]))
    v=p.evaluate(c['x0'])
    return dict(immutable_first_constraints=v['constraint'][::p.n],dynamic_upper_by_step=dyn,
                static_upper_by_step=wall,best_before_slsqp=c['best'] is not None)


def timeline(name):
    q,rs,ticks = load_trace(name)
    rec = Recording(name)
    cfg = ShadowEngine(config_path(name)).config
    metrics = json.loads((directory(name)/'posthoc_metrics.json').read_text())
    closest = rec.closest(metrics['first_request_ros'],metrics['goal_stamp_ros'] or max(r['stamp'] for r in rec.rows['odom']))
    peak = min(q,key=lambda i:abs(q[i]['state_stamp']-closest['stamp']))
    crossing = name==NOMINAL[0]
    hard = next((i for i,v in q.items() if min(gaps(v)[0],default=10)<.02),None)
    stall = None
    if crossing:
        od = sorted(rec.rows['odom'],key=lambda row:row['stamp'])
        xy = np.array([r['position'][:2] for r in od])
        dtol = cfg['base'].simulation['position_tolerance']
        dist = np.linalg.norm(xy-xy[-1],axis=1)
        entry = int(np.flatnonzero(dist>dtol)[-1]+1)
        stall = dict(stamp=od[entry]['stamp'], final_stamp=od[-1]['stamp'],radius=dtol,
                     end_position=xy[-1],first_line=od[entry]['line'],final_line=od[-1]['line'])
    anchor = min(q,key=lambda i:abs(q[i]['state_stamp']-stall['stamp'])) if crossing else peak
    anchor_t = stall['stamp'] if crossing else closest['stamp']
    onset = next((i for i,v in q.items() if anchor_t-15<=v['ros']<=anchor_t and conditions(v,rs.get(i,{}))),None)
    ref = onset or anchor
    start = min(max(min(q),ref-20),next(i for i,v in q.items() if v['ros']>=q[ref]['ros']-8))
    end = max(peak,anchor+39) if crossing else peak
    raw_window = (16.5,20.5) if crossing else (17.5,24.5) if name==NOMINAL[3] else None
    if raw_window:
        end=max(end,max(i for i in q if q[i]['ros']<=raw_window[1]))
    ranges={NOMINAL[1]:range(65,81),NOMINAL[2]:range(170,186)}
    history,sources = history_to(name,q,rs,ranges[name].stop-1) if name in ranges else ({},{})
    frames = []
    landmarks={NOMINAL[0]:[131,132,135,161,162],NOMINAL[1]:[91,92,93,94,96],
               NOMINAL[2]:[171,172,173,191,192,193],NOMINAL[3]:[142,146,150,157,173,182,198,203,219]}
    for i in q:
        if start<=i<=end:
            f=frame(q[i],rs.get(i,{}),ticks[i],rec,cfg,raw_window)
            if i in landmarks.get(name,()) and i in rs:
                f['reachability']=reachability(q[i],rs,name)
            if i in ranges.get(name,()) and i in rs:
                f['escape_replay']=escape_replay(name,q[i],rs,history,sources)
            frames.append(f)
    events=[]
    last_state=last_handoff=None
    for row in read_rows(directory(name)/'controller.jsonl'):
        event=row['event']
        if event=='state':
            last_state={k:row[k] for k in ('line','stamp','v')}
        if event=='plan_handoff':
            last_handoff={k:row[k] for k in ('line','plan_id','ros','v','omega')}
        if ('stop' in event or event in ('retained_plan_recheck_rejected','lidar_speed_limit')) and q[start]['ros']<=row.get('ros',-1)<=q[end]['ros']:
            events.append(dict(**row,last_state=last_state,last_handoff=last_handoff))
    if stall:
        trapped=[(q[i],r) for i,r in rs.items() if q[i]['state_stamp']>=stall['stamp']]
        breached=[(v,r) for v,r in trapped if min(gaps(v)[0],default=1)<.02]
        near_wall=0
        for v,_ in breached:
            circles=np.asarray(v['static_obstacles'])
            near_wall+=int(rec.wall(circles[np.argmin(gaps(v)[0]),:2])<=.35)
        stall.update(hard_breach_nearest_wall=near_wall,result_count=len(trapped),rejected=sum(r.get('accepted') is False for _,r in trapped),
                     static_hard_breach=len(breached),hard_breach_rejected=sum(r.get('accepted') is False for _,r in breached))
    return dict(supervisor_events=events,trial=name,onset=onset,anchor=anchor,peak=peak,closest=closest,frames=frames,
                first_static_hard=hard,stall=stall,anchor_basis='first odometry sample permanently within goal tolerance of final stranded position' if crossing else 'closest supported cylinder sample',
                metrics={k:metrics[k] for k in ('arrival_s','safe_arrival','low_speed_duration_s','min_wall_gap_m','min_circle_gap_m')},
                unassigned_ticks=[{k:t.get(k) for k in ('line','ros','v','omega','reason')}
                    for t in ticks[None] if q[start]['ros']<=t['ros']<=q[end]['ros']])


if __name__=='__main__':
    rows = []
    trials = {}
    for name in TRIALS+[MIX]:
        a = trials[name] = timeline(name)
        i = a['onset']
        f = next((f for f in a['frames'] if f['plan_id']==i),{})
        rows.append(dict(trial=name,onset=i,onset_ros=f.get('ros'),triggers='|'.join(f.get('triggers',[])),
                         start=a['frames'][0]['plan_id'],end=a['frames'][-1]['plan_id'],peak=a['peak'],
                         closest_stamp=a['closest']['stamp'],closest_gap=a['closest']['gap'],**a['metrics']))
        print(name,i,a['peak'],flush=True)
    dump('onset_timelines.json',trials)
    write_csv('onset_summary.csv',rows)
