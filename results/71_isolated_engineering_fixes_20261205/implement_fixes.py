from pathlib import Path
import yaml
P=Path(__file__).resolve().parent;S=P/'experiment_src'
f=S/'integration/solver.py';s=f.read_text();anchor='class IntegratedSolver:'
helper='''def objective_scaling(seed_value, options, solve_ftol):
    """Constant positive numerical scaling; physical costs and guards keep their units."""
    mode = options.get('objective_scale_mode', 'none')
    if mode == 'none':
        return 1., solve_ftol
    if mode == 'fixed':
        scale = float(options.get('objective_scale_value', 1000.))
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError('objective_scale_value must be finite and positive')
        return scale, solve_ftol / scale
    if mode == 'auto':
        target = float(options.get('objective_scale_target', 100.))
        if not np.isfinite(target) or target <= 0:
            raise ValueError('objective_scale_target must be finite and positive')
        scale = max(1., min(1e6, max(abs(seed_value['objective']),
                    float(np.linalg.norm(seed_value['gradient']))) / target))
        return scale, max(1e-11, solve_ftol / scale)
    raise ValueError('invalid objective_scale_mode')


'''
assert anchor in s and 'def objective_scaling' not in s;s=s.replace(anchor,helper+anchor)
s=s.replace('''            try:
                raw = minimize(lambda x: evaluate_for_solver(x)["objective"], x0, method="SLSQP",
                               jac=lambda x: evaluate_for_solver(x)["gradient"], bounds=bounds, constraints=constraints,''','''            scale, scaled_ftol = objective_scaling(seed_value, cfg['solver'], solve_ftol)
            try:
                raw = minimize(lambda x: evaluate_for_solver(x)["objective"] / scale, x0, method="SLSQP",
                               jac=lambda x: evaluate_for_solver(x)["gradient"] / scale, bounds=bounds, constraints=constraints,''')
s=s.replace('''                                        "ftol": solve_ftol})''','''                                        "ftol": scaled_ftol})
                raw.fun = float(raw.fun) * scale''');assert '"ftol": scaled_ftol' in s;f.write_text(s)
f=S/'sa_srm_mpc_ros/lidar_scene_policy.py';s=f.read_text();start=s.index('def dynamic_supported_static_indices');end=s.index('\ndef refine_fragmented_circles',start)
s=s[:start]+'''def dynamic_supported_static_indices(circles, segments, dynamic, stamp, tolerance=.03):
    """Fresh active tracks support contained scan fragments; slow tracks never erase circles."""
    fast, slow = [], []
    for o in dynamic:
        try:
            mean, radius = np.asarray(o['mean'], dtype=float), float(o['radius'])
            observed = float(o['last_observation_stamp'])
            if (o.get('status') == 'active' and mean.shape == (4,) and np.isfinite(mean).all() and
                    math.isfinite(radius) and radius > 0 and abs(observed-stamp) < 1e-6):
                (fast if np.linalg.norm(mean[2:]) >= .12 else slow).append((mean[:2], radius))
        except (KeyError, TypeError, ValueError):
            continue
    long_walls = []
    for segment in segments:
        points = np.asarray(segment, dtype=float)
        if points.shape == (2, 2) and np.isfinite(points).all() and np.linalg.norm(points[1]-points[0]) >= .7:
            long_walls.append(points)
    def wall_contiguous(points):
        for a, b in long_walls:
            axis = b-a
            t = np.clip((points-a) @ axis / (axis @ axis), 0., 1.)
            if np.any(np.linalg.norm(points-(a+t[:, None]*axis), axis=1) <= .05):
                return True
            # Protect short collinear continuations separated from an endpoint.
            unit = axis / np.linalg.norm(axis)
            chord = points[1]-points[0]
            length = np.linalg.norm(chord)
            perpendicular = np.abs((points-a)[:, 0]*unit[1]-(points-a)[:, 1]*unit[0])
            projection = (points-a) @ unit
            if (length > 0 and abs(chord @ unit) / length >= .98 and np.max(perpendicular) <= .05 and
                    np.max(projection) >= -.20 and np.min(projection) <= np.linalg.norm(axis)+.20):
                return True
        return False
    circle_indices, segment_indices = [], []
    for i, circle in enumerate(circles):
        c = np.asarray(circle, dtype=float)
        if c.shape == (3,) and np.isfinite(c).all() and c[2] > 0 and any(
                np.linalg.norm(c[:2]-center)+c[2] <= radius+tolerance for center, radius in fast):
            circle_indices.append(i)
    for i, segment in enumerate(segments):
        points = np.asarray(segment, dtype=float)
        if points.shape != (2, 2) or not np.isfinite(points).all():
            continue
        length = float(np.linalg.norm(points[1]-points[0]))
        if length < .7 and any(np.all(np.linalg.norm(points-center, axis=1) <= radius+tolerance)
                               for center, radius in fast):
            segment_indices.append(i)
        elif (not wall_contiguous(points) and any(length < min(.7, 2.*radius) and
                np.all(np.linalg.norm(points-center, axis=1) <= radius+tolerance) for center, radius in slow)):
            segment_indices.append(i)
    return circle_indices, segment_indices

''' + s[end:];f.write_text(s)
f=S/'sa_srm_mpc_ros/core.py';s=f.read_text();anchor='    def observe_clock(self, ros, steady):';helper='''    def clamp_minor_speed_limit(self, plan, limit, ros):
        """Retain a live plan only for a one-step reachable reduction; caller checks geometry."""
        if (self.plan is not plan or self.state is None or not finite(limit, ros, self.v_cmd) or
                ros + self.expiry_margin >= self.plan_end(plan) or
                self.v_cmd-limit > abs(self.acceleration[0])*self.dt+1e-9):
            return False
        self.v_cmd = min(self.v_cmd, limit)
        self.sent_v = min(self.sent_v, limit)
        return True

''';assert anchor in s;s=s.replace(anchor,helper+anchor);f.write_text(s)
f=S/'sa_srm_mpc_ros/node.py';s=f.read_text();old="""            if plan is not None and (changed or (limit < previous and getattr(self, 'deployment', 'sim') == 'sim')):
                self.supervisor.invalidate('occlusion speed limit' if limit < previous else 'scene changed', True)
                self.supervisor.stop_command(ros); self._publish_command(ros)
""";new="""            if plan is not None and (changed or (limit < previous and getattr(self, 'deployment', 'sim') == 'sim')):
                clamped = (not changed and limit < previous and
                           SafeMPC._static_plan_safe(self, plan, static, ros, steady) and
                           hasattr(self.supervisor, 'clamp_minor_speed_limit') and
                           self.supervisor.clamp_minor_speed_limit(plan, limit, ros))
                if clamped:
                    self.last_request_stamp = None
                    self.trace.emit('lidar_speed_limit_clamped', ros=ros, steady=steady,
                                    previous_limit=previous, limit=limit, v=self.supervisor.v_cmd,
                                    plan_id=plan.request.plan_id)
                else:
                    self.supervisor.invalidate('occlusion speed limit' if limit < previous else 'scene changed', True)
                    self.supervisor.stop_command(ros); self._publish_command(ros)
""";assert old in s;s=s.replace(old,new);f.write_text(s)
f=P/'configs/71_fixed/integration_config.yaml';v=yaml.safe_load(f.read_text());v['solver'].update(objective_scale_mode='fixed',objective_scale_value=1000.,objective_scale_target=100.);f.write_text(yaml.safe_dump(v,sort_keys=False))
f=P/'configs/71_fixed/lidar_config.yaml';v=yaml.safe_load(f.read_text());v['bridge'].update(segment_spacing=.4,max_static=64);f.write_text(yaml.safe_dump(v,sort_keys=False))
print('Three scoped fixes installed')
