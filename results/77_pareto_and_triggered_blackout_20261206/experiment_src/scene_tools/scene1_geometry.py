"""Bounded cylinder paths in the open central corridor and behind its L wall."""
import math

RADIUS = .2
ROBOT_START = (0., -1.)
ROBOT_GOAL = (0., 4.)
ROBOT_YAW = math.pi/2


def bounded_cosine(t, low, high, speed, phase=0., reverse=False):
    """Bounded, differentiable motion with a specified maximum speed.

    Unlike a triangular patrol, reversals have finite acceleration, so the
    trajectory does not inject an instantaneous velocity jump into the KF.
    """
    amplitude=(high-low)/2
    offset=amplitude*math.cos(max(0.,t)*speed/amplitude+phase)
    return (low+high)/2 + (-offset if reverse else offset)


def models(scene):
    if scene not in ('crossing','dual','mixed','occlusion'):
        raise ValueError('unsupported scene1 scenario')
    return ('r3_a','r3_b') if scene=='dual' else ('r3_a','r3_static') if scene=='mixed' else ('r3_a',)


def _canonical_position(scene, name, elapsed):
    if name not in models(scene) or not math.isfinite(elapsed):
        raise ValueError('invalid scene1 trajectory input')
    if name=='r3_static': return (1.4,0.)
    if scene=='occlusion':
        # Entire path lies above the horizontal arm (top y=2); it never
        # teleports through the solid wall. Patrols reveal, hide and re-reveal.
        # Normal corner-occlusion profile: v_max=.45, a_max=v_max**2/.6=.3375.
        return (bounded_cosine(elapsed,-3.2,-2.0,.45,reverse=True),2.9)
    if name=='r3_b':return (bounded_cosine(elapsed,-1.1,1.8,.25,phase=.6,reverse=True),3.3)
    return (bounded_cosine(elapsed,-1.1,1.8,.25,phase=.6),1.2)


def validate_geometry(map_path):
    """Audit whole spatial paths, including asynchronous cylinder positions."""
    import numpy as np
    from evaluate_wall_smoke import occupied_boxes, segment_box_distance
    boxes=occupied_boxes(np.loadtxt(map_path,dtype=int))
    segments={'crossing':[((-1.1,1.2),(1.8,1.2))],
              'dual':[((-1.1,1.2),(1.8,1.2)),((-1.1,3.3),(1.8,3.3))],
              'mixed':[((-1.1,1.2),(1.8,1.2)),((1.4,0.),(1.4,0.))],
              'occlusion':[((-3.2,2.9),(-2.,2.9))]}
    minima={}
    for scene,paths in segments.items():
        gap=min(segment_box_distance(a,b,box)-RADIUS for a,b in paths for box in boxes)
        if gap < .5+.05:
            raise ValueError(f'{scene}: path violates wall-disc inflation allowance: {gap}')
        minima[scene]=gap
    # Dual paths are separated in Y and the mixed static cylinder is below
    # the crossing path; these hold for any update skew, not just sampled t.
    if 3.3-1.2 < 2*RADIUS+.05 or 1.2-0. < 2*RADIUS+.05:
        raise ValueError('cylinder paths overlap')
    return minima


def position(scene,name,elapsed,variation=None):
    """Same spatial paths; phase, speed and a hold-before-start are trial inputs.

    Delay activation is C0, not necessarily C1 for arbitrary phase: no hidden
    smoothing changes the requested perturbation. Actual motion is audited.
    """
    if variation is None:return _canonical_position(scene,name,elapsed)
    if name not in models(scene) or not math.isfinite(elapsed):raise ValueError('invalid trajectory')
    if name=='r3_static':return (1.4,0.)
    phase=float(variation['phase_offset_rad']);speed=float(variation['speed_multiplier']);delay=float(variation['start_delay_s'])
    if not all(math.isfinite(x) for x in (phase,speed,delay)) or not .8<=speed<=1.2 or not 0<=delay<=3:raise ValueError('invalid frozen variation')
    t=max(0.,elapsed-delay)
    if scene=='occlusion':return (bounded_cosine(t,-3.2,-2.,.45*speed,phase=phase,reverse=True),2.9)
    return (bounded_cosine(t,-1.1,1.8,.25*speed,phase=.6+phase,reverse=name=='r3_b'),3.3 if name=='r3_b' else 1.2)
