"""Obstacle motion and fail-closed geometry checks for the R3 demonstrations."""
import math

RADIUS = .2
MIN_OBSTACLE_CLEARANCE = .05
DUAL_B_MIN_X = 1.7


def obstacle_position(scene, name, elapsed):
    if scene == 'fault': return (1.2, -.9)
    if scene == 'crossing': return (1.1, -1.5 + .12*elapsed)
    if scene == 'head_on': return (2.2 - .08*elapsed, 0.)
    if scene == 'head_on_long': return (4.0 - .08*elapsed, 0.)
    if scene == 'occlusion_cross':
        return (1.1, -0.9 + .22*elapsed) if name == 'r3_a' else (2.4, -.12 + .04*elapsed)
    if scene == 'dual':
        return ((1.1, -1.5+.12*elapsed) if name == 'r3_a'
                else (max(DUAL_B_MIN_X, 2.4-.08*elapsed), .6 + .12*max(0., elapsed-8.75)))
    raise ValueError('unsupported scene')


def validate_geometry(scene, static=None):
    """Guarantee obstacle paths remain separated, irrespective of clock skew.

    The crossing obstacle follows x=1.1 forever; the second dual obstacle
    stays at x>=1.7. For a static circle we use a conservative whole-line
    distance, rather than relying on timing or Gazebo kinematic contacts.
    """
    required = 2*RADIUS + MIN_OBSTACLE_CLEARANCE
    if scene == 'dual' and DUAL_B_MIN_X-1.1 < required:
        raise ValueError('dual obstacle paths can overlap')
    if static is None:
        return
    if scene != 'crossing':
        raise ValueError('static cylinder is supported only with the crossing scene')
    x, y, radius = static
    if not all(math.isfinite(v) for v in (x, y, radius)) or radius <= 0:
        raise ValueError('invalid static cylinder')
    if abs(x-1.1) < radius + RADIUS + MIN_OBSTACLE_CLEARANCE:
        raise ValueError('crossing obstacle path overlaps the static cylinder')
