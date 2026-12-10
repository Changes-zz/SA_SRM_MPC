"""Read-only display of the final plan's already weighted objective terms."""
import math

from builtin_interfaces.msg import Duration
from visualization_msgs.msg import Marker


def cost_marker(header, origin, costs):
    marker = Marker()
    marker.header = header
    # Replace the old SRM text in existing RViz sessions on the same topic/ID.
    marker.ns, marker.id = 'mpc_risk', 0
    marker.action = Marker.DELETE
    try:
        values = dict(costs)
        terms = [float(values[key]) for key in ('goal', 'control', 'risk', 'slack')]
        total = float(values['total'])
        if (not all(math.isfinite(v) and v >= 0 for v in (*terms, total)) or
                not math.isclose(sum(terms), total, rel_tol=1e-8, abs_tol=1e-8)):
            return marker
    except (TypeError, ValueError, KeyError, OverflowError):
        return marker
    marker.type, marker.action = Marker.TEXT_VIEW_FACING, Marker.ADD
    marker.pose.position.x = float(origin[0]) + 1.7
    marker.pose.position.y = float(origin[1])
    marker.pose.position.z = 2.0
    marker.pose.orientation.w = 1.
    marker.scale.z = .24
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., 1., .2, 1.
    marker.text = '\n'.join(('MPC costs', *(f'{name}: {value:.4g}' for name, value in zip(
        ('Goal', 'Control', 'Risk (weighted)', 'Slack', 'TOTAL'), (*terms, total)))))
    # Stale/rejected plans must not leave apparently current diagnostics.
    marker.lifetime = Duration(sec=0, nanosec=400_000_000)
    return marker
