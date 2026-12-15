"""Scenario selection and exact polygon geometry for de Groot et al."""
import numpy as np
from scipy.special import gammaln, logsumexp


def scenario_log_bound(sample_size, epsilon, s_bar, removal_count):
    s = np.arange(s_bar, dtype=float)
    p = sample_size - removal_count
    if p < s_bar:
        return np.inf
    log_choose = lambda n, k: gammaln(n + 1) - gammaln(k + 1) - gammaln(n - k + 1)
    return float(log_choose(sample_size, removal_count) + logsumexp(
        log_choose(p, s) + (p - s) * np.log1p(-epsilon)))


def compute_scenario_sample_size(epsilon, beta, s_bar, removal_count):
    if not (0 < epsilon < 1 and 0 < beta < 1 and s_bar > 0 and removal_count >= 0):
        raise ValueError('invalid scenario parameters')
    lo = removal_count + s_bar - 1
    hi = max(2 * lo, 100)
    while scenario_log_bound(hi, epsilon, s_bar, removal_count) > np.log(beta):
        hi *= 2
    while hi - lo > 1:
        middle = (lo + hi) // 2
        if scenario_log_bound(middle, epsilon, s_bar, removal_count) <= np.log(beta):
            hi = middle
        else:
            lo = middle
    return hi


class ScenarioBatch:
    def __init__(self, sample_size=53050, seed=20261032, retain_fraction=.05):
        rng = np.random.default_rng(seed)
        u = rng.random((sample_size, 2))
        r = np.sqrt(-2 * np.log(np.maximum(u[:, 0], np.finfo(float).tiny)))
        angle = 2 * np.pi * u[:, 1]
        self.full = r[:, None] * np.column_stack((np.cos(angle), np.sin(angle)))
        self.cut = float(np.quantile(r, 1 - retain_fraction))
        self.indices = np.flatnonzero(r >= self.cut)

    def closest(self, position, mean, factor, count=200):
        """Exact nearest sample indices; certify shell or fall back to full set.

        Singular-value bounds certify that no discarded sample can be closer,
        including under anisotropic covariance transformations.
        """
        position, mean, factor = map(np.asarray, (position, mean, factor))
        delta = position - mean
        whitened = np.linalg.solve(factor, delta)
        shell_delta = self.full[self.indices] @ factor.T - delta
        distances = np.einsum('ij,ij->i', shell_delta, shell_delta)
        if count >= len(distances):
            raise ValueError('count must be smaller than shell size')
        chosen = np.argpartition(distances, count - 1)[:count]
        lower = max(0., np.linalg.norm(whitened) - self.cut) * np.linalg.svd(factor, compute_uv=False)[-1]
        if np.max(distances[chosen]) <= lower * lower:
            return self.indices[chosen], True
        all_delta = self.full @ factor.T - delta
        distances = np.einsum('ij,ij->i', all_delta, all_delta)
        return np.argpartition(distances, count - 1)[:count], False

    def polygon(self, position, mean, factor, radius, checked_constraints=150,
                removal_count=50, polygon_range=3., max_facets=8):
        indices, shell = self.closest(position, mean, factor, checked_constraints + removal_count)
        z = self.full[indices]
        # Algorithm 2 discards the farthest samples from the predicted mean.
        offsets = z @ np.asarray(factor).T
        keep = np.argpartition(np.einsum('ij,ij->i', offsets, offsets), checked_constraints - 1)[:checked_constraints]
        samples = np.asarray(mean) + offsets[keep]
        # Coincident samples have no normal; all other half-spaces remain valid.
        samples = samples[np.linalg.norm(samples - position, axis=1) >= 1e-9]
        normals, bounds = scenario_halfspaces(position, samples, radius)
        vertices, active = prune_halfspaces(position, polygon_range, normals, bounds)
        empty = len(vertices) == 0
        if empty:
            active = np.argsort(bounds - normals @ position)[:max_facets]
        return normals[active], bounds[active], vertices, empty, shell


def clip_polygon(polygon, normal, bound, tolerance=1e-12):
    """Clip a convex polygon by normal @ point <= bound."""
    polygon = np.asarray(polygon, dtype=float).reshape(-1, 2)
    if not len(polygon):
        return polygon
    normal = np.asarray(normal, dtype=float)
    output = []
    previous = polygon[-1]
    previous_gap = float(bound - previous @ normal)
    for current in polygon:
        current_gap = float(bound - current @ normal)
        previous_inside = previous_gap >= -tolerance
        current_inside = current_gap >= -tolerance
        if current_inside != previous_inside:
            fraction = previous_gap / (previous_gap - current_gap)
            output.append(previous + fraction * (current - previous))
        if current_inside:
            output.append(current)
        previous, previous_gap = current, current_gap
    return np.asarray(output, dtype=float).reshape(-1, 2)


def scenario_halfspaces(position, samples, radius):
    """Construct linearized safe half-spaces A @ p <= b."""
    position = np.asarray(position, dtype=float)
    samples = np.asarray(samples, dtype=float)
    diff = samples - position
    norms = np.linalg.norm(diff, axis=-1)
    if np.any(norms < 1e-9):
        raise ValueError("linearization is undefined at a coincident sample")
    normal = diff / norms[..., None]
    bound = np.sum(normal * samples, axis=-1) - radius
    return normal, bound


def clipped_polygon(position, half_width, normals, bounds):
    """Return the intersection of a square with the supplied half-spaces."""
    x, y = np.asarray(position, dtype=float)
    if half_width <= 0:
        raise ValueError("half_width must be positive")
    d = half_width
    polygon = np.array([[x-d, y-d], [x+d, y-d], [x+d, y+d], [x-d, y+d]])
    normals, bounds = np.asarray(normals), np.asarray(bounds)
    if not len(normals):
        return polygon
    # A half-space containing all polygon vertices contains the entire convex
    # polygon. Recompute the most violated remaining constraint in one batch;
    # this produces exactly the same intersection with far fewer clips.
    while len(polygon):
        violation = np.max(normals @ polygon.T, axis=1) - bounds
        index = int(np.argmax(violation))
        if violation[index] <= 1e-12:
            break
        polygon = clip_polygon(polygon, normals[index], bounds[index])
    return polygon


def prune_halfspaces(position, half_width, normals, bounds, tolerance=1e-8):
    """Return polygon and indices whose constraints support nonzero edges."""
    polygon = clipped_polygon(position, half_width, normals, bounds)
    if len(polygon) < 3:
        return np.empty((0, 2)), np.empty(0, dtype=int)
    ends = np.roll(polygon, -1, axis=0)
    lengths = np.linalg.norm(ends - polygon, axis=1)
    normals, bounds = np.asarray(normals), np.asarray(bounds)
    on_start = np.abs(normals @ polygon.T - bounds[:, None]) <= tolerance
    on_end = np.abs(normals @ ends.T - bounds[:, None]) <= tolerance
    active = np.flatnonzero(np.any(on_start & on_end & (lengths > tolerance), axis=1))
    return polygon, active
