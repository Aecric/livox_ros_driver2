"""Stationary dual-lidar calibration. All transforms map secondary into primary."""

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


FIELDS = ('x_m', 'y_m', 'z_m', 'roll_deg', 'pitch_deg', 'yaw_deg')


def from_config(pose):
    values = [pose[name] for name in FIELDS]
    if not all(type(x) in (float, int) and np.isfinite(x) for x in values):
        raise ValueError('Expected six finite numbers in secondary_to_primary')
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler('xyz', values[3:], degrees=True).as_matrix()
    transform[:3, 3] = values[:3]
    return transform


def to_config(transform):
    angles = Rotation.from_matrix(transform[:3, :3]).as_euler('xyz', degrees=True)
    return dict(zip(FIELDS, np.round(np.r_[transform[:3, 3], angles], 7).tolist()))


def apply(transform, xyz):
    return xyz @ transform[:3, :3].T + transform[:3, 3]


def difference(a, b):
    angle = Rotation.from_matrix(a[:3, :3] @ b[:3, :3].T).magnitude()
    return np.linalg.norm(a[:3, 3] - b[:3, 3]), np.degrees(angle)


def stable_mean(estimates):
    """Require agreement between every pair, including the two extremes."""
    for i, a in enumerate(estimates):
        for b in estimates[:i]:
            distance, angle = difference(a, b)
            if distance > 0.02 or angle > 0.2:
                return None
    result = np.eye(4)
    result[:3, 3] = np.mean([t[:3, 3] for t in estimates], axis=0)
    result[:3, :3] = Rotation.from_matrix([t[:3, :3] for t in estimates]).mean().as_matrix()
    return result


def _voxel(xyz, size, limit):
    # Keep real returns near occlusion boundaries. Sample occupied cells uniformly.
    cells = np.floor(xyz / size).astype(np.int64)
    keys = (cells[:, 0] * 65536 + cells[:, 1]) * 65536 + cells[:, 2]
    indices = np.unique(keys, return_index=True)[1]
    if len(indices) > limit:
        indices = np.random.default_rng(0).choice(indices, limit, replace=False)
    return xyz[indices].astype(np.float64)


class _Planes:
    def __init__(self, xyz, size):
        points = _voxel(xyz, size, 30000)
        if len(points) < 300:
            raise ValueError('Too few primary points, check range and scene')
        distances, indices = cKDTree(points).query(points, k=12)
        neighbors = points[indices]
        neighbors -= neighbors.mean(axis=1, keepdims=True)
        values, vectors = np.linalg.eigh(neighbors.transpose(0, 2, 1) @ neighbors)
        # Discard isolated returns, edges and line-like neighborhoods.
        valid = ((distances[:, -1] < max(0.5, 4 * size)) &
                 (values[:, 0] < 0.15 * values[:, 1]) &
                 (values[:, 1] > 0.08 * values[:, 2]))
        self.points = points[valid]
        self.normals = vectors[valid, :, 0]
        if len(self.points) < 250:
            raise ValueError('Too few planar surfaces in the primary scan')
        self.tree = cKDTree(self.points)

    def match(self, xyz, radius):
        distances, indices = self.tree.query(xyz, distance_upper_bound=radius)
        mask = np.isfinite(distances)
        indices = indices[mask]
        normals = self.normals[indices]
        errors = np.einsum('ij,ij->i', xyz[mask] - self.points[indices], normals)
        return xyz[mask], normals, errors


def _refine(planes, source, transform, radius, scale):
    """Robust point-to-plane ICP, with a left increment in the primary frame."""
    for _ in range(18):
        xyz, normals, errors = planes.match(apply(transform, source), radius)
        if len(errors) < max(200, 0.12 * len(source)):
            raise ValueError('Too little overlap, check initial pose and common field of view')
        weights = 1 / (1 + (errors / scale) ** 2)
        jacobian = np.column_stack((np.cross(xyz, normals), normals))
        weighted = jacobian.T * weights
        hessian = weighted @ jacobian
        # Normalize the rotational columns by scene range before comparing
        # eigenvalues. A floor or a single wall cannot constrain all six DoF.
        length = np.sqrt(np.mean(np.sum(xyz ** 2, axis=1)))
        units = np.array([1 / length] * 3 + [1.] * 3)
        eigen = np.linalg.eigvalsh(units[:, None] * hessian * units)
        # Normal estimation noise can make two planes appear full rank.
        # Require actual surfaces facing the weakest translation direction.
        weak = np.linalg.eigh(hessian[3:, 3:])[1][:, 0]
        support = weights[np.abs(normals @ weak) > 0.4].sum() / weights.sum()
        if eigen[0] < 0.002 * eigen[-1] or support < 0.025:
            raise ValueError('Degenerate geometry, include ground and two angled walls')
        step = np.linalg.solve(hessian, -(weighted @ errors))
        delta = np.eye(4)
        delta[:3, :3] = Rotation.from_rotvec(step[:3]).as_matrix()
        delta[:3, 3] = step[3:]
        transform = delta @ transform
        if np.linalg.norm(step[:3]) < 5e-5 and np.linalg.norm(step[3:]) < 0.0003:
            return transform
    raise ValueError('ICP did not converge, keep still and check initial pose')


def _score(planes, points):
    # Score held-out points. Penalize missing matches so losing overlap
    # cannot improve the score just by removing large residuals.
    _, _, errors = planes.match(points, 0.12)
    overlap = len(errors) / len(points)
    mse = np.mean(errors ** 2) if len(errors) else 0.12 ** 2
    cost = mse * overlap + 0.12 ** 2 * (1 - overlap)
    return float(overlap), float(np.sqrt(mse)), float(cost)


def calibrate(pairs, initial):
    """One independent window, with the last third reserved for validation."""
    split = len(pairs) * 2 // 3
    primary, secondary = (np.concatenate(group) for group in zip(*pairs[:split]))
    check_a, check_b = (_voxel(np.concatenate(group), 0.06, 12000)
                        for group in zip(*pairs[split:]))
    if min(len(check_a), len(check_b)) < 500:
        raise ValueError('Too few validation points')
    transform = initial
    for size, radius, scale in ((0.16, 0.65, 0.12), (0.06, 0.14, 0.025)):
        planes = _Planes(primary, size)
        source = _voxel(secondary, size, 12000)
        transform = _refine(planes, source, transform, radius, scale)
    distance, angle = difference(transform, initial)
    if distance > 0.5 or angle > 10:
        raise ValueError('Correction exceeds 0.5 m or 10 deg, check initial pose')
    self_overlap, self_rmse, _ = _score(planes, check_a)
    if self_overlap < 0.35 or self_rmse > 0.035:
        raise ValueError('Primary scans inconsistent, keep the rig and scene stationary')
    old_overlap, old_rmse, old_cost = _score(planes, apply(initial, check_b))
    overlap, rmse, cost = _score(planes, apply(transform, check_b))
    if overlap < 0.15 or overlap * len(check_b) < 200 or rmse > 0.035:
        raise ValueError(f'Poor validation overlap {overlap:.1%}, plane RMSE {rmse*1000:.1f} mm')
    if cost > old_cost + 0.0001:
        raise ValueError('Validation score deteriorated, check initial pose and scene')
    metrics = dict(initial_overlap=round(old_overlap, 4), overlap=round(overlap, 4),
                   initial_plane_rmse_mm=round(old_rmse * 1000, 2) if old_overlap else None,
                   plane_rmse_mm=round(rmse * 1000, 2))
    return transform, metrics
