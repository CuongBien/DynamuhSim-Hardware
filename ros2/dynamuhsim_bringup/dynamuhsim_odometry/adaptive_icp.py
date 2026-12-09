"""Planar point-to-line ICP and directional LiDAR information."""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial import cKDTree


def wrap(yaw: float) -> float:
    return math.atan2(math.sin(yaw), math.cos(yaw))


def rotation(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(((c, -s), (s, c)))


def compose(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.r_[a[:2] + rotation(a[2]) @ b[:2], wrap(a[2] + b[2])]


def between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.r_[rotation(-a[2]) @ (b[:2] - a[:2]), wrap(b[2] - a[2])]


def compose_covariance(
    a: np.ndarray, b: np.ndarray, a_cov: np.ndarray, b_cov: np.ndarray,
) -> np.ndarray:
    """First-order composition in additive x, y, yaw coordinates."""
    rot = rotation(a[2])
    ja = np.eye(3)
    ja[:2, 2] = rot @ np.array((-b[1], b[0]))
    jb = np.eye(3)
    jb[:2, :2] = rot
    cov = ja @ a_cov @ ja.T + jb @ b_cov @ jb.T
    return (cov + cov.T) / 2


def scan_points(
    ranges: np.ndarray, angle_min: float, angle_increment: float,
    min_range: float, max_range: float, extrinsic: np.ndarray,
) -> np.ndarray:
    """Keep invalid beam slots so normals cannot bridge filtered returns."""
    valid = np.isfinite(ranges) & (ranges >= min_range) & (ranges <= max_range)
    angles = angle_min + np.arange(ranges.size) * angle_increment
    points = np.full((ranges.size, 2), np.nan)
    xy = ranges[valid, None] * np.column_stack((np.cos(angles[valid]), np.sin(angles[valid])))
    points[valid] = xy @ extrinsic[:2, :2].T + extrinsic[:2, 3]
    return points


@dataclass(frozen=True)
class IcpConfig:
    iterations: int = 18
    correspondence_m: float = 0.30
    line_neighbor_gap_m: float = 0.22
    line_fit_error_m: float = 0.025
    residual_m: float = 0.15
    huber_m: float = 0.035
    noise_floor_m: float = 0.025
    min_inliers: int = 35
    min_overlap: float = 0.25
    yaw_scale_m: float = 2.0
    weak_absolute: float = 0.025
    strong_absolute: float = 0.10
    weak_relative: float = 0.008
    strong_relative: float = 0.04
    # Neighboring beams and repeated scans are correlated. Limit their precision.
    max_effective_points: float = 35.0
    min_geometry_spread_m: float = 0.25
    max_rmse_m: float = 0.075
    max_position_correction_m: float = 0.45
    max_yaw_correction_rad: float = 0.30

    def __post_init__(self) -> None:
        positive = (
            self.iterations, self.correspondence_m, self.line_neighbor_gap_m,
            self.line_fit_error_m, self.residual_m, self.huber_m, self.noise_floor_m,
            self.yaw_scale_m, self.max_effective_points, self.min_geometry_spread_m,
            self.min_inliers, self.max_rmse_m, self.max_position_correction_m,
            self.max_yaw_correction_rad,
        )
        if not all(math.isfinite(value) and value > 0 for value in positive):
            raise ValueError("ICP distances, noise, and iteration/inlier limits must be positive")
        if not (
            0 < self.min_overlap <= 1
            and 0 <= self.weak_absolute < self.strong_absolute
            and 0 <= self.weak_relative < self.strong_relative <= 1
        ):
            raise ValueError("Invalid ICP overlap or observability thresholds")


class ReferenceScan:
    def __init__(self, beams: np.ndarray, config: IcpConfig) -> None:
        # Fit a line from two beams on either side, rejecting jumps and bends.
        if len(beams) < 5:
            beams = np.full((5, 2), np.nan)
        windows = np.lib.stride_tricks.sliding_window_view(beams, 5, axis=0)
        windows = windows.transpose(0, 2, 1)
        windows = windows[np.isfinite(windows).all(axis=(1, 2))]
        gaps = np.linalg.norm(np.diff(windows, axis=1), axis=2)
        windows = windows[(gaps.max(axis=1) <= config.line_neighbor_gap_m)]
        chord = windows[:, -1] - windows[:, 0]
        span = np.linalg.norm(chord, axis=1)
        keep = span > 0.008
        windows = windows[keep]
        normals = chord[keep][:, [1, 0]] * (-1, 1) / span[keep, None]
        offsets = np.einsum("nki,ni->nk", windows - windows[:, 2:3], normals)
        keep = np.max(np.abs(offsets), axis=1) <= config.line_fit_error_m
        self.points = windows[keep, 2]
        self.normals = normals[keep]
        self.tree = cKDTree(self.points)

    @property
    def count(self) -> int:
        return len(self.points)


@dataclass
class Match:
    pose: np.ndarray
    covariance: np.ndarray
    eigenvalues: np.ndarray
    eigenvectors: np.ndarray
    observability: np.ndarray
    inliers: int = 0
    overlap: float = 0.0
    rmse_m: float = math.nan
    iterations: int = 0
    status: str = "no_geometry"


@dataclass
class Linearization:
    hessian: np.ndarray
    gradient: np.ndarray
    eigenvalues: np.ndarray
    eigenvectors: np.ndarray
    observability: np.ndarray
    inliers: int
    overlap: float
    rmse: float
    spread: float


def linearize(
    points: np.ndarray, reference: ReferenceScan, pose: np.ndarray, config: IcpConfig,
) -> Linearization | None:
    rotated = points @ rotation(pose[2]).T
    transformed = rotated + pose[:2]
    distances, indices = reference.tree.query(transformed, distance_upper_bound=config.correspondence_m)
    near = np.isfinite(distances)
    indices = indices[near]
    normals = reference.normals[indices]
    residual = np.einsum("ni,ni->n", normals, transformed[near] - reference.points[indices])
    inlier = np.abs(residual) <= config.residual_m
    count = int(inlier.sum())
    if count == 0:
        return None
    residual, normals = residual[inlier], normals[inlier]
    points_rot = rotated[near][inlier]
    dtheta = -normals[:, 0] * points_rot[:, 1] + normals[:, 1] * points_rot[:, 0]
    jacobian = np.column_stack((normals, dtheta / config.yaw_scale_m))
    weights = config.huber_m / np.maximum(config.huber_m, np.abs(residual))
    support = float(weights.sum())
    weighted_jac = jacobian.T * weights
    normalized_h = (weighted_jac @ jacobian) / support
    eigenvalues, vectors = np.linalg.eigh(normalized_h)
    eigenvalues = np.maximum(eigenvalues, 0.0)
    ratios = eigenvalues / max(eigenvalues[-1], 1e-12)
    absolute = (eigenvalues - config.weak_absolute) / (config.strong_absolute - config.weak_absolute)
    relative = (ratios - config.weak_relative) / (config.strong_relative - config.weak_relative)
    observability = np.clip(np.minimum(absolute, relative), 0.0, 1.0)
    rmse = math.sqrt(float(weights @ np.square(residual)) / support)
    precision = min(support, config.max_effective_points) / max(config.noise_floor_m, rmse) ** 2
    return Linearization(
        normalized_h * precision, (weighted_jac @ residual) * (precision / support),
        eigenvalues, vectors, observability, count, count / len(points), rmse,
        float(np.linalg.norm(np.std(points_rot, axis=0))),
    )


def match_scan(
    beams: np.ndarray, reference: ReferenceScan, seed: np.ndarray,
    prior: np.ndarray, prior_cov: np.ndarray, config: IcpConfig, directional: bool,
) -> Match:
    """Estimate the current base pose in the reference base frame."""
    result = Match(seed.copy(), prior_cov.copy(), np.zeros(3), np.eye(3), np.zeros(3))
    points = beams[np.isfinite(beams).all(axis=1)]
    if min(len(points), reference.count) < config.min_inliers:
        return result

    to_scaled = np.diag((1.0, 1.0, config.yaw_scale_m))
    to_pose = np.diag((1.0, 1.0, 1.0 / config.yaw_scale_m))
    prior_var, prior_vec = np.linalg.eigh(to_scaled @ prior_cov @ to_scaled)
    prior_precision = (prior_vec / np.maximum(prior_var, 1e-9)) @ prior_vec.T
    pose = seed.copy()

    for iteration in range(config.iterations + 1):
        system = linearize(points, reference, pose, config)
        if system is None:
            break
        result.inliers = system.inliers
        result.overlap = system.overlap
        result.rmse_m = system.rmse
        result.eigenvalues = system.eigenvalues
        result.eigenvectors = system.eigenvectors
        result.observability = system.observability
        result.iterations = iteration
        if (system.inliers < config.min_inliers or system.overlap < config.min_overlap
                or system.spread < config.min_geometry_spread_m):
            result.status = "low_support"
            break

        hessian, gradient = system.hessian, system.gradient
        if directional:
            q = system.eigenvectors
            attenuation = system.observability
            hessian = (q * (np.diag(q.T @ hessian @ q) * attenuation)) @ q.T
            gradient = q @ (attenuation * (q.T @ gradient))
        posterior = hessian + prior_precision
        error = pose - prior
        error[2] = wrap(error[2])
        delta = -np.linalg.solve(posterior + np.eye(3) * 1e-6,
                                 gradient + prior_precision @ (to_scaled @ error))
        if np.linalg.norm(delta) <= 0.0005:
            # Refresh against the final correspondences; damping never enters covariance.
            break
        if iteration == config.iterations:
            break
        step = to_pose @ (delta * min(1.0, 0.10 / np.linalg.norm(delta)))
        pose += step
        pose[2] = wrap(pose[2])

    if system is None or result.status == "low_support":
        return result
    if iteration == config.iterations and np.linalg.norm(delta) > 0.004:
        result.status = "no_convergence"
        return result
    if system.rmse > config.max_rmse_m:
        result.status = "high_residual"
        return result
    correction = between(seed, pose)
    if (np.linalg.norm(correction[:2]) > config.max_position_correction_m
            or abs(correction[2]) > config.max_yaw_correction_rad):
        result.status = "large_correction"
        return result
    if directional and not np.any(system.observability > 0):
        result.status = "unobservable"
        return result
    result.pose = pose
    result.covariance = to_pose @ np.linalg.solve(posterior, to_pose)
    result.covariance = (result.covariance + result.covariance.T) / 2
    result.status = "matched"
    return result
