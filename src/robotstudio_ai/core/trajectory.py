"""Rest-to-rest quintic joint timing and independent geometry/limit validation.

Each segment uses one scalar progress function for every joint. Its geometric
path is exactly the checked joint-linear segment, including at curved TCP paths.
No Cartesian straight-line claim, torque feasibility or jerk bound is implied.
"""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Annotated, Protocol

import numpy as np
from numpy.polynomial import Polynomial
from pydantic import Field, model_validator

from robotstudio_ai.core.motion_planning import (
    PathValidation,
    digest_json,
    path_digest,
    validate_path,
)
from robotstudio_ai.core.motion_schema import JointMotionLimits, JointPath
from robotstudio_ai.core.schema import Finite, Record

Positive = Annotated[Finite, Field(gt=0)]


def validate_motion_limits(model, limits: JointMotionLimits) -> None:
    limits = JointMotionLimits.model_validate(limits.model_dump())
    if limits.names != tuple(j.name for j in model.active_joints):
        raise ValueError("Motion limit names/order do not match robot")
    if limits.source_kind == "synthetic" and not model.provenance.synthetic:
        raise ValueError("Synthetic robot limits cannot be presented as real robot limits")
    for joint, velocity in zip(model.active_joints, limits.max_velocity, strict=True):
        if joint.velocity is not None and velocity > joint.velocity * (1 + 1e-10):
            raise ValueError(f"{joint.name}: requested velocity exceeds model limit")


def preview_motion_limits(model) -> JointMotionLimits:
    """Explicit opt-in example data, never an inferred manufacturer specification."""
    velocities, accelerations = [], []
    for joint in model.active_joints:
        value = 0.1 if joint.kind == "prismatic" else 0.25
        if model.provenance.synthetic and joint.velocity is not None:
            value = joint.velocity
        elif joint.velocity is not None:
            value = min(value, joint.velocity)
        velocities.append(value)
        accelerations.append(0.2 if joint.kind == "prismatic" else 0.5)
    return JointMotionLimits(
        names=tuple(j.name for j in model.active_joints),
        max_velocity=tuple(velocities),
        max_acceleration=tuple(accelerations),
        source_kind="synthetic" if model.provenance.synthetic else "user_declared",
        source="Synthetic Generic preview example"
        if model.provenance.synthetic
        else "User-selected preview example; NOT manufacturer specifications",
    )


def remove_duplicate_waypoints(path: JointPath) -> JointPath:
    points = [path.waypoints[0]]
    for q in path.waypoints[1:]:
        if q != points[-1]:
            points.append(q)
    return JointPath(names=path.names, waypoints=tuple(points), context=path.context)


@dataclass(frozen=True)
class TrajectorySample:
    time_s: float
    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    accelerations: tuple[float, ...]
    segment: int


class TimedTrajectory(Record):
    path: JointPath
    source_path_digest: str = Field(pattern=r"^[a-f0-9]{64}$")
    limits: JointMotionLimits
    speed_scale: Finite = Field(default=1, gt=0, le=1)
    segment_durations_s: tuple[Positive, ...]
    method: str = "rest_to_rest_quintic"

    @model_validator(mode="after")
    def structure(self):
        if self.method != "rest_to_rest_quintic":
            raise ValueError("Unknown trajectory method")
        if self.path.names != self.limits.names:
            raise ValueError("Trajectory path/limit joint names must match")
        if len(self.segment_durations_s) != len(self.path.waypoints) - 1:
            raise ValueError("Trajectory duration count must match path edges")
        times = np.cumsum(self.segment_durations_s)
        if not np.isfinite(times).all() or (len(times) > 1 and np.any(np.diff(times) <= 0)):
            raise ValueError("Trajectory times must be finite and strictly increasing")
        return self

    @property
    def duration_s(self) -> float:
        return float(np.cumsum(self.segment_durations_s)[-1]) if self.segment_durations_s else 0.0

    def evaluate(self, time_s: float) -> TrajectorySample:
        if not np.isfinite(time_s) or time_s < 0 or time_s > self.duration_s:
            raise ValueError("Preview time must lie inside the trajectory interval")
        count = len(self.path.names)
        if not self.segment_durations_s:
            return TrajectorySample(
                float(time_s), self.path.waypoints[0], (0.0,) * count, (0.0,) * count, 0
            )
        times = np.cumsum(self.segment_durations_s)
        index = min(int(np.searchsorted(times, time_s, side="right")), len(times) - 1)
        start = 0.0 if index == 0 else times[index - 1]
        duration = self.segment_durations_s[index]
        u = min(1.0, max(0.0, float((time_s - start) / duration)))
        # Endpoint derivatives are exactly zero, including floating-point joins.
        if time_s == self.duration_s:
            u = 1.0
        progress = u * u * u * (10 + u * (-15 + 6 * u))
        velocity = 30 * u * u * (1 - u) * (1 - u) / duration
        acceleration = 60 * u * (1 - u) * (1 - 2 * u) / (duration * duration)
        a, b = np.array(self.path.waypoints[index]), np.array(self.path.waypoints[index + 1])
        q = a + (b - a) * progress
        if u == 0:
            q = a
        if u == 1:
            q = b
        return TrajectorySample(
            float(time_s), tuple(q), tuple((b - a) * velocity), tuple((b - a) * acceleration), index
        )

    def samples(
        self, period_s: float = 0.02, max_samples: int = 20000
    ) -> tuple[TrajectorySample, ...]:
        if not np.isfinite(period_s) or period_s <= 0 or max_samples < 1:
            raise ValueError("Sampling period/budget must be positive")
        count = max(1, int(np.ceil(self.duration_s / period_s)) + 1) if self.duration_s else 1
        if count > max_samples:
            raise ValueError("Trajectory plot sample budget exceeded")
        return tuple(self.evaluate(float(t)) for t in np.linspace(0, self.duration_s, count))


class TrajectoryPlanner(Protocol):
    def parameterize(
        self, path: JointPath, model, limits: JointMotionLimits, *, speed_scale: float = 1.0
    ) -> TimedTrajectory: ...


class QuinticTimeParameterizer:
    """Analytic speed/acceleration extrema set duration; every waypoint stops."""

    def parameterize(self, path, model, limits, *, speed_scale=1.0) -> TimedTrajectory:
        path = JointPath.model_validate(path.model_dump())
        validate_motion_limits(model, limits)
        if not np.isfinite(speed_scale) or not 0 < speed_scale <= 1:
            raise ValueError("Speed scale must lie in (0,1]")
        if path.names != limits.names:
            raise ValueError("Path/limit names do not match")
        for q in path.waypoints:
            model.validate_positions(q)
        cleaned = remove_duplicate_waypoints(path)
        vmax = np.array(limits.max_velocity) * speed_scale
        amax = np.array(limits.max_acceleration) * speed_scale**2
        durations = []
        for a, b in zip(cleaned.waypoints, cleaned.waypoints[1:], strict=False):
            delta = np.abs(np.array(b) - a)
            velocity_time = np.max(1.875 * delta / vmax, initial=0.0)
            acceleration_time = np.max(np.sqrt((10 * np.sqrt(3) / 3) * delta / amax), initial=0.0)
            durations.append(float(max(0.02, velocity_time, acceleration_time) * (1 + 1e-9)))
        return TimedTrajectory(
            path=cleaned,
            source_path_digest=path_digest(path),
            limits=limits,
            speed_scale=speed_scale,
            segment_durations_s=tuple(durations),
        )


@dataclass(frozen=True)
class TrajectoryValidation:
    valid: bool
    reason: str
    trajectory_digest: str
    path_validation: PathValidation | None
    peak_velocity: tuple[float, ...]
    peak_acceleration: tuple[float, ...]


def trajectory_digest(trajectory: TimedTrajectory) -> str:
    return digest_json(trajectory.model_dump(mode="json"))


def _polynomial_peak(polynomial):
    roots = polynomial.deriv().roots()
    candidates = [0.0, 1.0] + [
        float(r.real) for r in roots if abs(r.imag) < 1e-10 and 0 <= r.real <= 1
    ]
    return max(abs(float(polynomial(u))) for u in candidates)


def validate_trajectory(
    trajectory: TimedTrajectory,
    model,
    document,
    token,
    *,
    expected_path: JointPath | None = None,
    checker=None,
    cancelled: Callable[[], bool] | None = None,
) -> TrajectoryValidation:
    """Independently check timing extrema and freshly recheck the actual path."""
    trajectory = TimedTrajectory.model_validate(trajectory.model_dump())
    signature = trajectory_digest(trajectory)
    validate_motion_limits(model, trajectory.limits)
    n = len(trajectory.path.names)
    peak_v, peak_a = np.zeros(n), np.zeros(n)

    def result(valid, reason, path_validation=None):
        return TrajectoryValidation(
            valid, reason, signature, path_validation, tuple(peak_v), tuple(peak_a)
        )

    if document.motion.limits is not None and (
        trajectory.limits != document.motion.limits
        or trajectory.speed_scale != document.motion.speed_scale
    ):
        return result(False, "motion_limits_changed")

    if expected_path is not None and (
        trajectory.source_path_digest != path_digest(expected_path)
        or trajectory.path != remove_duplicate_waypoints(expected_path)
    ):
        return result(False, "source_path_mismatch")
    poly = Polynomial([0, 0, 0, 10, -15, 6])
    velocity_peak, acceleration_peak = (
        _polynomial_peak(poly.deriv()),
        _polynomial_peak(poly.deriv(2)),
    )
    for a, b, duration in zip(
        trajectory.path.waypoints,
        trajectory.path.waypoints[1:],
        trajectory.segment_durations_s,
        strict=False,
    ):
        if cancelled is not None and cancelled():
            return result(False, "cancelled")
        delta = np.abs(np.array(b) - a)
        peak_v = np.maximum(peak_v, delta * velocity_peak / duration)
        peak_a = np.maximum(peak_a, delta * acceleration_peak / (duration * duration))
    vmax = np.array(trajectory.limits.max_velocity) * trajectory.speed_scale
    amax = np.array(trajectory.limits.max_acceleration) * trajectory.speed_scale**2
    if np.any(peak_v > vmax * (1 + 1e-10)) or np.any(peak_a > amax * (1 + 1e-10)):
        return result(False, "velocity_or_acceleration_exceeded")
    validation = validate_path(
        trajectory.path, model, document, token, checker=checker, cancelled=cancelled
    )
    if not validation.valid:
        return result(False, validation.reason, validation)
    return result(True, "timing_and_all_edges_valid", validation)
