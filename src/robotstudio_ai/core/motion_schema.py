"""Immutable joint-space planning inputs, contexts and portable project settings."""

from typing import Literal
from uuid import UUID

import numpy as np
from pydantic import Field, model_validator

from robotstudio_ai.core.schema import Finite, JointState, Record

Digest = str


class PlannerOptions(Record):
    random_seed: int = Field(default=922, ge=0, le=2147483647)
    step_size: Finite = Field(default=0.08, gt=0, le=1)
    goal_bias: Finite = Field(default=0.1, ge=0, le=1)
    time_budget_s: Finite = Field(default=10, gt=0, le=300)
    max_iterations: int = Field(default=2000, ge=1, le=100000)
    max_nodes: int = Field(default=4000, ge=2, le=200000)
    max_edge_checks: int = Field(default=10000, ge=1, le=200000)
    max_collision_samples: int = Field(default=200000, ge=1, le=2000000)
    shortcut_attempts: int = Field(default=40, ge=0, le=500)


class JointMotionLimits(Record):
    names: tuple[str, ...]
    max_velocity: tuple[Finite, ...]
    max_acceleration: tuple[Finite, ...]
    source_kind: Literal["synthetic", "user_declared"]
    source: str = Field(min_length=1, max_length=500)

    @model_validator(mode="after")
    def positive_limits(self):
        if len(set(self.names)) != len(self.names) or any(not n for n in self.names):
            raise ValueError("Motion limit names must be nonempty and unique")
        if len(self.names) != len(self.max_velocity) or len(self.names) != len(
            self.max_acceleration
        ):
            raise ValueError("Motion limit vectors must match joint names")
        if any(v <= 0 for v in (*self.max_velocity, *self.max_acceleration)):
            raise ValueError("Velocity and acceleration limits must be positive")
        if not self.source.strip():
            raise ValueError("Motion limits require an explicit source")
        return self


class MotionSetup(Record):
    start: JointState | None = None
    goal: JointState | None = None
    model_fingerprint: str | None = Field(default=None, pattern=r"^[a-f0-9]{64}$")
    limits: JointMotionLimits | None = None
    speed_scale: Finite = Field(default=1, gt=0, le=1)
    planner: PlannerOptions = PlannerOptions()


class MotionContext(Record):
    scene_id: UUID
    revision: int = Field(ge=0)
    scene_digest: str = Field(pattern=r"^[a-f0-9]{64}$")
    model_fingerprint: str = Field(pattern=r"^[a-f0-9]{64}$")


class JointPath(Record):
    names: tuple[str, ...]
    waypoints: tuple[tuple[Finite, ...], ...] = Field(min_length=1, max_length=200000)
    context: MotionContext

    @model_validator(mode="after")
    def joint_vectors(self):
        if len(set(self.names)) != len(self.names) or any(not n for n in self.names):
            raise ValueError("Path joint names must be unique")
        if any(len(q) != len(self.names) for q in self.waypoints):
            raise ValueError("Path waypoint dimensions must match joint names")
        return self


def joint_bounds(model, start, goal):
    """Finite sampling bounds; continuous windows are not physical joint limits."""
    lower, upper = [], []
    for j, a, b in zip(model.active_joints, start, goal, strict=True):
        lower.append(j.lower if j.lower is not None else min(a, b) - np.pi)
        upper.append(j.upper if j.upper is not None else max(a, b) + np.pi)
    return np.asarray(lower), np.asarray(upper)
