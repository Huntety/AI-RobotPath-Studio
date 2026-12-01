"""Deterministic bounded RRT-Connect, checked shortcuts and whole-path validation."""

import hashlib
import json
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from robotstudio_ai.core.collision import CollisionChecker, FCLSceneChecker
from robotstudio_ai.core.motion_schema import JointPath, MotionContext, PlannerOptions, joint_bounds
from robotstudio_ai.core.robot_model import RobotModel
from robotstudio_ai.core.scene import SceneDocument, SceneToken
from robotstudio_ai.scene_profiles import model_fingerprint

DEFAULT_PLANNER_OPTIONS = PlannerOptions()


def digest_json(value) -> str:
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()


def motion_context(model, document: SceneDocument, token: SceneToken) -> MotionContext:
    if document.id != token.scene_id:
        raise ValueError("Motion context scene/token mismatch")
    return MotionContext(
        scene_id=token.scene_id,
        revision=token.revision,
        scene_digest=digest_json(document.model_dump(mode="json")),
        model_fingerprint=model_fingerprint(model),
    )


def path_digest(path: JointPath) -> str:
    return digest_json(path.model_dump(mode="json"))


@dataclass(frozen=True)
class PathValidation:
    valid: bool
    complete: bool
    path_digest: str
    checked_edges: int
    collision_samples: int
    minimum_sampled_clearance_m: float | None
    reason: str


def validate_path(
    path: JointPath,
    model,
    document,
    token,
    *,
    checker=None,
    cancelled: Callable[[], bool] | None = None,
    max_samples: int = 200000,
    time_budget_s: float = 30,
) -> PathValidation:
    """Rebuild context and recheck every edge; a stored success flag is never trusted."""
    path = JointPath.model_validate(path.model_dump())
    if max_samples < 1 or not np.isfinite(time_budget_s) or time_budget_s <= 0:
        raise ValueError("Path validation budgets must be positive")
    deadline = time.monotonic() + time_budget_s

    def interrupted():
        return time.monotonic() >= deadline or (cancelled is not None and cancelled())

    signature = path_digest(path)

    def result(valid, complete, edges, samples, minimum, reason):
        return PathValidation(valid, complete, signature, edges, samples, minimum, reason)

    if path.context != motion_context(model, document, token):
        return result(False, False, 0, 0, None, "context_changed")
    if path.names != tuple(j.name for j in model.active_joints):
        return result(False, False, 0, 0, None, "joint_names_mismatch")
    for q in path.waypoints:
        model.validate_positions(q)
    engine = checker or FCLSceneChecker(model, document, token)
    if engine.token != token:
        raise ValueError("Collision checker token mismatch")
    samples, minimum = 0, None
    if interrupted():
        return result(False, False, 0, 0, None, "cancelled")
    first = engine.check(path.waypoints[0])
    samples += 1
    if first.closest is not None:
        minimum = first.closest.distance_m
    if not first.clear:
        return result(False, first.complete, 0, samples, minimum, "invalid_start")
    for i, (a, b) in enumerate(zip(path.waypoints, path.waypoints[1:], strict=False), start=1):
        if samples >= max_samples:
            return result(False, False, i - 1, samples, minimum, "sample_budget_exceeded")
        edge = engine.check_edge(a, b, cancelled=interrupted, max_samples=max_samples - samples)
        samples += edge.samples_checked
        if edge.report is not None and edge.report.closest is not None:
            value = edge.report.closest.distance_m
            minimum = value if minimum is None else min(minimum, value)
        if not edge.clear:
            return result(False, edge.complete, i, samples, minimum, edge.reason)
    if interrupted():
        return result(False, False, len(path.waypoints) - 1, samples, minimum, "cancelled")
    return result(True, True, len(path.waypoints) - 1, samples, minimum, "all_edges_clear")


@dataclass(frozen=True)
class TreeEdge:
    a: tuple[float, ...]
    b: tuple[float, ...]
    from_start: bool


@dataclass(frozen=True)
class PlannerProgress:
    iterations: int
    nodes: int
    edge_checks: int
    elapsed_s: float
    edges: tuple[TreeEdge, ...]


@dataclass(frozen=True)
class MotionPlan:
    success: bool
    reason: str
    path: JointPath | None
    validation: PathValidation | None
    raw_length: float
    optimised_length: float
    iterations: int
    nodes: int
    edge_checks: int
    collision_samples: int
    elapsed_s: float
    random_seed: int
    tree_edges: tuple[TreeEdge, ...]


class MotionPlanner(Protocol):
    def plan(
        self,
        model: RobotModel,
        document: SceneDocument,
        token: SceneToken,
        start: Sequence[float],
        goal: Sequence[float],
        options: PlannerOptions = DEFAULT_PLANNER_OPTIONS,
        **kwargs,
    ) -> MotionPlan: ...


@dataclass
class _Tree:
    nodes: list[np.ndarray]
    parents: list[int]
    from_start: bool

    def trace(self, index):
        points = []
        while index >= 0:
            points.append(self.nodes[index])
            index = self.parents[index]
        return points[::-1]


class _Stopped(Exception):
    pass


class RRTConnectPlanner:
    """Two trees in normalised joint space; no TCP-space collision shortcuts.

    Continuous joints use an explicit finite window around both requested values.
    They are not silently wrapped, so the checked path matches the requested q.
    """

    def plan(
        self,
        model,
        document,
        token,
        start,
        goal,
        options=DEFAULT_PLANNER_OPTIONS,
        *,
        cancelled: Callable[[], bool] | None = None,
        progress: Callable[[PlannerProgress], None] | None = None,
        checker: CollisionChecker | None = None,
    ) -> MotionPlan:
        options = PlannerOptions.model_validate(options.model_dump())
        start = np.asarray(model.validate_positions(start))
        goal = np.asarray(model.validate_positions(goal))
        context = motion_context(model, document, token)
        begin = time.monotonic()
        stop_reason = ""
        iterations, edge_checks, samples, nodes = 0, 0, 0, 2
        last_edge = None
        tree_edges = []
        rng = np.random.default_rng(options.random_seed)
        lo, hi = joint_bounds(model, start, goal)
        scale = np.maximum(hi - lo, 1e-12)
        engine = checker or FCLSceneChecker(model, document, token)
        if engine.token != token:
            raise ValueError("Planner/checker token mismatch")

        def stopped():
            nonlocal stop_reason
            if cancelled is not None and cancelled():
                stop_reason = "cancelled"
            elif time.monotonic() - begin >= options.time_budget_s:
                stop_reason = "time_budget_exceeded"
            elif edge_checks >= options.max_edge_checks:
                stop_reason = "edge_budget_exceeded"
            elif samples >= options.max_collision_samples:
                stop_reason = "sample_budget_exceeded"
            return bool(stop_reason)

        def guard():
            if stopped():
                raise _Stopped

        def report(success, reason, path=None, validation=None, raw=0.0, optimised=0.0):
            return MotionPlan(
                success,
                reason,
                path,
                validation,
                raw,
                optimised,
                iterations,
                nodes,
                edge_checks,
                samples,
                time.monotonic() - begin,
                options.random_seed,
                tuple(tree_edges),
            )

        def distance(a, b):
            return float(np.linalg.norm((a - b) / scale))

        def length(points):
            return sum(distance(a, b) for a, b in zip(points, points[1:], strict=False))

        def edge_clear(a, b):
            nonlocal edge_checks, samples, stop_reason, last_edge
            guard()

            # Check budgets before incrementing so the in-flight query may use
            # its complete allowance; its cancellation callback handles time/user.
            def interrupted():
                nonlocal stop_reason
                if cancelled is not None and cancelled():
                    stop_reason = "cancelled"
                elif time.monotonic() - begin >= options.time_budget_s:
                    stop_reason = "time_budget_exceeded"
                return bool(stop_reason)

            remaining = options.max_collision_samples - samples
            edge = engine.check_edge(a, b, cancelled=interrupted, max_samples=remaining)
            last_edge = edge
            edge_checks += 1
            samples += edge.samples_checked
            if stop_reason:
                raise _Stopped
            if not edge.complete and edge.reason not in {"sample_budget_exceeded", "cancelled"}:
                stop_reason = "incomplete_collision_check"
                raise _Stopped
            return edge.clear

        def extend(tree, target):
            nonlocal nodes
            guard()
            index = int(np.argmin([distance(q, target) for q in tree.nodes]))
            nearest = tree.nodes[index]
            delta = distance(nearest, target)
            if delta < 1e-12:
                return index, "reached" if np.array_equal(nearest, target) else "trapped"
            if nodes >= options.max_nodes:
                raise _Stopped("node_budget_exceeded")
            new = (
                target.copy()
                if delta <= options.step_size
                else (nearest + (target - nearest) * (options.step_size / delta))
            )
            if not edge_clear(nearest, new):
                return index, "trapped"
            tree.nodes.append(new)
            tree.parents.append(index)
            nodes += 1
            if len(tree_edges) < 4000:
                tree_edges.append(TreeEdge(tuple(nearest), tuple(new), tree.from_start))
            if progress is not None and nodes % 10 == 0:
                progress(
                    PlannerProgress(
                        iterations,
                        nodes,
                        edge_checks,
                        time.monotonic() - begin,
                        tuple(tree_edges[-10:]),
                    )
                )
            return len(tree.nodes) - 1, "reached" if np.array_equal(new, target) else "advanced"

        try:
            guard()
            for label, q in (("start", start), ("goal", goal)):
                guard()
                pose = engine.check(q)
                samples += 1
                if not pose.clear:
                    return report(
                        False, f"{label}_collision" if pose.complete else "missing_geometry"
                    )
            points = None
            if np.array_equal(start, goal):
                points = [start.copy()]
                nodes = 1
            elif edge_clear(start, goal):
                points = [start.copy(), goal.copy()]
            else:
                a, b = _Tree([start.copy()], [-1], True), _Tree([goal.copy()], [-1], False)
                for iteration_index in range(1, options.max_iterations + 1):
                    iterations = iteration_index
                    guard()
                    sample = b.nodes[0] if rng.random() < options.goal_bias else rng.uniform(lo, hi)
                    ia, status = extend(a, sample)
                    if status != "trapped":
                        while True:
                            ib, status_b = extend(b, a.nodes[ia])
                            if status_b != "advanced":
                                break
                        if status_b == "reached":
                            first, second = a.trace(ia), b.trace(ib)
                            points = (
                                first + second[::-1][1:]
                                if a.from_start
                                else second + first[::-1][1:]
                            )
                            break
                    a, b = b, a
                if points is None:
                    return report(False, "search_budget_exhausted")
            raw = length(points)
            for _ in range(options.shortcut_attempts):
                guard()
                if len(points) < 3:
                    break
                i, j = sorted(rng.choice(len(points), 2, replace=False))
                if j <= i + 1:
                    continue
                if distance(points[i], points[j]) + 1e-12 < length(
                    points[i : j + 1]
                ) and edge_clear(points[i], points[j]):
                    points = points[: i + 1] + points[j:]
            path = JointPath(
                names=tuple(j.name for j in model.active_joints),
                waypoints=tuple(tuple(float(v) for v in q) for q in points),
                context=context,
            )
            # Final verification is fresh, consumes the same budgets and cannot
            # be skipped by trusting the search's prior edge decisions.
            validation_start_samples = samples
            minimum = None
            if len(points) == 1:
                guard()
                pose = engine.check(points[0])
                samples += 1
                if not pose.clear:
                    return report(False, "final_validation_failed")
                if pose.closest is not None:
                    minimum = pose.closest.distance_m
            for x, y in zip(points, points[1:], strict=False):
                if not edge_clear(x, y):
                    return report(False, "final_validation_failed")
                if last_edge.report is not None and last_edge.report.closest is not None:
                    value = last_edge.report.closest.distance_m
                    minimum = value if minimum is None else min(minimum, value)
            if cancelled is not None and cancelled():
                return report(False, "cancelled")
            if time.monotonic() - begin >= options.time_budget_s:
                return report(False, "time_budget_exceeded")
            if context != motion_context(model, document, token):
                return report(False, "context_changed")
            validation = PathValidation(
                True,
                True,
                path_digest(path),
                max(0, len(points) - 1),
                samples - validation_start_samples,
                minimum,
                "all_edges_clear",
            )
            return report(True, "validated", path, validation, raw, length(points))
        except _Stopped as error:
            return report(False, stop_reason or str(error) or "budget_exceeded")
