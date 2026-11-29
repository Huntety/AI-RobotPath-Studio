"""Independent dense/finite-difference timing checks and fresh path validation."""

import numpy as np
import pytest
from test_motion_planning import xy_scene as xy_scene

from robotstudio_ai.core.collision_settings import CollisionSettings
from robotstudio_ai.core.motion_planning import RRTConnectPlanner, motion_context, path_digest
from robotstudio_ai.core.motion_schema import JointMotionLimits, JointPath
from robotstudio_ai.core.scene import RobotSource, SceneDocument, SceneManager, SceneRobot
from robotstudio_ai.core.schema import JointState, Pose
from robotstudio_ai.core.trajectory import (
    QuinticTimeParameterizer,
    TimedTrajectory,
    preview_motion_limits,
    validate_trajectory,
)
from robotstudio_ai.settings import load_settings, s922_config_path


@pytest.fixture
def timed(xy_scene):
    model, scene = xy_scene
    doc = scene.document.model_copy(update={"objects": ()})
    scene = SceneManager(doc)
    path = JointPath(
        names=("x", "y"),
        waypoints=((-0.8, 0), (0.7, 0.5), (0.4, -0.2)),
        context=motion_context(model, doc, scene.token()),
    )
    limits = JointMotionLimits(
        names=path.names,
        max_velocity=(0.35, 0.2),
        max_acceleration=(0.4, 0.25),
        source_kind="user_declared",
        source="Test preview only",
    )
    trajectory = QuinticTimeParameterizer().parameterize(path, model, limits)
    return model, scene, path, trajectory


def test_dense_velocity_acceleration_bounds_and_endpoint_stops(timed):
    model, scene, path, traj = timed
    report = validate_trajectory(traj, model, scene.document, scene.token(), expected_path=path)
    assert report.valid and report.path_validation.valid
    samples = traj.samples(period_s=traj.duration_s / 1000)
    v = np.abs([s.velocities for s in samples])
    a = np.abs([s.accelerations for s in samples])
    assert np.all(v.max(axis=0) <= np.array(traj.limits.max_velocity) * (1 + 1e-9))
    assert np.all(a.max(axis=0) <= np.array(traj.limits.max_acceleration) * (1 + 1e-9))
    assert np.all(np.array(report.peak_velocity) >= v.max(axis=0) - 1e-10)
    assert np.all(np.array(report.peak_acceleration) >= a.max(axis=0) - 1e-10)
    times = np.r_[0, np.cumsum(traj.segment_durations_s)]
    for i, t in enumerate(times):
        state = traj.evaluate(float(t))
        np.testing.assert_allclose(state.positions, path.waypoints[i], atol=1e-12)
        np.testing.assert_allclose(state.velocities, 0, atol=1e-12)
        np.testing.assert_allclose(state.accelerations, 0, atol=1e-12)


def test_reported_derivatives_match_independent_position_differences(timed):
    _, _, _, traj = timed
    t = traj.segment_durations_s[0] * 0.37
    delta = 1e-4
    a, b, c = traj.evaluate(t - delta), traj.evaluate(t), traj.evaluate(t + delta)
    velocity = (np.array(c.positions) - a.positions) / (2 * delta)
    acceleration = (np.array(c.positions) - 2 * np.array(b.positions) + a.positions) / (
        delta * delta
    )
    np.testing.assert_allclose(b.velocities, velocity, atol=1e-8)
    np.testing.assert_allclose(b.accelerations, acceleration, atol=1e-7)


def test_speed_scaling_stretches_time_without_changing_geometric_path(timed):
    model, _, path, traj = timed
    slow = QuinticTimeParameterizer().parameterize(path, model, traj.limits, speed_scale=0.5)
    assert slow.duration_s == pytest.approx(2 * traj.duration_s)
    for t in np.linspace(0, traj.duration_s, 21):
        a, b = traj.evaluate(float(t)), slow.evaluate(float(t * 2))
        np.testing.assert_allclose(a.positions, b.positions, atol=1e-12)
        np.testing.assert_allclose(np.array(a.velocities) * 0.5, b.velocities, atol=1e-12)
        np.testing.assert_allclose(np.array(a.accelerations) * 0.25, b.accelerations, atol=1e-12)


def test_too_fast_forged_timing_is_rejected(timed):
    model, scene, path, traj = timed
    fast = traj.model_copy(update={"segment_durations_s": (0.01, 0.01)})
    report = validate_trajectory(fast, model, scene.document, scene.token(), expected_path=path)
    assert not report.valid and report.reason == "velocity_or_acceleration_exceeded"


def test_interpolated_path_collision_and_changed_scene_are_rejected(xy_scene):
    model, scene = xy_scene
    doc = scene.document
    direct = JointPath(
        names=("x", "y"),
        waypoints=((-0.8, 0), (0.8, 0)),
        context=motion_context(model, doc, scene.token()),
    )
    traj = QuinticTimeParameterizer().parameterize(direct, model, preview_motion_limits(model))
    report = validate_trajectory(traj, model, doc, scene.token())
    assert not report.valid and not report.path_validation.valid
    planned = RRTConnectPlanner().plan(model, doc, scene.token(), [-0.8, 0], [0.8, 0])
    assert planned.success
    traj = QuinticTimeParameterizer().parameterize(
        planned.path, model, preview_motion_limits(model)
    )
    assert validate_trajectory(traj, model, doc, scene.token(), expected_path=planned.path).valid
    scene.update_object(doc.objects[0].model_copy(update={"pose": Pose(position_m=(0, 0.1, 0))}))
    assert not validate_trajectory(traj, model, scene.document, scene.token()).valid


def test_missing_wrong_or_false_manufacturer_limits_are_not_inferred(timed):
    model, _, path, traj = timed
    with pytest.raises(ValueError):
        JointMotionLimits(
            names=path.names,
            max_velocity=(0, 1),
            max_acceleration=(1, 1),
            source_kind="user_declared",
            source="bad",
        )
    excessive = traj.limits.model_copy(update={"max_velocity": (2, 2)})
    with pytest.raises(ValueError, match="model limit"):
        QuinticTimeParameterizer().parameterize(path, model, excessive)
    synthetic = traj.limits.model_copy(update={"source_kind": "synthetic"})
    with pytest.raises(ValueError, match="Synthetic"):
        QuinticTimeParameterizer().parameterize(path, model, synthetic)
    with pytest.raises(ValueError):
        QuinticTimeParameterizer().parameterize(path, model, traj.limits, speed_scale=0)


def test_stationary_and_duplicate_waypoints_are_handled_without_fake_motion(timed):
    model, scene, path, traj = timed
    static = path.model_copy(update={"waypoints": (path.waypoints[0],) * 3})
    result = QuinticTimeParameterizer().parameterize(static, model, traj.limits)
    assert result.duration_s == 0 and len(result.path.waypoints) == 1
    assert result.source_path_digest == path_digest(static)
    assert validate_trajectory(
        result, model, scene.document, scene.token(), expected_path=static
    ).valid
    assert len(result.samples()) == 1
    assert result.evaluate(0).positions == path.waypoints[0]
    with pytest.raises(ValueError):
        result.evaluate(0.001)


def test_serialised_trajectory_still_needs_validation_and_rejects_wrong_source(timed):
    model, scene, path, traj = timed
    restored = TimedTrajectory.model_validate_json(traj.model_dump_json())
    assert (
        restored == traj
        and validate_trajectory(restored, model, scene.document, scene.token()).valid
    )
    other = path.model_copy(update={"waypoints": (path.waypoints[0], path.waypoints[-1])})
    assert (
        validate_trajectory(traj, model, scene.document, scene.token(), expected_path=other).reason
        == "source_path_mismatch"
    )
    assert not validate_trajectory(
        traj, model, scene.document, scene.token(), cancelled=lambda: True
    ).valid
    with pytest.raises(ValueError):
        traj.samples(period_s=1e-6, max_samples=10)
    with pytest.raises(ValueError):
        traj.evaluate(-0.1)


def test_saved_profile_and_time_scale_are_bound_to_the_validated_inputs(timed):
    model, scene, path, traj = timed
    motion = scene.document.motion.model_copy(update={"limits": traj.limits})
    doc = scene.document.model_copy(update={"motion": motion})
    bound = path.model_copy(update={"context": motion_context(model, doc, scene.token())})
    trajectory = QuinticTimeParameterizer().parameterize(bound, model, traj.limits)
    assert validate_trajectory(trajectory, model, doc, scene.token()).valid
    changed = trajectory.model_copy(update={"speed_scale": 0.9})
    assert validate_trajectory(changed, model, doc, scene.token()).reason == "motion_limits_changed"


@pytest.mark.cad_assets
def test_s922_preview_limits_are_explicit_and_cad_path_is_revalidated():
    if not s922_config_path().is_file():
        pytest.skip("Local vendor CAD is not redistributed")
    settings, model = load_settings(s922_config_path())
    start = np.array(settings.robot.home_rad)
    goal = start.copy()
    goal[0] += 0.02
    doc = SceneDocument(
        robot=SceneRobot(
            source=RobotSource(kind="local_s922", model_id=model.provenance.model_id),
            joints=JointState(
                names=tuple(j.name for j in model.active_joints), positions=tuple(start)
            ),
            tool_link=settings.robot.tool_link,
            base=settings.robot.base,
            tool_offset=settings.robot.tool_offset,
        ),
        collision=CollisionSettings(use_visual_fallback=True),
    )
    manager = SceneManager(doc)
    result = RRTConnectPlanner().plan(model, doc, manager.token(), start, goal)
    assert result.success, result.reason
    limits = preview_motion_limits(model)
    assert limits.source_kind == "user_declared" and "NOT manufacturer" in limits.source
    traj = QuinticTimeParameterizer().parameterize(result.path, model, limits)
    assert validate_trajectory(traj, model, doc, manager.token(), expected_path=result.path).valid
