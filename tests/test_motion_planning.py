"""Real FCL RRT detours, deterministic budgets, full edges and context invalidation."""

import numpy as np
import pytest

from robotstudio_ai.core.collision import FCLSceneChecker
from robotstudio_ai.core.motion_planning import RRTConnectPlanner, motion_context, validate_path
from robotstudio_ai.core.motion_schema import JointPath, MotionSetup, PlannerOptions
from robotstudio_ai.core.project_io import SceneProject, load_project, save_project
from robotstudio_ai.core.scene import (
    BoxShape,
    RobotSource,
    SceneDocument,
    SceneManager,
    SceneObject,
    SceneRobot,
)
from robotstudio_ai.core.schema import JointState, Pose
from robotstudio_ai.core.urdf import load_urdf


@pytest.fixture
def xy_scene(tmp_path):
    path = tmp_path / "xy.urdf"
    path.write_text("""<robot name="xy"><link name="root"/><link name="x"/>
      <link name="body"><visual><geometry><sphere radius=".04"/></geometry></visual>
      <collision><geometry><sphere radius=".04"/></geometry></collision></link>
      <link name="tool0"/>
      <joint name="x" type="prismatic"><parent link="root"/><child link="x"/>
       <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <joint name="y" type="prismatic"><parent link="x"/><child link="body"/>
       <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <joint name="tool" type="fixed"><parent link="body"/><child link="tool0"/></joint></robot>""")
    model = load_urdf(path)
    robot = SceneRobot(
        source=RobotSource(kind="builtin", model_id=model.provenance.model_id),
        joints=JointState(names=("x", "y"), positions=(-0.8, 0)),
        tool_link="tool0",
    )
    obstacle = SceneObject(name="obstacle", shape=BoxShape(size_m=(0.3, 0.7, 0.4)))
    return model, SceneManager(SceneDocument(robot=robot, objects=(obstacle,)))


def test_rrt_finds_real_obstacle_detour_and_optimises_without_changing_endpoints(xy_scene):
    model, scene = xy_scene
    doc, token = scene.document, scene.token()
    engine = FCLSceneChecker(model, doc, token)
    assert not engine.check_edge([-0.8, 0], [0.8, 0]).clear
    progress = []
    result = RRTConnectPlanner().plan(
        model, doc, token, [-0.8, 0], [0.8, 0], progress=progress.append
    )
    assert result.success, result.reason
    assert result.path.waypoints[0] == (-0.8, 0) and result.path.waypoints[-1] == (0.8, 0)
    assert len(result.path.waypoints) >= 3
    assert result.optimised_length <= result.raw_length + 1e-12
    assert (
        result.validation.valid
        and result.validation.checked_edges == len(result.path.waypoints) - 1
    )
    assert result.tree_edges
    validation = validate_path(result.path, model, doc, token)
    assert validation.valid and validation.minimum_sampled_clearance_m > doc.collision.margin_m
    # Independent dense geometric sphere-vs-box check of the returned segments.
    for a, b in zip(result.path.waypoints, result.path.waypoints[1:], strict=False):
        for t in np.linspace(0, 1, 101):
            point = (1 - t) * np.array(a) + t * np.array(b)
            distance = np.linalg.norm(np.maximum(np.abs(point) - [0.15, 0.35], 0)) - 0.04
            assert distance > doc.collision.margin_m


def test_seed_reproduces_path_and_direct_or_stationary_paths(xy_scene):
    model, scene = xy_scene
    doc, token = scene.document, scene.token()
    options = PlannerOptions(shortcut_attempts=10)
    a = RRTConnectPlanner().plan(model, doc, token, [-0.8, 0], [0.8, 0], options)
    b = RRTConnectPlanner().plan(model, doc, token, [-0.8, 0], [0.8, 0], options)
    assert a.success and b.success and a.path == b.path
    clear_doc = doc.model_copy(update={"objects": ()})
    direct = RRTConnectPlanner().plan(model, clear_doc, token, [-0.8, 0], [0.8, 0])
    assert direct.success and len(direct.path.waypoints) == 2
    same = RRTConnectPlanner().plan(model, clear_doc, token, [-0.8, 0], [-0.8, 0])
    assert same.success and len(same.path.waypoints) == 1


def test_invalid_start_goal_limits_cancel_and_budget(xy_scene):
    model, scene = xy_scene
    doc, token = scene.document, scene.token()
    planner = RRTConnectPlanner()
    assert planner.plan(model, doc, token, [0, 0], [0.8, 0]).reason == "start_collision"
    assert planner.plan(model, doc, token, [-0.8, 0], [0, 0]).reason == "goal_collision"
    with pytest.raises(ValueError):
        planner.plan(model, doc, token, [-2, 0], [0.8, 0])
    assert (
        planner.plan(model, doc, token, [-0.8, 0], [0.8, 0], cancelled=lambda: True).reason
        == "cancelled"
    )
    result = planner.plan(model, doc, token, [-0.8, 0], [0.8, 0], PlannerOptions(max_nodes=2))
    assert not result.success and result.path is None and result.reason == "node_budget_exceeded"
    result = planner.plan(
        model, doc, token, [-0.8, 0], [0.8, 0], PlannerOptions(time_budget_s=1e-9)
    )
    assert not result.success and result.reason == "time_budget_exceeded"


def test_blocked_search_does_not_claim_no_path_exists(xy_scene):
    model, scene = xy_scene
    doc = scene.document
    wall = doc.objects[0].model_copy(update={"shape": BoxShape(size_m=(0.3, 3, 0.4))})
    doc = doc.model_copy(update={"objects": (wall,)})
    result = RRTConnectPlanner().plan(
        model,
        doc,
        scene.token(),
        [-0.8, 0],
        [0.8, 0],
        PlannerOptions(max_iterations=35, shortcut_attempts=0),
    )
    assert not result.success and result.reason == "search_budget_exhausted"
    assert result.validation is None


def test_whole_path_revalidation_rejects_mid_edge_and_changed_context(xy_scene):
    model, scene = xy_scene
    doc, token = scene.document, scene.token()
    path = JointPath(
        names=("x", "y"), waypoints=((-0.8, 0), (0.8, 0)), context=motion_context(model, doc, token)
    )
    assert not validate_path(path, model, doc, token).valid
    result = RRTConnectPlanner().plan(model, doc, token, [-0.8, 0], [0.8, 0])
    assert result.success
    scene.update_object(doc.objects[0].model_copy(update={"pose": Pose(position_m=(0.1, 0, 0))}))
    assert (
        validate_path(result.path, model, scene.document, scene.token()).reason == "context_changed"
    )
    scene.undo()
    assert (
        validate_path(result.path, model, scene.document, scene.token()).reason == "context_changed"
    )


def test_collision_edge_cancellation_is_incomplete(xy_scene):
    model, scene = xy_scene
    doc = scene.document.model_copy(update={"objects": ()})
    checker = FCLSceneChecker(model, doc, scene.token())
    calls = 0

    def cancelled():
        nonlocal calls
        calls += 1
        return calls > 3

    report = checker.check_edge([-0.8, 0], [0.8, 0], cancelled=cancelled)
    assert not report.clear and not report.complete and report.reason == "cancelled"
    assert report.samples_checked == 3


def test_motion_setup_roundtrip_validation_and_model_switch_reset(xy_scene, tmp_path):
    model, scene = xy_scene
    setup = MotionSetup(
        start=JointState(names=("x", "y"), positions=(-0.8, 0)),
        goal=JointState(names=("x", "y"), positions=(0.8, 0)),
    )
    scene.replace(scene.document.model_copy(update={"motion": setup}), "setup")
    path = tmp_path / "motion.rsai"
    save_project(path, SceneProject(scene=scene.document))
    assert load_project(path, tmp_path / "assets").scene.motion == setup
    bad = MotionSetup(start=JointState(names=("different",), positions=(0,)))
    with pytest.raises(ValueError):
        SceneDocument.model_validate(scene.document.model_dump() | {"motion": bad.model_dump()})
    robot = scene.document.robot
    scene.update_robot(
        robot.model_copy(update={"source": RobotSource(kind="builtin", model_id="changed")})
    )
    assert scene.document.motion == MotionSetup()
