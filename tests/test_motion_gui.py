"""Native motion GUI: validation, non-mutating playback, cancellation and projects."""

import threading

import numpy as np
import pytest
import yaml
from PySide6.QtWidgets import QMessageBox
from test_motion_planning import xy_scene as xy_scene

from robotstudio_ai.core.kinematics import TreeKinematics
from robotstudio_ai.core.motion_planning import RRTConnectPlanner
from robotstudio_ai.core.scene import SceneObject
from robotstudio_ai.gui.motion_workbench import MotionWorkbench
from robotstudio_ai.settings import generic_config_path, load_settings

pytestmark = pytest.mark.gui


@pytest.fixture
def motion(qtbot, tmp_path, monkeypatch):
    settings, model = load_settings(generic_config_path())
    w = MotionWorkbench(settings, model, cache_dir=tmp_path / "cache")

    def before_close(widget):
        if widget._motion_cancel is not None:
            widget._motion_cancel.set()
        qtbot.waitUntil(lambda: not widget.busy, timeout=30000)
        widget.stop_preview()
        widget.scene.mark_saved()

    qtbot.addWidget(w, before_close_func=before_close)
    w.errors = []
    monkeypatch.setattr(QMessageBox, "warning", lambda *args: w.errors.append(args[-1]))
    w.show()
    qtbot.waitExposed(w)
    w.reset_zero()
    w.tabs.setCurrentIndex(w.motion_tab)
    yield w


def wait(qtbot, w):
    qtbot.waitUntil(lambda: not w.busy, timeout=30000)
    assert not w.errors, w.errors


def plan_and_time(w, qtbot, delta=0.2):
    w.use_preview_limits()
    w.capture_motion_state("start")
    w.set_joint(0, delta)
    w.capture_motion_state("goal")
    w.plan_path()
    wait(qtbot, w)
    assert w.motion_plan.success, w.motion_plan.reason
    w.create_trajectory()
    wait(qtbot, w)
    assert w.trajectory_validation.valid


@pytest.mark.parametrize("delta", [0.2, 0.02])
def test_motion_ui_plan_validation_and_nonmutating_playback(motion, qtbot, delta):
    w = motion
    plan_and_time(w, qtbot, delta)
    before, token, dirty = w.scene.document, w.scene.token(), w.scene.dirty
    undo_label = w.scene.undo_label
    t = w.motion_trajectory.duration_s * 0.4
    w.motion.pages.setCurrentIndex(2)
    w.seek_preview(t)
    state = w.motion_trajectory.evaluate(t)
    fk = TreeKinematics().forward(w.model, state.positions, w.tool_link, w.base, w.tool_offset)
    assert w.preview_active and not w.joint_scroll.isEnabled()
    for (link, _), actor in w.viewport.actors.items():
        np.testing.assert_allclose(actor.user_matrix, fk.links[link], atol=1e-12)
    assert w.scene.document == before and w.scene.is_current(token)
    assert w.scene.dirty == dirty and w.scene.undo_label == undo_label
    # .02 rad produces a duration whose multiply-then-divide slider conversion
    # can round above the strict interval. The last slider position must be exact.
    w._seek_slider(10000)
    assert w._preview_time == w.motion_trajectory.duration_s
    for (link, _), actor in w.viewport.actors.items():
        endpoint = TreeKinematics().forward(
            w.model, w.motion_trajectory.path.waypoints[-1], w.tool_link, w.base, w.tool_offset
        )
        np.testing.assert_allclose(actor.user_matrix, endpoint.links[link], atol=1e-12)
    w.stop_preview()
    assert not w.preview_active and w.joint_scroll.isEnabled()
    for (link, _), actor in w.viewport.actors.items():
        np.testing.assert_allclose(actor.user_matrix, w.fk.links[link], atol=1e-12)
    w.play_preview()
    qtbot.waitUntil(lambda: w._preview_time > 0.03, timeout=3000)
    w.pause_preview()
    paused = w._preview_time
    qtbot.wait(70)
    assert w._preview_time == paused
    w.stop_preview()
    assert w.scene.is_current(token)


def test_limits_project_roundtrip_and_results_not_trusted_after_load(motion, qtbot, tmp_path):
    w = motion
    plan_and_time(w, qtbot)
    setup = w.scene.document.motion
    path = tmp_path / "motion.rsai"
    w.save_project_path(path)
    wait(qtbot, w)
    w.motion.scale.setValue(50)
    assert w.motion_plan is None and w.motion_trajectory is None
    w.apply_motion_setup()
    w.load_project_path(path)
    wait(qtbot, w)
    assert w.scene.document.motion == setup
    assert w.motion.scale.value() == 100
    assert w.motion_trajectory is None and not w.motion.play.isEnabled()
    w.plan_path()
    wait(qtbot, w)
    w.create_trajectory()
    wait(qtbot, w)
    assert w.trajectory_validation.valid


def test_scene_change_invalidates_and_stops_preview(motion, qtbot):
    w = motion
    plan_and_time(w, qtbot)
    w.seek_preview(w.motion_trajectory.duration_s * 0.5)
    w.scene.add(SceneObject(name="new obstacle"))
    assert not w.preview_active and not w.preview_timer.isActive()
    assert w.motion_plan is None and w.motion_trajectory is None
    assert not w.motion.play.isEnabled() and "무효" in w.motion.status.text()
    w.scene.undo()
    assert w.motion_plan is None


def test_motion_cancel_is_available_while_inputs_are_locked(motion, qtbot, monkeypatch):
    w = motion
    w.capture_motion_state("start")
    w.set_joint(0, 0.1)
    w.capture_motion_state("goal")
    original = RRTConnectPlanner.plan
    started = threading.Event()

    def delayed(self, *args, **kwargs):
        started.set()
        callback = kwargs["cancelled"]
        for _ in range(1000):
            if callback():
                break
            threading.Event().wait(0.005)
        return original(self, *args, **kwargs)

    monkeypatch.setattr(RRTConnectPlanner, "plan", delayed)
    w.plan_path()
    qtbot.waitUntil(started.is_set, timeout=3000)
    assert w.busy and w.motion.cancel.isEnabled() and not w.motion.pages.isEnabled()
    w.motion.cancel.click()
    wait(qtbot, w)
    assert w.motion_plan is None and "취소" in w.motion.status.text()


def test_stale_path_worker_result_is_discarded(motion, qtbot, monkeypatch):
    w = motion
    w.capture_motion_state("start")
    w.set_joint(0, 0.1)
    w.capture_motion_state("goal")
    original = RRTConnectPlanner.plan
    started, release = threading.Event(), threading.Event()

    def delayed(self, *args, **kwargs):
        started.set()
        assert release.wait(10)
        return original(self, *args, **kwargs)

    monkeypatch.setattr(RRTConnectPlanner, "plan", delayed)
    w.plan_path()
    try:
        qtbot.waitUntil(started.is_set, timeout=3000)
        w.scene.add(SceneObject(name="changed during planning"))
    finally:
        release.set()
    wait(qtbot, w)
    assert w.motion_plan is None and "경로 결과 폐기" in w.log.toPlainText()


def test_missing_limits_disable_timing_and_invalid_values_preserve_document(motion, qtbot):
    w = motion
    w.capture_motion_state("start")
    w.set_joint(0, 0.1)
    w.capture_motion_state("goal")
    w.plan_path()
    wait(qtbot, w)
    w.create_trajectory()
    assert w.motion_trajectory is None and "한계" in w.motion.status.text()
    w.use_preview_limits()
    before = w.scene.document
    w._limit_fields[0][0].setValue(0)
    assert not w.apply_motion_setup()
    assert w.scene.document == before and w.errors


def test_joint_graph_and_close_restore_preview(motion, qtbot, tmp_path):
    w = motion
    plan_and_time(w, qtbot)
    w.show_motion_plots()
    assert w.plot_dialog is not None
    qtbot.waitExposed(w.plot_dialog)
    assert w.plot_dialog.grab().save(str(tmp_path / "joint-motion-graph.png"))
    dialog = w.plot_dialog
    dialog.close()
    qtbot.waitUntil(lambda: w.plot_dialog is None)
    w.seek_preview(w.motion_trajectory.duration_s * 0.5)
    w.scene.mark_saved()
    w.close()
    assert not w.preview_active and not w.preview_timer.isActive()


def test_detour_tree_render_and_changing_joint_count_during_preview(
    xy_scene, qtbot, tmp_path, monkeypatch
):
    model, scene = xy_scene
    settings, _ = load_settings(generic_config_path())
    profile = tmp_path / "xy.yaml"
    data = settings.model_dump(mode="json")
    data["robot"].update(
        urdf="xy.urdf", provenance=model.provenance.model_dump(mode="json"), home_rad=[-0.8, 0]
    )
    profile.write_text(yaml.safe_dump(data), encoding="utf-8")
    settings, model = load_settings(profile)
    w = MotionWorkbench(settings, model, cache_dir=tmp_path / "cache")

    def before_close(widget):
        qtbot.waitUntil(lambda: not widget.busy, timeout=30000)
        widget.stop_preview()
        widget.scene.mark_saved()

    qtbot.addWidget(w, before_close_func=before_close)
    w.errors = []
    monkeypatch.setattr(QMessageBox, "warning", lambda *args: w.errors.append(args[-1]))
    w.show()
    qtbot.waitExposed(w)
    w.scene.add(scene.document.objects[0])
    w.use_preview_limits()
    w.capture_motion_state("start")
    w.set_joint(0, 0.8)
    w.capture_motion_state("goal")
    w.plan_path()
    wait(qtbot, w)
    assert w.motion_plan.success and w._tree_actors and w._path_actors
    renderer = w.viewport.plotter.renderer
    width, height = w.viewport.plotter.render_window.GetSize()
    for q in (w.motion_plan.path.waypoints[0], w.motion_plan.path.waypoints[-1]):
        tip = w.solver.forward(w.model, q, w.tool_link, w.base, w.tool_offset).tcp[:3, 3]
        renderer.SetWorldPoint(*tip, 1)
        renderer.WorldToDisplay()
        x, y, _ = renderer.GetDisplayPoint()
        assert 0 < x < width and 0 < y < height
    w.create_trajectory()
    wait(qtbot, w)
    w.tabs.setCurrentIndex(w.motion_tab)
    w.seek_preview(w.motion_trajectory.duration_s * 0.5)
    assert w.preview_active
    w._start_loader(generic_config_path(), True)
    wait(qtbot, w)
    assert len(w.model.active_joints) == 6 and not w.preview_active
    assert w.motion_plan is None and w.scene.document.motion.start is None
    assert w.motion.state.rowCount() == 6
