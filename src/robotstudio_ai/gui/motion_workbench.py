"""Worker-driven Phase 4 planning and non-mutating validated trajectory preview."""

import threading
import time

import numpy as np
import pyvista as pv
from PySide6.QtCore import QObject, Qt, QTimer, Signal
from PySide6.QtWidgets import QMessageBox, QPushButton, QScrollArea, QTableWidgetItem

from robotstudio_ai.core.kinematics import TreeKinematics
from robotstudio_ai.core.motion_planning import RRTConnectPlanner
from robotstudio_ai.core.motion_schema import JointMotionLimits, MotionSetup, PlannerOptions
from robotstudio_ai.core.scene import SceneManager, SceneToken
from robotstudio_ai.core.schema import JointState
from robotstudio_ai.core.trajectory import (
    QuinticTimeParameterizer,
    preview_motion_limits,
    validate_trajectory,
)
from robotstudio_ai.gui.motion_panel import MotionPanel
from robotstudio_ai.gui.object_editor import spin
from robotstudio_ai.gui.planning_workbench import PlanningWorkbench
from robotstudio_ai.scene_profiles import model_fingerprint


class MotionSignals(QObject):
    progress = Signal(object)


def prepare_motion_visuals(model, document, result, cancel):
    """Convert bounded exploration/path samples with the authoritative FK in a worker."""
    r = document.robot
    solver = TreeKinematics()
    cache = {}

    def tip(q):
        key = tuple(q)
        if key not in cache:
            cache[key] = tuple(
                solver.forward(model, q, r.tool_link, r.base, r.tool_offset).tcp[:3, 3]
            )
        return cache[key]

    edges = result.tree_edges
    indices = np.linspace(0, len(edges) - 1, min(600, len(edges)), dtype=int) if edges else []
    tree = []
    for i in indices:
        if cancel.is_set():
            return None
        e = edges[i]
        tree.append((tip(e.a), tip(e.b), e.from_start))
    points = []
    if result.path is not None:
        q = result.path.waypoints
        pieces = min(8, max(1, 1200 // max(1, len(q) - 1)))
        for a, b in zip(q, q[1:], strict=False):
            if cancel.is_set():
                return None
            points.extend(
                tip((1 - u) * np.asarray(a) + u * np.asarray(b))
                for u in np.linspace(0, 1, pieces, endpoint=False)
            )
        points.append(tip(q[-1]))
    return tree, points


class MotionWorkbench(PlanningWorkbench):
    def __init__(self, *args, **kwargs):
        self.motion_plan = None
        self.motion_trajectory = None
        self.trajectory_validation = None
        self.motion_samples = ()
        self.preview_active = False
        self._tree_actors = []
        self._path_actors = []
        self._tree_lines = []
        self._motion_path_points = []
        self._motion_cancel = None
        self._motion_job_active = False
        self._refreshing_motion = False
        self._motion_signature = None
        self._cached_limits = None
        self._limit_display = ()
        self._preview_widgets = []
        self._preview_time = 0.0
        self._close_after_cancel = False
        self.plot_dialog = None
        super().__init__(*args, **kwargs)
        self.motion = MotionPanel()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.motion)
        self.motion_tab = self.tabs.addTab(scroll, "경로 / 궤적")
        self.tabs.currentChanged.connect(self._motion_tab_changed)
        self.preview_timer = QTimer(self)
        self.preview_timer.setInterval(33)
        self.preview_timer.timeout.connect(self._preview_tick)
        self.motion_signals = MotionSignals(self)
        self.motion_signals.progress.connect(
            self._show_motion_progress, Qt.ConnectionType.QueuedConnection
        )
        self.motion.start.clicked.connect(lambda: self.capture_motion_state("start"))
        self.motion.goal.clicked.connect(lambda: self.capture_motion_state("goal"))
        self.motion.goal_ik.clicked.connect(self.capture_ik_goal)
        self.motion.apply.clicked.connect(self.apply_motion_setup)
        self.motion.example.clicked.connect(self.use_preview_limits)
        self.motion.plan.clicked.connect(self.plan_path)
        self.motion.time.clicked.connect(self.create_trajectory)
        self.motion.cancel.clicked.connect(self.cancel_motion)
        self.motion.play.clicked.connect(self.play_preview)
        self.motion.pause.clicked.connect(self.pause_preview)
        self.motion.stop.clicked.connect(self.stop_preview)
        self.motion.seek.valueChanged.connect(self._seek_slider)
        self.motion.rate.currentIndexChanged.connect(self._rate_changed)
        self.motion.plot.clicked.connect(self.show_motion_plots)
        self.motion.show_tree.toggled.connect(self._show_tree_toggle)
        self.motion.fit.clicked.connect(self.fit_motion)
        for field in (
            self.motion.seed,
            self.motion.step,
            self.motion.seconds,
            self.motion.iterations,
            self.motion.shortcuts,
            self.motion.scale,
        ):
            field.valueChanged.connect(self._pending_motion_settings)
        self.motion.source.textChanged.connect(self._pending_motion_settings)
        self.scene.subscribe(self._motion_scene_changed)
        self._refresh_motion()
        self._motion_buttons()
        help_action = self.menuBar().actions()[-1].menu().actions()[0]
        help_action.triggered.disconnect()
        help_action.triggered.connect(
            lambda: QMessageBox.information(
                self,
                "Phase 4 경로 / 궤적",
                "시작/목표와 명시적 시간 한계를 설정한 뒤 경로·시간 궤적을 생성합니다.\n"
                "재생은 검증된 궤적의 화면 미리보기이며 원본 장면을 바꾸지 않습니다.\n"
                "S922 한계/CAD는 미보정입니다. 실제 장비 연결·구동은 제공하지 않습니다.",
            )
        )

    def _current_fingerprint(self):
        return self.scene.document.robot.source.fingerprint or model_fingerprint(self.model)

    def _refresh_motion(self):
        doc = self.scene.document
        setup = doc.motion
        signature = (setup, doc.robot.source, tuple(j.name for j in self.model.active_joints))
        if signature == self._motion_signature:
            return
        self._motion_signature = signature
        self._refreshing_motion = True
        try:
            for label, state in (
                (self.motion.start_label, setup.start),
                (self.motion.goal_label, setup.goal),
            ):
                label.setText(
                    ("시작" if label is self.motion.start_label else "목표")
                    + (
                        " q: " + ", ".join(f"{v:.3f}" for v in state.positions)
                        if state
                        else " q 없음"
                    )
                )
            o = setup.planner
            for field, value in (
                (self.motion.seed, o.random_seed),
                (self.motion.step, o.step_size),
                (self.motion.seconds, o.time_budget_s),
                (self.motion.iterations, o.max_iterations),
                (self.motion.shortcuts, o.shortcut_attempts),
                (self.motion.scale, setup.speed_scale * 100),
            ):
                field.setValue(value)
            self.motion.source.setText(setup.limits.source if setup.limits else "")
            self.motion.limits.setRowCount(len(self.model.active_joints))
            self.motion.state.setRowCount(len(self.model.active_joints))
            self._limit_fields = []
            displayed = []
            for i, joint in enumerate(self.model.active_joints):
                factor = 1000 if joint.kind == "prismatic" else 180 / np.pi
                unit = "mm" if joint.kind == "prismatic" else "°"
                item = QTableWidgetItem(joint.name + " · " + unit)
                item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
                self.motion.limits.setItem(i, 0, item)
                fields = []
                for column, values, suffix in (
                    (1, setup.limits.max_velocity if setup.limits else None, unit + "/s"),
                    (2, setup.limits.max_acceleration if setup.limits else None, unit + "/s²"),
                ):
                    field = spin(0, 1e9, " " + suffix, 6)
                    field.setValue(values[i] * factor if values else 0)
                    field.valueChanged.connect(self._pending_motion_settings)
                    self.motion.limits.setCellWidget(i, column, field)
                    fields.append(field)
                self._limit_fields.append(fields)
                displayed.append(tuple(f.value() for f in fields))
                for column, text in enumerate((joint.name, "—", "—", "—")):
                    item = QTableWidgetItem(text)
                    item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
                    self.motion.state.setItem(i, column, item)
            self._cached_limits = setup.limits
            self._limit_display = tuple(displayed)
            self.motion.limits.resizeColumnsToContents()
            self.motion.state.resizeColumnsToContents()
        finally:
            self._refreshing_motion = False

    def _read_limits(self):
        old = self._cached_limits
        if (
            old is None
            and not self.motion.source.text().strip()
            and all(f.value() == 0 for fields in self._limit_fields for f in fields)
        ):
            return None
        values = [[], []]
        for i, (joint, fields) in enumerate(
            zip(self.model.active_joints, self._limit_fields, strict=True)
        ):
            factor = 1000 if joint.kind == "prismatic" else 180 / np.pi
            for column, field in enumerate(fields):
                previous = (
                    (old.max_velocity if column == 0 else old.max_acceleration) if old else None
                )
                value = (
                    previous[i]
                    if previous is not None and field.value() == self._limit_display[i][column]
                    else field.value() / factor
                )
                values[column].append(value)
        return JointMotionLimits(
            names=tuple(j.name for j in self.model.active_joints),
            max_velocity=tuple(values[0]),
            max_acceleration=tuple(values[1]),
            source_kind=old.source_kind
            if old
            else ("synthetic" if self.model.provenance.synthetic else "user_declared"),
            source=self.motion.source.text().strip(),
        )

    def apply_motion_setup(self):
        if self.busy:
            return False
        try:
            doc = self.scene.document
            options = PlannerOptions.model_validate(
                doc.motion.planner.model_dump()
                | dict(
                    random_seed=int(self.motion.seed.value()),
                    step_size=self.motion.step.value(),
                    time_budget_s=self.motion.seconds.value(),
                    max_iterations=self.motion.iterations.value(),
                    shortcut_attempts=self.motion.shortcuts.value(),
                )
            )
            setup = MotionSetup.model_validate(
                doc.motion.model_dump()
                | dict(
                    planner=options,
                    limits=self._read_limits(),
                    speed_scale=self.motion.scale.value() / 100,
                    model_fingerprint=self._current_fingerprint(),
                )
            )
            self.scene.replace(doc.model_copy(update={"motion": setup}), "경로/시간 설정 변경")
            return True
        except ValueError as error:
            self._show_error(str(error))
            return False

    def capture_motion_state(self, which, positions=None):
        if self.busy or not self.apply_motion_setup():
            return
        doc = self.scene.document
        q = self.model.validate_positions(
            positions if positions is not None else doc.robot.joints.positions
        )
        state = JointState(names=doc.robot.joints.names, positions=q)
        setup = doc.motion.model_copy(
            update={which: state, "model_fingerprint": self._current_fingerprint()}
        )
        self.scene.replace(doc.model_copy(update={"motion": setup}), "경로 " + which + " 자세 지정")

    def capture_ik_goal(self):
        if (
            self.ik_result is None
            or not self.ik_result.success
            or not self.scene.is_current(self.ik_token)
        ):
            self.motion.status.setText("현재 입력에서 성공한 IK 후보가 필요합니다.")
            return
        positions = self.ik_result.positions
        self.capture_motion_state("goal", positions)

    def use_preview_limits(self):
        if self.busy:
            return
        doc = self.scene.document
        setup = doc.motion.model_copy(
            update={
                "limits": preview_motion_limits(self.model),
                "model_fingerprint": self._current_fingerprint(),
            }
        )
        self.scene.replace(
            doc.model_copy(update={"motion": setup}), "명시적 미리보기 예시 한계 선택"
        )

    def _pending_motion_settings(self, *_):
        if self._refreshing_motion:
            return
        self._clear_motion_artifacts()
        self.motion.status.setText("미적용 설정 변경 · 적용 후 경로를 다시 생성하세요.")

    def _motion_scene_changed(self, _):
        self._clear_motion_artifacts()
        self._refresh_motion()
        self.motion.status.setText("입력 변경 · 이전 경로/시간 궤적 무효")

    def _clear_motion_artifacts(self):
        self.stop_preview()
        self.motion_plan = None
        self.motion_trajectory = None
        self.trajectory_validation = None
        self.motion_samples = ()
        self._preview_time = 0.0
        self._tree_lines = []
        self._motion_path_points = []
        self._clear_motion_geometry()
        self._motion_buttons()
        if self.plot_dialog is not None:
            self.plot_dialog.close()
            self.plot_dialog = None

    def _motion_buttons(self):
        if not hasattr(self, "motion"):
            return
        valid = (
            self.motion_trajectory is not None
            and self.trajectory_validation is not None
            and self.trajectory_validation.valid
        )
        self.motion.time.setEnabled(
            not self.busy and self.motion_plan is not None and self.motion_plan.success
        )
        for button in (
            self.motion.play,
            self.motion.pause,
            self.motion.stop,
            self.motion.seek,
            self.motion.plot,
        ):
            button.setEnabled(not self.busy and valid)

    def cancel_motion(self):
        if self._motion_cancel is not None:
            self._motion_cancel.set()
            self.motion.status.setText("취소 요청 · 현재 검사를 중단합니다…")

    def plan_path(self):
        if self.busy or not self.apply_motion_setup():
            return
        doc, token, model = self.scene.document, self.scene.token(), self.model
        if doc.motion.start is None or doc.motion.goal is None:
            self.motion.status.setText("시작과 목표 관절 자세를 지정하세요.")
            return
        self._clear_motion_artifacts()
        cancel = threading.Event()
        self._motion_cancel = cancel
        self._motion_job_active = True
        self.motion.status.setText("RRT-Connect 탐색 중…")
        solver = TreeKinematics()
        last_progress = [0.0]

        def progress(p):
            if time.monotonic() - last_progress[0] < 0.15:
                return
            last_progress[0] = time.monotonic()
            r = doc.robot

            def tip(q):
                return tuple(
                    solver.forward(model, q, r.tool_link, r.base, r.tool_offset).tcp[:3, 3]
                )

            lines = [(tip(e.a), tip(e.b), e.from_start) for e in p.edges]
            self.motion_signals.progress.emit((token, p.iterations, p.nodes, p.elapsed_s, lines))

        def task():
            result = RRTConnectPlanner().plan(
                model,
                doc,
                token,
                doc.motion.start.positions,
                doc.motion.goal.positions,
                doc.motion.planner,
                cancelled=cancel.is_set,
                progress=progress,
            )
            return result, prepare_motion_visuals(model, doc, result, cancel)

        def ready(payload):
            if not self.scene.is_current(token):
                self.append_log("변경된 입력의 경로 결과 폐기")
                return
            result, visuals = payload
            if cancel.is_set() or visuals is None:
                self.motion.status.setText("경로 계산 취소 완료")
                return
            self.motion_plan = result
            self._tree_lines = visuals[0]
            self._draw_tree()
            self._draw_path(visuals[1])
            if result.success:
                self.fit_motion()
            label = (
                "전체 경로 검증 통과" if result.success else "탐색 미성공 · 경로 부재의 증명 아님"
            )
            self.motion.status.setText(
                f"{label}\n{result.reason} · {result.elapsed_s:.3f}s / "
                f"{result.iterations}회 / {result.nodes} node\n"
                f"edge {result.edge_checks} · 샘플 {result.collision_samples}\n"
                f"정규화 길이 {result.raw_length:.4f} → {result.optimised_length:.4f}"
            )
            self.append_log(self.motion.status.text().replace("\n", " | "))
            self.statusBar().showMessage(label + " · 실제 장비 미검증")
            self._motion_buttons()

        self._run_job(task, ready)

    def _show_motion_progress(self, data):
        token, iteration, nodes, elapsed, lines = data
        if not self._motion_job_active or not self.scene.is_current(token):
            return
        self.motion.status.setText(f"탐색 {elapsed:.2f}s · {iteration}회 / {nodes} node")
        self._tree_lines = (self._tree_lines + lines)[-600:]
        self._draw_tree()

    def create_trajectory(self):
        if self.busy or self.motion_plan is None or not self.motion_plan.success:
            return
        doc, token, model = self.scene.document, self.scene.token(), self.model
        if doc.motion.limits is None:
            self.motion.status.setText(
                "시간 한계 탭에서 출처가 있는 속도/가속도 한계를 적용하고 경로를 다시 생성하세요."
            )
            return
        path = self.motion_plan.path
        cancel = threading.Event()
        self._motion_cancel = cancel
        self._motion_job_active = True
        self.motion.status.setText("시간 궤적 생성 · 한계/전체 edge 재검사 중…")

        def task():
            trajectory = QuinticTimeParameterizer().parameterize(
                path, model, doc.motion.limits, speed_scale=doc.motion.speed_scale
            )
            validation = validate_trajectory(
                trajectory, model, doc, token, expected_path=path, cancelled=cancel.is_set
            )
            period = trajectory.duration_s / 400 if trajectory.duration_s else 0.02
            samples = (
                trajectory.samples(period_s=max(period, 1e-9), max_samples=1000)
                if validation.valid
                else ()
            )
            return trajectory, validation, samples

        def ready(payload):
            if not self.scene.is_current(token):
                self.append_log("변경된 입력의 시간 궤적 폐기")
                return
            trajectory, validation, samples = payload
            if cancel.is_set() or not validation.valid:
                self.motion.status.setText("시간 궤적 미통과 · " + validation.reason)
                return
            self.motion_trajectory, self.trajectory_validation, self.motion_samples = (
                trajectory,
                validation,
                samples,
            )
            self.motion.status.setText(
                f"시간 한계/전체 경로 재검증 통과 · {trajectory.duration_s:.3f}s\n"
                "각 경유점 정지 · 제조사 사양/실제 장비 검증 아님"
            )
            self.motion.time_label.setText(
                f"0.000 / {trajectory.duration_s:.3f}s · 검증된 미리보기"
            )
            self.motion.seek.blockSignals(True)
            self.motion.seek.setValue(0)
            self.motion.seek.blockSignals(False)
            self._preview_time = 0.0
            self._motion_buttons()
            self.statusBar().showMessage("시간 궤적 재검증 통과 · 재생은 화면 미리보기")

        self._run_job(task, ready)

    def _clear_motion_geometry(self):
        for actor in (*self._tree_actors, *self._path_actors):
            self.viewport.plotter.remove_actor(actor, render=False)
        self._tree_actors.clear()
        self._path_actors.clear()
        self.viewport.plotter.render()

    def _draw_tree(self):
        for actor in self._tree_actors:
            self.viewport.plotter.remove_actor(actor, render=False)
        self._tree_actors.clear()
        if not self.motion.show_tree.isChecked():
            self.viewport.plotter.render()
            return
        for from_start, color in ((True, "#438caa"), (False, "#b57e9f")):
            lines = [(a, b) for a, b, flag in self._tree_lines if flag == from_start]
            if not lines:
                continue
            points = np.asarray(lines).reshape(-1, 3)
            surface = pv.PolyData(points)
            surface.lines = np.column_stack(
                (np.full(len(lines), 2), np.arange(0, len(points), 2), np.arange(1, len(points), 2))
            ).ravel()
            self._tree_actors.append(
                self.viewport.plotter.add_mesh(
                    surface,
                    color=color,
                    opacity=0.45,
                    line_width=1,
                    pickable=False,
                    reset_camera=False,
                    render=False,
                )
            )
        self.viewport.plotter.render()

    def _show_tree_toggle(self, _):
        self._draw_tree()

    def _draw_path(self, points):
        self._motion_path_points = points
        for actor in self._path_actors:
            self.viewport.plotter.remove_actor(actor, render=False)
        self._path_actors.clear()
        if len(points) > 1:
            self._path_actors.append(
                self.viewport.plotter.add_mesh(
                    pv.lines_from_points(np.asarray(points)),
                    color="#54e0d7",
                    line_width=4,
                    pickable=False,
                    reset_camera=False,
                    render=False,
                )
            )
        if points:
            for point, color in ((points[0], "#76d69d"), (points[-1], "#ffce77")):
                self._path_actors.append(
                    self.viewport.plotter.add_mesh(
                        pv.Sphere(radius=0.012, center=point),
                        color=color,
                        pickable=False,
                        reset_camera=False,
                        render=False,
                    )
                )
        self.viewport.plotter.render()

    def fit_motion(self):
        """Fit the actual world geometry and the bounded path/tree display."""
        actors = [*self.viewport.actors.values(), *self.scene_view.actors.values()]
        bounds = [a.bounds for a in actors if a.GetVisibility()]
        points = list(self._motion_path_points)
        if self.motion.show_tree.isChecked():
            points.extend(point for a, b, _ in self._tree_lines for point in (a, b))
        if points:
            values = np.asarray(points)
            bounds.append(
                tuple(
                    v
                    for axis in range(3)
                    for v in (values[:, axis].min() - 0.02, values[:, axis].max() + 0.02)
                )
            )
        if not bounds:
            return
        data = np.asarray(bounds)
        focused = tuple(
            v for axis in range(3) for v in (data[:, axis * 2].min(), data[:, axis * 2 + 1].max())
        )
        renderer = self.viewport.plotter.renderer
        renderer.view_isometric()
        renderer.reset_camera(bounds=focused)
        self.viewport.plotter.camera_set = True
        renderer.ResetCameraClippingRange()
        self.viewport.plotter.render()

    def _valid_preview(self):
        if (
            self.motion_trajectory is None
            or self.trajectory_validation is None
            or not self.trajectory_validation.valid
        ):
            return False
        c = self.motion_trajectory.path.context
        return self.scene.is_current(SceneToken(c.scene_id, c.revision))

    def seek_preview(self, time_s):
        if self.busy or not self._valid_preview():
            return
        if not self.preview_active:
            self.preview_active = True
            self._preview_widgets = []
            widgets = [
                self.model_selector,
                self.open_button,
                self.tree,
                self.joint_scroll,
                self.frame_panel,
                self.editor.apply_button,
                self.analysis,
                self.axes_toggle,
                self.menuBar(),
                *self.environment_buttons,
            ]
            widgets.extend(
                b
                for b in self.centralWidget().findChildren(QPushButton)
                if b.text() in {"Home 자세", "제로 자세"}
            )
            for widget in widgets:
                self._preview_widgets.append((widget, widget.isEnabled()))
                widget.setEnabled(False)
        sample = self.motion_trajectory.evaluate(float(time_s))
        self._preview_time = float(time_s)
        doc = self.scene.document
        r = doc.robot
        fk = self.solver.forward(self.model, sample.positions, r.tool_link, r.base, r.tool_offset)
        self.viewport.update_pose(fk, self.model.root_link, r.tool_link)
        self.scene_view.sync(doc, SceneManager(doc).world_transforms(fk.tcp), None, False)
        self.motion.time_label.setText(
            f"미리보기 {time_s:.3f} / {self.motion_trajectory.duration_s:.3f}s\n"
            f"TCP mm: {fk.tcp[0, 3] * 1000:.2f}, "
            f"{fk.tcp[1, 3] * 1000:.2f}, {fk.tcp[2, 3] * 1000:.2f}"
        )
        for i, joint in enumerate(self.model.active_joints):
            factor = 1000 if joint.kind == "prismatic" else 180 / np.pi
            for column, value in enumerate(
                (sample.positions[i], sample.velocities[i], sample.accelerations[i]), start=1
            ):
                self.motion.state.item(i, column).setText(f"{value * factor:.4f}")
        self.motion.state.resizeColumnsToContents()
        self.motion.seek.blockSignals(True)
        duration = self.motion_trajectory.duration_s
        self.motion.seek.setValue(round(time_s / duration * 10000) if duration else 0)
        self.motion.seek.blockSignals(False)

    def play_preview(self):
        if not self._valid_preview() or self.busy:
            return
        duration = self.motion_trajectory.duration_s
        if self._preview_time >= duration:
            self._preview_time = 0.0
        self.tabs.setCurrentIndex(self.motion_tab)
        self.motion.pages.setCurrentIndex(2)
        self.seek_preview(self._preview_time)
        self._play_origin = time.monotonic()
        self._play_time = self._preview_time
        self.preview_timer.start()

    def _preview_tick(self):
        if not self._valid_preview():
            self.stop_preview()
            return
        duration = self.motion_trajectory.duration_s
        value = min(
            duration,
            self._play_time
            + (time.monotonic() - self._play_origin) * self.motion.rate.currentData(),
        )
        self.seek_preview(value)
        if value >= duration:
            self.preview_timer.stop()

    def pause_preview(self):
        if self.preview_timer.isActive():
            self._preview_tick()
        self.preview_timer.stop()

    def stop_preview(self):
        if not hasattr(self, "preview_timer"):
            return
        self.preview_timer.stop()
        if not self.preview_active:
            return
        self.preview_active = False
        for widget, enabled in self._preview_widgets:
            widget.setEnabled(enabled)
        self._preview_widgets = []
        self._preview_time = 0.0
        self.motion.seek.blockSignals(True)
        self.motion.seek.setValue(0)
        self.motion.seek.blockSignals(False)
        self.viewport.update_pose(self.fk, self.model.root_link, self.tool_link)
        self._sync_view()
        for i, joint in enumerate(self.model.active_joints):
            factor = 1000 if joint.kind == "prismatic" else 180 / np.pi
            if self.motion.state.item(i, 1) is not None:
                self.motion.state.item(i, 1).setText(f"{self.q[i] * factor:.4f}")
                self.motion.state.item(i, 2).setText("0.0000")
                self.motion.state.item(i, 3).setText("0.0000")
        self.motion.state.resizeColumnsToContents()
        if hasattr(self, "motion") and self.motion_trajectory is not None:
            self.motion.time_label.setText(
                f"원본 복원 · 궤적 {self.motion_trajectory.duration_s:.3f}s"
            )

    def _seek_slider(self, value):
        self.pause_preview()
        if self.motion_trajectory is not None:
            self.seek_preview(self.motion_trajectory.duration_s * (value / 10000))

    def _rate_changed(self, _):
        if self.preview_timer.isActive():
            self._play_time = self._preview_time
            self._play_origin = time.monotonic()

    def _motion_tab_changed(self, index):
        if self.preview_active and index != self.motion_tab:
            self.stop_preview()

    def show_motion_plots(self):
        if not self._valid_preview():
            return
        from robotstudio_ai.gui.motion_plots import MotionPlotDialog

        if self.plot_dialog is not None:
            self.plot_dialog.close()
        self.plot_dialog = MotionPlotDialog(
            self.model, self.motion_trajectory, self.motion_samples, self
        )
        dialog = self.plot_dialog

        def destroyed():
            if self.plot_dialog is dialog:
                self.plot_dialog = None

        dialog.destroyed.connect(destroyed)
        self.plot_dialog.show()

    def _set_busy(self, value):
        if value:
            self.stop_preview()
        super()._set_busy(value)
        if hasattr(self, "motion"):
            self.motion.job_enabled(not value)
            self.motion.cancel.setEnabled(value and self._motion_job_active)
            if not value:
                self._motion_job_active = False
                self._motion_cancel = None
                self._motion_buttons()
                if self._close_after_cancel:
                    self._close_after_cancel = False
                    QTimer.singleShot(0, self.close)

    def _show_error(self, message):
        if hasattr(self, "motion"):
            self.motion.status.setText("연산 실패 · " + message)
        super()._show_error(message)

    def closeEvent(self, event):
        if self.busy and self._motion_job_active:
            self._close_after_cancel = True
            self.cancel_motion()
            event.ignore()
            return
        self.stop_preview()
        super().closeEvent(event)
