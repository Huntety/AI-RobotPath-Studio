"""Per-joint plots; quantities with different units never share a joint's axis."""

import numpy as np
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg, NavigationToolbar2QT
from matplotlib.figure import Figure
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QDialog, QVBoxLayout


class MotionPlotDialog(QDialog):
    def __init__(self, model, trajectory, samples, parent=None):
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        self.setWindowTitle("Trajectory · joint position / velocity / acceleration")
        self.resize(1150, 850)
        layout = QVBoxLayout(self)
        figure = Figure(figsize=(11, 8), layout="constrained")
        canvas = FigureCanvasQTAgg(figure)
        layout.addWidget(NavigationToolbar2QT(canvas, self))
        layout.addWidget(canvas)
        n = len(model.active_joints)
        if not n:
            return
        axes = figure.subplots(n, 3, squeeze=False)
        times = np.array([s.time_s for s in samples])
        data = [
            np.array([getattr(s, key) for s in samples])
            for key in ("positions", "velocities", "accelerations")
        ]
        for i, joint in enumerate(model.active_joints):
            factor = 1000 if joint.kind == "prismatic" else 180 / np.pi
            unit = "mm" if joint.kind == "prismatic" else "deg"
            for column, (values, label) in enumerate(
                zip(data, (unit, unit + "/s", unit + "/s^2"), strict=True)
            ):
                ax = axes[i, column]
                ax.plot(times, values[:, i] * factor, color="#1599b2", linewidth=1.3)
                ax.set_ylabel(f"{joint.name}\n{label}", fontsize=7)
                ax.tick_params(labelsize=7)
                ax.grid(True, alpha=0.25)
                if column:
                    limit = (
                        trajectory.limits.max_velocity[i] * trajectory.speed_scale
                        if column == 1
                        else trajectory.limits.max_acceleration[i] * trajectory.speed_scale**2
                    ) * factor
                    ax.axhline(limit, color="#b64e58", linestyle="--", linewidth=0.7)
                    ax.axhline(-limit, color="#b64e58", linestyle="--", linewidth=0.7)
                if i == n - 1:
                    ax.set_xlabel("time (s)", fontsize=8)
        for ax, title in zip(axes[0], ("Position", "Velocity", "Acceleration"), strict=True):
            ax.set_title(title)
        canvas.draw()
