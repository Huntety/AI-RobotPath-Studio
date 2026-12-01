"""Path/timing/playback controls with explicitly sourced per-joint motion limits."""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSlider,
    QSpinBox,
    QTableWidget,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from robotstudio_ai.gui.object_editor import spin


class MotionPanel(QWidget):
    def __init__(self):
        super().__init__()
        outer = QVBoxLayout(self)
        self.pages = QTabWidget()
        outer.addWidget(self.pages)
        planning, timing, playback = QWidget(), QWidget(), QWidget()
        self.pages.addTab(planning, "경로")
        self.pages.addTab(timing, "시간 한계")
        self.pages.addTab(playback, "재생")
        layout = QVBoxLayout(planning)
        self.start_label = QLabel("시작 q 없음")
        self.goal_label = QLabel("목표 q 없음")
        self.start_label.setWordWrap(True)
        self.goal_label.setWordWrap(True)
        row = QHBoxLayout()
        self.start = QPushButton("현재 → 시작")
        self.goal = QPushButton("현재 → 목표")
        row.addWidget(self.start)
        row.addWidget(self.goal)
        layout.addLayout(row)
        layout.addWidget(self.start_label)
        layout.addWidget(self.goal_label)
        self.goal_ik = QPushButton("현재 유효한 IK 후보 → 목표")
        layout.addWidget(self.goal_ik)
        form = QFormLayout()
        self.seed = QDoubleSpinBox()
        self.seed.setRange(0, 2147483647)
        self.seed.setDecimals(0)
        self.seed.setKeyboardTracking(False)
        self.step = spin(0.001, 1, " 정규화", 4)
        self.seconds = spin(0.1, 300, " s", 1)
        self.iterations = QSpinBox()
        self.iterations.setRange(1, 100000)
        self.shortcuts = QSpinBox()
        self.shortcuts.setRange(0, 500)
        for label, field in (
            ("Random seed", self.seed),
            ("확장 step", self.step),
            ("탐색 시간 예산", self.seconds),
            ("최대 반복", self.iterations),
            ("단축 시도", self.shortcuts),
        ):
            form.addRow(label, field)
        layout.addLayout(form)
        self.apply = QPushButton("설정 적용 · 프로젝트에 저장")
        layout.addWidget(self.apply)
        self.plan = QPushButton("RRT-Connect 경로 생성 · 전체 재검사")
        layout.addWidget(self.plan)
        self.show_tree = QCheckBox("탐색 tree 표시 · 최대 600 edge")
        self.show_tree.setChecked(True)
        layout.addWidget(self.show_tree)
        self.fit = QPushButton("경로·탐색 tree·작업환경 화면 맞춤")
        layout.addWidget(self.fit)
        layout.addStretch()
        layout = QVBoxLayout(timing)
        self.example = QPushButton("미리보기 예시 한계값 선택")
        layout.addWidget(self.example)
        self.limits = QTableWidget(0, 3)
        self.limits.setHorizontalHeaderLabels(["관절 / 단위", "최대 속도", "최대 가속도"])
        self.limits.setMinimumHeight(210)
        layout.addWidget(self.limits)
        self.source = QLineEdit()
        self.source.setPlaceholderText("제한값 출처를 입력하세요")
        self.source.setMaxLength(500)
        form = QFormLayout()
        form.addRow("출처", self.source)
        self.scale = spin(1, 100, " %", 1)
        form.addRow("계획 속도 배율", self.scale)
        layout.addLayout(form)
        note = QLabel(
            "S922 한계 미확정 · 예시값은 제조사 사양이 아닙니다.\n"
            "회전 °/s, °/s² · 직동 mm/s, mm/s²\n"
            "입력 후 경로 탭의 설정 적용과 경로 생성을 다시 실행하세요."
        )
        note.setWordWrap(True)
        note.setObjectName("warning")
        layout.addWidget(note)
        self.time = QPushButton("유효 경로 → 시간 궤적 생성 · 재검사")
        layout.addWidget(self.time)
        layout.addStretch()
        layout = QVBoxLayout(playback)
        self.time_label = QLabel("검증된 시간 궤적 없음")
        self.time_label.setWordWrap(True)
        layout.addWidget(self.time_label)
        self.seek = QSlider(Qt.Orientation.Horizontal)
        self.seek.setRange(0, 10000)
        layout.addWidget(self.seek)
        row = QHBoxLayout()
        self.play = QPushButton("재생")
        self.pause = QPushButton("일시 정지")
        self.stop = QPushButton("정지 · 원본 복원")
        for button in (self.play, self.pause, self.stop):
            row.addWidget(button)
        layout.addLayout(row)
        self.rate = QComboBox()
        for value in (0.25, 0.5, 1.0, 2.0, 4.0):
            self.rate.addItem(f"{value:g}× 표시 배속", value)
        self.rate.setCurrentIndex(2)
        layout.addWidget(self.rate)
        self.state = QTableWidget(0, 4)
        self.state.setHorizontalHeaderLabels(["관절", "q", "dq/s", "ddq/s²"])
        self.state.setMinimumHeight(190)
        self.state.verticalHeader().setDefaultSectionSize(24)
        layout.addWidget(self.state)
        self.plot = QPushButton("관절 위치·속도·가속도 그래프")
        layout.addWidget(self.plot)
        note = QLabel(
            "재생은 검증된 궤적의 화면 미리보기입니다.\n"
            "회전 °·직동 mm와 계획 속도·가속도를 표시합니다.\n"
            "원본 장면/Undo 이력을 바꾸지 않으며 정지 시 복원합니다.\n"
            "표시 배속은 계획한 속도·가속도 한계를 변경하지 않습니다."
        )
        note.setWordWrap(True)
        layout.addWidget(note)
        layout.addStretch()
        self.status = QLabel("시작/목표를 지정하세요.")
        self.status.setWordWrap(True)
        outer.addWidget(self.status)
        self.cancel = QPushButton("진행 중 계산 취소")
        self.cancel.setEnabled(False)
        outer.addWidget(self.cancel)

    def job_enabled(self, enabled):
        self.pages.setEnabled(enabled)
        self.cancel.setEnabled(not enabled)
