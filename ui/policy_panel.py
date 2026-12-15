"""
Policy: run a trained policy (a LeRobot checkpoint from lerobot-train, e.g. ACT) on the
simulated arm and watch it in the twin and the camera panel.

MainWindow loads the checkpoint (core.sim_worker.PolicyLoader) and hands it to the simulation
(SimRobotWorker.request_run_policy); this is the form, the live state and a table of runs.
Each run puts the scene back to its start, so the same scene can be tried again; "New scene"
draws a fresh one with the chosen number of objects (ACT was trained with one).
Simulation only for now: nothing here can move a real arm.
"""
from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QAbstractItemView,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QProgressBar,
    QPushButton,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
)

from core.sim_expert import SIZE_THRESHOLD_MM
from core.sim_policy import MAX_EPISODE_S

COLUMNS = ("#", "Object", "W mm", "Placed in", "Should be", "Result", "Time")


class PolicyPanel(QGroupBox):
    load_requested = Signal(str)                    # checkpoint folder
    run_requested = Signal(str, float, float)       # target object name, threshold mm, max seconds
    stop_requested = Signal()
    new_scene_requested = Signal(int)               # objects per scene

    def __init__(self, parent=None):
        super().__init__("POLICY (run a trained policy in simulation)", parent)
        note = QLabel(
            "Loads a checkpoint from lerobot-train (the pretrained_model folder) and lets it drive the "
            "simulated arm. Each run starts the scene over. Needs PyTorch and LeRobot in this Python "
            "(docs/TRAINING.md)."
        )
        note.setObjectName("sectionCaption")
        note.setWordWrap(True)

        self.path_edit = QLineEdit()
        self.path_edit.setPlaceholderText("outputs/train/act-sort/checkpoints/last/pretrained_model")
        self.browse_btn = QPushButton("Browse...")
        self.browse_btn.clicked.connect(self._on_browse)
        self.load_btn = QPushButton("Load")
        self.load_btn.clicked.connect(self._on_load)
        self.policy_label = QLabel("No policy loaded.")
        self.policy_label.setObjectName("sectionCaption")
        self.policy_label.setWordWrap(True)

        self.objects_spin = QSpinBox()
        self.objects_spin.setRange(1, 3)
        self.objects_spin.setValue(1)
        self.objects_spin.setToolTip("Objects on the table in a new scene. Match the training data (ACT: 1).")
        self.scene_btn = QPushButton("New scene")
        self.scene_btn.setToolTip("Draw a fresh random scene with this many objects.")
        self.scene_btn.clicked.connect(lambda: self.new_scene_requested.emit(self.objects_spin.value()))
        self.target_combo = QComboBox()
        self.target_combo.setToolTip("The object the instruction names (a policy without language, like ACT, "
                                     "ignores it - use one object).")
        self.threshold_spin = QDoubleSpinBox()
        self.threshold_spin.setRange(5.0, 150.0)
        self.threshold_spin.setDecimals(0)
        self.threshold_spin.setValue(SIZE_THRESHOLD_MM)
        self.threshold_spin.setSuffix(" mm")
        self.threshold_spin.setToolTip("Sorting threshold: narrower objects belong in the blue bin. "
                                       "Judges the result; only a language policy hears it.")
        self.max_spin = QSpinBox()
        self.max_spin.setRange(5, 300)
        self.max_spin.setValue(int(MAX_EPISODE_S))
        self.max_spin.setSuffix(" s")
        self.max_spin.setToolTip("The run stops after this much simulated time.")

        self.run_btn = QPushButton("Run policy")
        self.run_btn.setObjectName("primaryButton")
        self.run_btn.clicked.connect(self._on_run)
        self.stop_btn = QPushButton("Stop")
        self.stop_btn.clicked.connect(self.stop_requested)
        self.stop_btn.setEnabled(False)
        self.progress = QProgressBar()
        self.progress.setTextVisible(False)
        self.progress.setRange(0, 1000)
        self.status_label = QLabel("")
        self.status_label.setWordWrap(True)
        self.task_label = QLabel("")
        self.task_label.setObjectName("sectionCaption")
        self.task_label.setWordWrap(True)

        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QAbstractItemView.NoSelection)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setMinimumHeight(140)
        self.summary_label = QLabel("")
        self.clear_btn = QPushButton("Clear runs")
        self.clear_btn.clicked.connect(self.clear_runs)

        layout = QVBoxLayout(self)
        layout.addWidget(note)
        row = QHBoxLayout()
        row.addWidget(self.path_edit, 1)
        row.addWidget(self.browse_btn)
        row.addWidget(self.load_btn)
        layout.addLayout(row)
        layout.addWidget(self.policy_label)
        row = QHBoxLayout()
        row.addWidget(QLabel("Objects"))
        row.addWidget(self.objects_spin)
        row.addWidget(self.scene_btn)
        row.addStretch(1)
        layout.addLayout(row)
        row = QHBoxLayout()
        row.addWidget(QLabel("Target"))
        row.addWidget(self.target_combo, 1)
        layout.addLayout(row)
        row = QHBoxLayout()
        row.addWidget(QLabel("Threshold"))
        row.addWidget(self.threshold_spin)
        row.addWidget(QLabel("Max time"))
        row.addWidget(self.max_spin)
        row.addStretch(1)
        layout.addLayout(row)
        row = QHBoxLayout()
        row.addWidget(self.run_btn, 1)
        row.addWidget(self.stop_btn)
        layout.addLayout(row)
        layout.addWidget(self.progress)
        layout.addWidget(self.status_label)
        layout.addWidget(self.task_label)
        layout.addWidget(self.table, 1)
        row = QHBoxLayout()
        row.addWidget(self.summary_label, 1)
        row.addWidget(self.clear_btn)
        layout.addLayout(row)

        self._sim_live = False
        self._loaded = False
        self._loading = False
        self._running = False
        self._target_width: float | None = None
        self._target_label = ""
        self._refresh()

    # -- user actions -----------------------------------------------------------
    def _on_browse(self) -> None:
        folder = QFileDialog.getExistingDirectory(self, "Checkpoint (pretrained_model folder)", self.path_edit.text())
        if folder:
            self.path_edit.setText(folder)

    def _on_load(self) -> None:
        path = self.path_edit.text().strip()
        if path:
            self.load_requested.emit(path)

    def _on_run(self) -> None:
        self.run_requested.emit(self.target_combo.currentData() or "", self.threshold_spin.value(),
                                float(self.max_spin.value()))

    # -- driven by MainWindow -----------------------------------------------------
    def set_sim_live(self, live: bool) -> None:
        self._sim_live = live
        if not live:
            self.target_combo.clear()
        self._refresh()

    def set_scene(self, objects) -> None:
        """The scene's objects (core.sim_scene.SceneObject); the first is selected."""
        self.target_combo.clear()
        for obj in objects:
            self.target_combo.addItem(f"{obj.width_mm:.0f} mm wide {obj.shape} ({obj.name})", obj.name)
        self._refresh()

    def set_loading(self, path: str) -> None:
        self._loading = True
        self.policy_label.setText(f"Loading {path} ...")
        self._refresh()

    def set_loaded(self, text: str | None, error: str = "") -> None:
        """`text` describes the loaded policy; None (with `error`) if loading failed."""
        self._loading = False
        if text is not None:
            self._loaded = True
            self.policy_label.setText(text)
        else:
            self.policy_label.setText(f"Not loaded: {error}" + (" (the previous policy is kept)" if self._loaded else ""))
        self._refresh()

    def set_running(self, running: bool) -> None:
        self._running = running
        self._refresh()

    def on_started(self, info: dict) -> None:
        self._target_width = info.get("width_mm")
        self._target_label = info.get("target", "")
        self.task_label.setText(f"Instruction: {info.get('task', '')}")
        self.status_label.setText("Running...")
        self.set_running(True)

    def on_progress(self, seconds: float) -> None:
        limit = max(1, self.max_spin.value())
        self.progress.setValue(int(1000 * min(1.0, seconds / limit)))
        self.status_label.setText(f"Running... {seconds:4.1f} s")

    def on_finished(self, result, message: str) -> None:
        self.set_running(False)
        self.progress.setValue(0)
        if result is None:
            self.status_label.setText(message or "Stopped.")
            return
        ok = result.success
        self.status_label.setText(
            ("SUCCESS" if ok else "FAIL") + f": {result.true_width_mm:.1f} mm -> {result.placed_in or 'no bin'} "
            f"(should be {result.bin_correct}), {result.seconds:.1f} s" + ("" if result.homed else ", not back home")
            + (f" - {result.message}" if result.message else ""))
        r = self.table.rowCount()
        self.table.insertRow(r)
        cells = (str(r + 1), self._target_label, f"{result.true_width_mm:.1f}", result.placed_in or "-",
                 result.bin_correct, "OK" if ok else "FAIL", f"{result.seconds:.1f} s")
        for c, text in enumerate(cells):
            self.table.setItem(r, c, QTableWidgetItem(text))
        self.table.scrollToBottom()
        self._update_summary()

    def clear_runs(self) -> None:
        self.table.setRowCount(0)
        self._update_summary()

    # -- internals ----------------------------------------------------------------
    def _update_summary(self) -> None:
        n = self.table.rowCount()
        ok = sum(1 for r in range(n) if self.table.item(r, 5).text() == "OK")
        self.summary_label.setText(f"{ok} of {n} runs succeeded" if n else "")

    def _refresh(self) -> None:
        idle = not self._running
        self.load_btn.setEnabled(idle and not self._loading)
        self.browse_btn.setEnabled(idle and not self._loading)
        self.path_edit.setEnabled(idle and not self._loading)
        for widget in (self.objects_spin, self.scene_btn, self.target_combo, self.threshold_spin, self.max_spin):
            widget.setEnabled(idle and self._sim_live)
        self.run_btn.setEnabled(idle and self._sim_live and self._loaded and not self._loading
                                and self.target_combo.count() > 0)
        self.stop_btn.setEnabled(self._running)
        if not self._sim_live and idle:
            self.status_label.setText("Connect the follower in Simulation mode to run a policy.")
        elif idle and self.status_label.text().startswith("Connect the follower"):
            self.status_label.setText("")
