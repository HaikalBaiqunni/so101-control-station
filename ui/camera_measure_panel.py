"""
"Size from camera": length x width x height of every object on the table, from the overhead
depth camera (core/measure.py). Part of the Measure task, next to the gripper gauge.

MainWindow does the measuring; this shows the annotated picture and a table. In the
simulator each row also shows the object's true size and the error, which is how the
measurement is checked before trusting it on the real table.
"""
from __future__ import annotations

import numpy as np
from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QAbstractItemView,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

COLUMNS = ("#", "L mm", "W mm", "H mm", "True L x W x H", "Max error")
PREVIEW_W = 400


class CameraMeasurePanel(QWidget):
    measure_requested = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.measure_btn = QPushButton("Measure from camera")
        self.measure_btn.setToolTip("Measure every object on the table from the overhead depth camera.")
        self.measure_btn.clicked.connect(self.measure_requested)
        self.status_label = QLabel("")
        self.status_label.setObjectName("sectionCaption")
        self.status_label.setWordWrap(True)
        self.image_label = QLabel()
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.hide()
        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QAbstractItemView.NoSelection)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.hide()

        row = QHBoxLayout()
        row.addWidget(self.measure_btn, 1)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        layout.addLayout(row)
        layout.addWidget(self.status_label)
        layout.addWidget(self.image_label)
        layout.addWidget(self.table)
        self.set_available(False, "Needs a depth camera - available in Simulation mode for now.")

    def set_available(self, available: bool, reason: str = "") -> None:
        self.measure_btn.setEnabled(available)
        self.status_label.setText("" if available else reason)

    def set_status(self, text: str) -> None:
        self.status_label.setText(text)

    def show_result(self, image: np.ndarray, rows: list[tuple]) -> None:
        """`image` RGB uint8; each row (L, W, H, truth (L, W, H) or None) in mm."""
        h, w, _ = image.shape
        qimage = QImage(np.ascontiguousarray(image).data, w, h, 3 * w, QImage.Format_RGB888).copy()
        self.image_label.setPixmap(QPixmap.fromImage(qimage).scaledToWidth(min(PREVIEW_W, w), Qt.SmoothTransformation))
        self.image_label.show()
        self.table.setRowCount(len(rows))
        for i, (length, width, height, truth) in enumerate(rows):
            cells = [str(i + 1), f"{length:.1f}", f"{width:.1f}", f"{height:.1f}"]
            if truth is None:
                cells += ["-", "-"]
            else:
                error = max(abs(length - truth[0]), abs(width - truth[1]), abs(height - truth[2]))
                cells += [f"{truth[0]:.1f} x {truth[1]:.1f} x {truth[2]:.1f}", f"{error:.1f} mm"]
            for j, text in enumerate(cells):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(i, j, item)
        self.table.setFixedHeight(self.table.horizontalHeader().height() + 4 + sum(
            self.table.rowHeight(r) for r in range(len(rows))))
        self.table.show()
