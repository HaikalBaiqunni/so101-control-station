"""Top bar: robot picker, connection chips, drawer/page buttons and Stop.

It floats over the page below it (see ShellHost) as two rounded groups and a
Stop button; the strip between them is masked out, so the digital twin under
it still receives mouse orbit / zoom there."""
from __future__ import annotations

from PySide6.QtCore import QEvent, QSize, Qt, Signal
from PySide6.QtGui import QRegion
from PySide6.QtWidgets import QComboBox, QFrame, QHBoxLayout, QLabel, QPushButton, QWidget

from .icons import icon
from .style import COLORS

CHIP_STATES = ("off", "good", "warn")
BAR_H = 72   # height reserved at the top of every page so nothing sits under the bar


class TopBar(QWidget):
    """Pure view: it owns no robot state. MainWindow feeds it through
    set_chip() and listens to nav_toggled / stop_requested."""

    nav_toggled = Signal(str, bool)   # "waypoints" | "telemetry" | "tune" | "record" | "gauge" | "policy" | "setup", checked
    stop_requested = Signal()
    palette_requested = Signal()
    about_requested = Signal()
    layout_requested = Signal()       # the Classic layout's way back to the Workspace layout

    NAV = (("waypoints", "Waypoints"), ("telemetry", "Telemetry"), ("tune", "Tune"),
           ("record", "Record"), ("gauge", "Gauge"), ("policy", "Policy"), ("setup", "Setup"))
    BAR_H = BAR_H

    def __init__(self, robot_combo: QComboBox):
        super().__init__()
        self.setObjectName("topBar")
        self.robot_combo = robot_combo

        layout = QHBoxLayout(self)
        layout.setContentsMargins(16, 8, 16, 8)
        layout.setSpacing(10)

        self.left_pill = QFrame()
        self.left_pill.setObjectName("topPill")
        left = QHBoxLayout(self.left_pill)
        left.setContentsMargins(14, 4, 14, 4)
        left.setSpacing(8)
        left.addWidget(QLabel("Robot"))
        robot_combo.setMinimumWidth(210)   # keep the full robot name readable when the chips grow
        left.addWidget(robot_combo)
        self.chips: dict[str, QLabel] = {}
        for key, text in (("follower", "Follower"), ("leader", "Leader"),
                          ("torque", "Torque"), ("source", "Manual")):
            chip = QLabel(text)
            chip.setObjectName("chip")
            chip.setProperty("state", "off")
            self.chips[key] = chip
            left.addWidget(chip)
        layout.addWidget(self.left_pill)
        layout.addStretch(1)

        self.width_pill = QFrame()      # the gripper as a caliper: big, readable from across the bench
        self.width_pill.setObjectName("topPill")
        width_row = QHBoxLayout(self.width_pill)
        width_row.setContentsMargins(18, 2, 18, 2)
        width_row.setSpacing(10)
        self.width_caption = QLabel("Gripper")
        self.width_caption.setObjectName("widthCaption")
        self.width_value = QLabel("-")
        self.width_value.setObjectName("widthValue")
        self.width_value.setProperty("state", "free")
        width_row.addWidget(self.width_caption)
        width_row.addWidget(self.width_value)
        self.width_pill.hide()
        layout.addWidget(self.width_pill)
        layout.addStretch(1)

        self.right_pill = QFrame()
        self.right_pill.setObjectName("topPill")
        right = QHBoxLayout(self.right_pill)
        right.setContentsMargins(8, 5, 8, 5)
        right.setSpacing(4)
        self.search_btn = QPushButton("")
        self.search_btn.setObjectName("segButton")
        self.search_btn.setFocusPolicy(Qt.NoFocus)
        self.search_btn.setIcon(icon("search", COLORS["text_muted"]))
        self.search_btn.setIconSize(QSize(18, 18))
        self.search_btn.setToolTip("Command palette (Ctrl+K)")
        self.search_btn.clicked.connect(self.palette_requested)
        right.addWidget(self.search_btn)
        self.nav_buttons: dict[str, QPushButton] = {}
        self.nav_box = QWidget()          # the Workspace layout hides this: its rail does the navigating
        self.nav_box.setObjectName("plainBox")
        nav_row = QHBoxLayout(self.nav_box)
        nav_row.setContentsMargins(0, 0, 0, 0)
        nav_row.setSpacing(4)
        right.addWidget(self.nav_box)
        for key, text in self.NAV:
            button = QPushButton(text)
            button.setObjectName("segButton")
            button.setCheckable(True)
            button.setFocusPolicy(Qt.NoFocus)   # keep arrow/space keys for keyboard jog
            button.setIcon(icon(key, COLORS["text_muted"], "#06121f"))
            button.setIconSize(QSize(18, 18))
            button.toggled.connect(lambda checked, k=key: self.nav_toggled.emit(k, checked))
            self.nav_buttons[key] = button
            nav_row.addWidget(button)
        self.layout_btn = QPushButton("Workspace")
        self.layout_btn.setObjectName("segButton")
        self.layout_btn.setFocusPolicy(Qt.NoFocus)
        self.layout_btn.setToolTip("Switch to the Workspace layout: docked tiles and a task rail (applies after a restart)")
        self.layout_btn.clicked.connect(self.layout_requested)
        self.layout_btn.hide()            # only the Classic layout shows it
        right.addWidget(self.layout_btn)
        self.about_btn = QPushButton("")
        self.about_btn.setObjectName("segButton")
        self.about_btn.setFocusPolicy(Qt.NoFocus)
        self.about_btn.setIcon(icon("info", COLORS["text_muted"]))
        self.about_btn.setIconSize(QSize(18, 18))
        self.about_btn.setToolTip("About this app")
        self.about_btn.clicked.connect(self.about_requested)
        right.addWidget(self.about_btn)
        layout.addWidget(self.right_pill)

        self.stop_btn = QPushButton("Stop")
        self.stop_btn.setObjectName("dangerButton")
        self.stop_btn.setFocusPolicy(Qt.NoFocus)
        self.stop_btn.setIcon(icon("stop", "#2a0a0a"))
        self.stop_btn.setIconSize(QSize(18, 18))
        self.stop_btn.setToolTip("Torque OFF on the follower and switch control back to Manual")
        self.stop_btn.clicked.connect(self.stop_requested)
        layout.addWidget(self.stop_btn)

        for widget in (self.left_pill, self.width_pill, self.right_pill, self.stop_btn):
            widget.installEventFilter(self)   # their size changes when chip text / buttons change

    # -- input passthrough: only the pills and Stop take the mouse -------------
    def _update_mask(self) -> None:
        region = QRegion()
        for widget in (self.left_pill, self.width_pill, self.right_pill, self.stop_btn):
            if not widget.isHidden() and not widget.geometry().isEmpty():
                region = region.united(QRegion(widget.geometry()))
        self.setMask(region)

    COMPACT_BELOW_PX = 1600   # narrower than this the nav buttons drop their labels (icons stay)

    def _apply_compact(self) -> None:
        compact = self.width() < self.COMPACT_BELOW_PX
        for key, text in self.NAV:
            button = self.nav_buttons[key]
            button.setText("" if compact else text)
            button.setToolTip(text if compact else "")

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._apply_compact()
        self._update_mask()

    def eventFilter(self, obj, event) -> bool:
        if event.type() in (QEvent.Resize, QEvent.Move, QEvent.Show):
            self._update_mask()
        return super().eventFilter(obj, event)

    def showEvent(self, event) -> None:
        super().showEvent(event)
        self._update_mask()

    def set_chip(self, key: str, text: str, state: str) -> None:
        chip = self.chips[key]
        chip.setText(text)
        chip.setProperty("state", state if state in CHIP_STATES else "off")
        chip.style().unpolish(chip)   # dynamic property: force the QSS to re-evaluate
        chip.style().polish(chip)

    def set_width(self, text: str, state: str = "free", caption: str = "Gripper") -> None:
        """Big gripper-width readout; empty text hides it. state: free (jaw moving) | grip (touching)."""
        self.width_pill.setVisible(bool(text))
        if not text:
            return
        self.width_caption.setText(caption)
        self.width_value.setText(text)
        if self.width_value.property("state") != state:
            self.width_value.setProperty("state", state)
            self.width_value.style().unpolish(self.width_value)
            self.width_value.style().polish(self.width_value)

    def set_nav_visible(self, visible: bool) -> None:
        """Hide the drawer / page buttons (they keep working as state: the Workspace rail drives them)."""
        self.nav_box.setVisible(visible)
        self._update_mask()

    def set_nav_checked(self, key: str, checked: bool) -> None:
        """Programmatic check without re-emitting nav_toggled."""
        button = self.nav_buttons[key]
        button.blockSignals(True)
        button.setChecked(checked)
        button.blockSignals(False)


class ShellHost(QWidget):
    """Holds the page stack full-size with the top bar floating over it."""

    def __init__(self, content: QWidget, overlay: QWidget):
        super().__init__()
        self.content = content
        self.overlay = overlay
        content.setParent(self)
        overlay.setParent(self)
        overlay.raise_()

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self.content.setGeometry(0, 0, self.width(), self.height())
        self.overlay.setGeometry(0, 0, self.width(), BAR_H)
        self.overlay.raise_()
