from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QComboBox,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QLabel,
    QLineEdit,
    QPushButton,
)

from core.sim_worker import SIM_PORT

from .setup_panel import configure_port_combo, fill_port_combo
from .toggle_switch import ToggleSwitch


class ConnectionPanel(QGroupBox):
    connect_requested = Signal(str, str)     # (port, calibration_path)
    disconnect_requested = Signal()
    torque_requested = Signal(bool)          # True = enable, False = disable
    calibrate_gripper_requested = Signal()
    calibrate_gripper_auto_requested = Signal()   # start, or cancel a search that is running
    new_scene_requested = Signal()                # simulation only: re-randomise the objects

    def __init__(self, parent=None):
        super().__init__("CONNECTION", parent)

        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)
        configure_port_combo(self.port_combo)
        self._refresh_ports()

        self.refresh_btn = refresh_btn = QPushButton("Refresh")
        refresh_btn.clicked.connect(self._refresh_ports)

        self.calib_edit = QLineEdit()
        self.calib_edit.setPlaceholderText("path to LeRobot calibration .json")
        self.browse_btn = browse_btn = QPushButton("Browse")
        browse_btn.clicked.connect(self._browse_calibration)

        self.connect_btn = QPushButton("Connect")
        self.connect_btn.setObjectName("primaryButton")
        self.connect_btn.clicked.connect(self._on_connect_clicked)

        self.torque_on_btn = QPushButton("Torque ON")
        self.torque_on_btn.clicked.connect(lambda: self.torque_requested.emit(True))
        self.torque_off_btn = QPushButton("Torque OFF")
        self.torque_off_btn.setObjectName("dangerButton")
        self.torque_off_btn.clicked.connect(lambda: self.torque_requested.emit(False))

        self.status_label = QLabel("DISCONNECTED")
        self.status_label.setObjectName("statusDanger")

        # Only meaningful for the reBot B601-DM follower (Damiao motors) -
        # hidden by default, shown only for that profile
        # (set_gripper_calibration_visible). Added directly after a real
        # incident: RobotProfile.preview_ranges' assumed gripper range didn't
        # match this unit's true mechanical travel, and held-down jogging
        # past the real stop stalled the motor until a fuse blew.
        self.calibrate_gripper_btn = QPushButton("Calibrate gripper range by hand...")
        self.calibrate_gripper_btn.setVisible(False)
        self.calibrate_gripper_btn.clicked.connect(self.calibrate_gripper_requested)
        self.calibrate_gripper_auto_btn = QPushButton("Auto-calibrate gripper range")
        self.calibrate_gripper_auto_btn.setVisible(False)
        self.calibrate_gripper_auto_btn.clicked.connect(self.calibrate_gripper_auto_requested)

        # Simulation: a MuJoCo copy of the robot instead of the real one, offered only for
        # robots that have a simulated workcell (MainWindow.set_simulation_available).
        self.sim_switch = ToggleSwitch("Simulation (MuJoCo, no hardware)")
        self.sim_switch.setToolTip(
            "Connect to a simulated arm on a table with random objects, instead of the\n"
            "real robot. Everything else - jog, teaching, recorder - works the same."
        )
        self.sim_switch.setVisible(False)
        self.sim_switch.toggled.connect(lambda _on: self._refresh_rows())
        self.new_scene_btn = QPushButton("New scene")
        self.new_scene_btn.setToolTip("Re-randomise the objects on the simulated table (keeps the arm's pose).")
        self.new_scene_btn.clicked.connect(self.new_scene_requested)
        self.scene_label = QLabel("")
        self.scene_label.setObjectName("sectionCaption")
        self.scene_label.setWordWrap(True)
        self._connected = False
        self._sim_session = False

        layout = QGridLayout(self)
        layout.setVerticalSpacing(10)
        self.port_label = QLabel("Port")
        self.calib_label = QLabel("Calibration")
        layout.addWidget(self.sim_switch, 7, 0, 1, 3)
        layout.addWidget(self.new_scene_btn, 8, 0, 1, 3)
        layout.addWidget(self.scene_label, 9, 0, 1, 3)
        layout.addWidget(self.port_label, 0, 0)
        layout.addWidget(self.port_combo, 0, 1)
        layout.addWidget(refresh_btn, 0, 2)
        layout.addWidget(self.calib_label, 1, 0)
        layout.addWidget(self.calib_edit, 1, 1)
        layout.addWidget(browse_btn, 1, 2)
        layout.addWidget(self.connect_btn, 2, 0, 1, 2)
        layout.addWidget(self.status_label, 2, 2)
        layout.addWidget(self.torque_on_btn, 3, 0)
        layout.addWidget(self.torque_off_btn, 3, 1)
        layout.addWidget(self.calibrate_gripper_auto_btn, 4, 0, 1, 3)
        layout.addWidget(self.calibrate_gripper_btn, 5, 0, 1, 3)
        self.set_connected(False)   # after the layout: it hides rows that must exist first
        layout.setRowStretch(10, 1)   # spare height goes below the rows, not between them

    def set_gripper_calibration_visible(self, visible: bool) -> None:
        self.calibrate_gripper_btn.setVisible(visible)
        self.calibrate_gripper_auto_btn.setVisible(visible)

    def set_gripper_auto_running(self, running: bool) -> None:
        self.calibrate_gripper_auto_btn.setText("Cancel auto-calibration" if running else "Auto-calibrate gripper range")
        self.calibrate_gripper_btn.setEnabled(not running)

    def _refresh_ports(self) -> None:
        current = self.port_combo.currentText()
        self.port_combo.clear()
        fill_port_combo(self.port_combo)
        if current:
            self.port_combo.setEditText(current)

    def selected_port(self) -> str:
        """The combo shows "COM5 - USB-SERIAL CH340"; the SDK needs "COM5"."""
        text = self.port_combo.currentText().strip()
        index = self.port_combo.findText(text)
        if index >= 0:
            return self.port_combo.itemData(index)
        return text.split(" - ", 1)[0].strip()

    def _browse_calibration(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Select calibration file", "", "JSON (*.json)")
        if path:
            self.calib_edit.setText(path)

    def simulation_selected(self) -> bool:
        # isHidden, not isVisible: isVisible is also False while the card's window or page is not
        # on screen, and then Connect would quietly fall through to the real-hardware path.
        return not self.sim_switch.isHidden() and self.sim_switch.isChecked()

    def set_simulation_available(self, available: bool) -> None:
        self.sim_switch.setVisible(available)
        if not available and not self._connected:
            self.sim_switch.setChecked(False)
        self._refresh_rows()

    def set_scene_text(self, text: str) -> None:
        self.scene_label.setText(text)

    def _on_connect_clicked(self) -> None:
        if self.connect_btn.text() == "Connect":
            if self.simulation_selected():
                self.connect_requested.emit(SIM_PORT, "")
            else:
                self.connect_requested.emit(self.selected_port(), self.calib_edit.text())
        else:
            self.disconnect_requested.emit()

    def _refresh_rows(self) -> None:
        # The port / calibration rows only matter until connected (and never for the
        # simulation); hiding them keeps the floating card short while the arm is in use.
        hide_port = self._connected or self.simulation_selected()
        for widget in (self.port_label, self.port_combo, self.refresh_btn,
                       self.calib_label, self.calib_edit, self.browse_btn):
            widget.setVisible(not hide_port)
        sim_live = self._connected and self._sim_session
        self.new_scene_btn.setVisible(sim_live)
        self.scene_label.setVisible(sim_live and bool(self.scene_label.text()))
        self.sim_switch.setEnabled(not self._connected)

    def set_connected(self, connected: bool) -> None:
        if connected and not self._connected:
            self._sim_session = self.simulation_selected()
        self._connected = connected
        if not connected:
            self._sim_session = False
            self.scene_label.setText("")
        self.connect_btn.setText("Disconnect" if connected else "Connect")
        self.torque_on_btn.setEnabled(connected)
        self.torque_off_btn.setEnabled(connected)
        self.status_label.setText("CONNECTED" if connected else "DISCONNECTED")
        self.status_label.setObjectName("statusGood" if connected else "statusDanger")
        # the objectName selects the colour: Qt only re-reads it after an explicit repolish
        self.status_label.style().unpolish(self.status_label)
        self.status_label.style().polish(self.status_label)
        self._refresh_rows()
