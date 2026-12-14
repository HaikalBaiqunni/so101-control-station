"""Tests for the simulated follower as the app sees it: SimRobotWorker on its own, then the
whole MainWindow flow - switch to Simulation, connect, jog, new scene, disconnect.

The simulation never renders here (MUJOCO_GL=disable in conftest): the twin fails to load
its renderer and says so, which is fine - these tests are about physics and wiring. The
overhead camera needs GL, so only its listing is checked.
"""
from __future__ import annotations

import gc
import time

import pytest
from PySide6.QtWidgets import QApplication

from core import sim_scene
from core.robot_profiles import PROFILES
from core.sim_robot import HOME_APP
from core.sim_worker import SIM_CAMERA_SOURCE, SIM_PORT, SimRobotWorker
from ui import main_window as mw

PROFILE = PROFILES["rebot_b601_dm"]


@pytest.fixture(scope="module")
def qapp():
    return QApplication.instance() or QApplication([])


@pytest.fixture(autouse=True)
def _no_modal_dialogs(monkeypatch):
    """A modal message box would block the test forever; record it and fail instead."""
    shown = []

    def record(*args, **_kwargs):
        shown.append(args[1:3])
        return 0

    for name in ("warning", "information", "critical", "question"):
        monkeypatch.setattr(mw.QMessageBox, name, record)
    yield shown
    assert not shown, f"unexpected dialog(s): {shown}"


@pytest.fixture(autouse=True)
def _scenes_in_tmp(tmp_path, monkeypatch):
    """Generated scene files go to the test's tmp folder, not the user's temp dir."""
    monkeypatch.setattr(sim_scene, "default_scene_dir", lambda: str(tmp_path / "scenes"))
    monkeypatch.setattr(mw, "default_scene_dir", lambda: str(tmp_path / "scenes"))


def wait_for(qapp, condition, timeout_s=15.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        qapp.processEvents()
        if condition():
            return True
        time.sleep(0.01)
    return False


def pump(qapp, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        qapp.processEvents()
        time.sleep(0.01)


# --------------------------------------------------------------------------- the worker alone
@pytest.fixture
def worker(qapp):
    w = SimRobotWorker(PROFILE, seed=4)
    events = {"connected": [], "positions": [], "scenes": [], "errors": [], "telemetry": []}
    w.connection_changed.connect(events["connected"].append)
    w.positions_updated.connect(events["positions"].append)
    w.scene_ready.connect(events["scenes"].append)
    w.error.connect(events["errors"].append)
    w.telemetry_updated.connect(events["telemetry"].append)
    w.events = events
    w.start()
    assert wait_for(qapp, lambda: events["connected"] == [True]), events["errors"]
    yield w
    w.stop()
    w.wait(5000)


class TestWorker:
    def test_connects_and_reports_the_robot_interface(self, qapp, worker):
        assert worker.port == SIM_PORT
        assert worker.bus.deg_limits("joint2") == tuple(PROFILE.preview_ranges["joint2"])
        assert worker.bus.calibration == {}
        assert len(worker.events["scenes"]) == 1 and worker.events["scenes"][0].seed == 4
        assert wait_for(qapp, lambda: worker.events["positions"] and worker.events["telemetry"])
        assert worker.events["positions"][-1]["joint2"] == pytest.approx(HOME_APP["joint2"], abs=0.5)

    def test_goals_move_it_only_with_torque_on(self, qapp, worker):
        worker.request_goal("joint1", 20.0)
        pump(qapp, 0.8)
        assert worker.events["positions"][-1]["joint1"] == pytest.approx(0.0, abs=0.5)
        worker.request_torque(True)
        pump(qapp, 0.2)
        worker.request_speed_percent(100)
        worker.request_goal("joint1", 20.0)
        assert wait_for(qapp, lambda: abs(worker.events["positions"][-1]["joint1"] - 20.0) < 0.5)
        assert worker.last_goals["joint1"] == 20.0

    def test_snapshot_carries_robot_and_objects(self, qapp, worker):
        scene_id, path, qpos = worker.snapshot()
        assert path == worker.scene.xml_path
        assert qpos.shape[0] == 6 + 2 + 7 * len(worker.scene.objects)   # arm, two fingers, one free body each
        assert scene_id == 1

    def test_a_new_scene_keeps_the_pose_and_torque(self, qapp, worker):
        worker.request_torque(True)
        worker.request_speed_percent(100)
        worker.request_goal("joint1", -15.0)
        assert wait_for(qapp, lambda: abs(worker.events["positions"][-1]["joint1"] + 15.0) < 0.5)
        old_path = worker.scene.xml_path
        worker.request_new_scene(seed=99)
        assert wait_for(qapp, lambda: len(worker.events["scenes"]) == 2)
        assert worker.scene.seed == 99 and worker.scene.xml_path != old_path
        pump(qapp, 0.5)
        assert worker.events["positions"][-1]["joint1"] == pytest.approx(-15.0, abs=0.5)
        assert worker.snapshot()[0] == 2

    def test_stop_disconnects(self, qapp, worker):
        worker.stop()
        assert wait_for(qapp, lambda: worker.events["connected"][-1] is False)


# --------------------------------------------------------------------------- through the app
@pytest.fixture
def win(qapp, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    w = mw.MainWindow()
    w.robot_combo.setCurrentIndex(w.robot_combo.findData("rebot_b601_dm"))
    qapp.processEvents()
    yield w
    if w.robot_worker is not None:
        w._on_disconnect()
    w.close()
    pump(qapp, 0.3)
    # Release the window and the models it holds now, not whenever Qt and the GC get round to
    # it: every window here loads the B601-DM, and leaving them alive across the module added
    # ~300 MB per test - enough, on top of the rest of the suite, to run a CI runner out of memory.
    w.deleteLater()
    pump(qapp, 0.1)
    del w
    gc.collect()


def camera_sources(win):
    combo = win.camera_panel.device_combo
    return [combo.itemData(i) for i in range(combo.count())]


class TestAppFlow:
    def test_simulation_is_offered_for_the_b601_only(self, qapp, win):
        assert not win.connection_panel.sim_switch.isHidden()
        win.robot_combo.setCurrentIndex(win.robot_combo.findData("so101"))
        qapp.processEvents()
        assert win.connection_panel.sim_switch.isHidden()

    def test_selecting_simulation_hides_the_port_row(self, qapp, win):
        panel = win.connection_panel
        panel.sim_switch.setChecked(True)
        assert panel.port_combo.isHidden() and panel.calib_edit.isHidden()
        panel.sim_switch.setChecked(False)
        assert not panel.port_combo.isHidden()

    def test_connect_jog_new_scene_disconnect(self, qapp, win):
        panel = win.connection_panel
        panel.sim_switch.setChecked(True)
        panel.connect_btn.click()
        assert wait_for(qapp, lambda: win._follower_connected)
        assert isinstance(win.robot_worker, SimRobotWorker)
        assert "b601_scene_" in win._twin_path           # the twin was pointed at the sim scene
        assert win.joint_deg_ranges["finger_left"] == (0.0, 100.0)
        assert "ground truth" in panel.scene_label.text()
        assert not panel.new_scene_btn.isHidden()
        assert SIM_CAMERA_SOURCE in camera_sources(win)

        panel.torque_on_btn.click()
        pump(qapp, 0.3)
        start = win.current_positions["joint1"]
        win._on_jog_pressed("joint", "joint1", 1)
        pump(qapp, 1.0)
        win._on_jog_released("joint", "joint1", 1)
        assert wait_for(qapp, lambda: win.current_positions["joint1"] > start + 5.0)

        old_scene = win._twin_path
        panel.new_scene_btn.click()
        assert wait_for(qapp, lambda: win._twin_path != old_scene)
        assert win._follower_connected

        panel.connect_btn.click()   # Disconnect
        assert wait_for(qapp, lambda: win.robot_worker is None)
        assert SIM_CAMERA_SOURCE not in camera_sources(win)
        assert "b601_scene_" not in win._twin_path        # back on the robot's own model
        assert panel.new_scene_btn.isHidden()

    def test_scene_files_are_not_remembered_as_the_profiles_model(self, qapp, win):
        win.connection_panel.sim_switch.setChecked(True)
        win.connection_panel.connect_btn.click()
        assert wait_for(qapp, lambda: win._follower_connected)
        remembered = win._load_settings().get("mjcf_path_by_profile", {}).get("rebot_b601_dm", "")
        assert "b601_scene_" not in remembered

    def test_measure_from_camera_against_the_scene(self, qapp, win):
        measure = win.gripper_gauge_panel.camera_measure
        assert not measure.measure_btn.isEnabled()            # no depth camera without the simulation
        win.connection_panel.sim_switch.setChecked(True)
        win.connection_panel.connect_btn.click()
        assert wait_for(qapp, lambda: win._follower_connected and measure.measure_btn.isEnabled())
        assert wait_for(qapp, lambda: win.robot_worker.snapshot() is not None)
        measure.measure_btn.click()
        rows = measure.table.rowCount()
        assert rows == len(win._sim_info.objects)
        for row in range(rows):
            error_mm = float(measure.table.item(row, 5).text().split()[0])
            assert error_mm < 3.0
        assert measure.image_label.pixmap() is not None and not measure.image_label.pixmap().isNull()
        win.connection_panel.connect_btn.click()              # Disconnect
        assert wait_for(qapp, lambda: win.robot_worker is None)
        assert not measure.measure_btn.isEnabled()

    def test_the_sim_camera_refuses_without_a_simulation(self, qapp, win):
        win._on_camera_start(SIM_CAMERA_SOURCE, 0)
        assert win.camera_worker is None
        assert "simulation" in win.camera_panel.view.text().lower()

    def test_switching_robot_disconnects_the_simulation(self, qapp, win):
        win.connection_panel.sim_switch.setChecked(True)
        win.connection_panel.connect_btn.click()
        assert wait_for(qapp, lambda: win._follower_connected)
        win.robot_combo.setCurrentIndex(win.robot_combo.findData("so101"))
        assert wait_for(qapp, lambda: win.robot_worker is None)
        assert SIM_CAMERA_SOURCE not in camera_sources(win)


# --------------------------------------------------------------------------- window lifecycle
def test_a_closed_window_is_freed_after_a_simulation_session(qapp, tmp_path, monkeypatch):
    """Lambdas capturing self, held by a worker's (C++) connection, used to keep every closed
    window alive with its models (~90 MB each for the B601-DM) - enough over the suite to run a
    CI runner out of memory."""
    import weakref

    from PySide6.QtCore import QCoreApplication, QEvent

    monkeypatch.chdir(tmp_path)
    w = mw.MainWindow()
    w.robot_combo.setCurrentIndex(w.robot_combo.findData("rebot_b601_dm"))
    w.connection_panel.sim_switch.setChecked(True)
    w.connection_panel.connect_btn.click()
    assert wait_for(qapp, lambda win=w: win._follower_connected)
    w._on_disconnect()
    pump(qapp, 0.5)
    w.close()
    pump(qapp, 0.3)
    ref = weakref.ref(w)
    w.deleteLater()
    QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    del w
    gc.collect()
    assert ref() is None


def test_the_twin_loads_again_after_a_failed_load(qapp, tmp_path, monkeypatch):
    """A worker whose model failed to load has already finished; waiting for its `finished`
    before starting the next one meant the next twin never started."""
    monkeypatch.chdir(tmp_path)
    w = mw.MainWindow()
    try:
        w._on_twin_load(str(tmp_path / "missing.xml"), remember=False)
        first = w.twin_worker
        assert wait_for(qapp, lambda: first.isFinished())
        w._on_twin_load(str(tmp_path / "also_missing.xml"), remember=False)
        assert w.twin_worker is not None and w.twin_worker is not first
    finally:
        w.close()
        pump(qapp, 0.3)
