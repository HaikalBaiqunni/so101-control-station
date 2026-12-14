"""Tests for core/sim_skills.py: scripted top-down motions and the app's gripper gauge run
against the simulated B601-DM - calibrated on reference blocks, then checked on random
objects of known width."""
from __future__ import annotations

import math

import numpy as np
import pytest

from core.gripper_gauge import describe_measurement
from core.robot_profiles import PROFILES
from core.sim_robot import SimRobot
from core.sim_scene import build_scene, reference_blocks
from core.sim_skills import (
    SimArm,
    calibrate_gauge,
    grasp_height,
    sim_gauge_params,
    top_down_rotation,
)

PROFILE = PROFILES["rebot_b601_dm"]


def make_arm(tmp_path, **scene_kwargs) -> tuple[SimArm, object]:
    model, info = build_scene(out_dir=str(tmp_path), **scene_kwargs)
    robot = SimRobot(model, PROFILE)
    robot.set_torque(True)
    robot.set_speed_percent(80)
    arm = SimArm(robot, info.physics_xml_path)
    arm.go_ready()
    return arm, info


def test_top_down_rotation_is_a_rotation_pointing_down():
    r = top_down_rotation(math.radians(30))
    assert r @ r.T == pytest.approx(np.eye(3), abs=1e-12)
    assert np.linalg.det(r) == pytest.approx(1.0)
    assert r[:, 0] == pytest.approx([0, 0, -1])


def test_grasp_height_never_reaches_below_a_short_object():
    assert grasp_height(0.06) == pytest.approx(0.03)
    assert grasp_height(0.01) > 0.01


def test_reference_blocks_have_the_asked_widths():
    blocks = reference_blocks((20.0, 40.0))
    assert [b.width_mm for b in blocks] == [20.0, 40.0]
    assert all(b.length_mm > b.width_mm for b in blocks)
    with pytest.raises(ValueError):
        reference_blocks(tuple(range(10, 80, 10)))


def test_gauge_on_empty_jaws_hits_the_end_of_travel(tmp_path):
    arm, _ = make_arm(tmp_path, seed=3, object_count=0)
    arm.set_gripper(0.0)
    reading = arm.run_gauge(sim_gauge_params(repeats=1))
    assert reading.result is not None, reading.message
    assert reading.result.mean > 99 and reading.jaw_gap_mm < 1.0      # closed on nothing


@pytest.fixture(scope="module")
def calibration(tmp_path_factory):
    arm, info = make_arm(tmp_path_factory.mktemp("blocks"), seed=0, objects=reference_blocks())
    return calibrate_gauge(arm, info.objects)


def test_calibration_is_a_straight_line(calibration):
    slope, intercept = calibration.fit()
    assert calibration.direction_ok()
    assert slope == pytest.approx(-1.0, abs=0.05)          # 1 gripper unit = 1 mm of closure
    assert intercept == pytest.approx(100.0, abs=1.5)       # 100 mm fully open
    assert calibration.max_residual_mm() < 0.3


def test_gauge_measures_random_objects_to_half_a_millimetre(tmp_path, calibration):
    arm, info = make_arm(tmp_path, seed=100)
    for obj in info.objects:
        reading = arm.gauge_object(obj)
        assert reading.result is not None, reading.message
        width, _, warnings = describe_measurement(calibration, reading.result)
        assert width == pytest.approx(obj.width_mm, abs=0.5), obj
        assert not any("references" in w for w in warnings)
        pos, _ = arm.robot.body_pose(obj.name)
        assert np.hypot(pos[0] - obj.x, pos[1] - obj.y) < 0.01      # left where it was
