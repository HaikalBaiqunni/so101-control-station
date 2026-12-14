"""Tests for core/sim_robot.py - the simulated arm, spoken to in the app's own units.

The last class is the one that matters most: a scripted top-down grasp that must lift
every object of a few random scenes, which is what says the scene is usable for a
pick-and-place demo at all. Physics only - nothing renders.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from core.damiao_bus import speed_percent_to_vel_limit
from core.kinematics import KinematicChain, TcpSpec
from core.robot_profiles import PROFILES
from core.sim_robot import HOME_APP, READY_APP, SimRobot, jaw_gap_mm
from core.sim_scene import GRASP_SITE, PAD_HALF, build_scene

PROFILE = PROFILES["rebot_b601_dm"]
ARM = PROFILE.arm_joints


@pytest.fixture
def scene(tmp_path):
    return build_scene(seed=7, out_dir=str(tmp_path))


@pytest.fixture
def robot(scene):
    return SimRobot(scene[0], PROFILE)


class TestUnits:
    def test_starts_at_home_reported_in_app_units(self, robot):
        positions = robot.positions()
        for name, value in HOME_APP.items():
            assert positions[name] == pytest.approx(value, abs=1e-6)

    def test_ranges_are_the_profiles(self, robot):
        assert robot.app_ranges == {n: tuple(PROFILE.preview_ranges[n]) for n in PROFILE.joint_order}

    def test_arm_joints_map_one_to_one_onto_model_radians(self, robot):
        joint = robot.joints["joint2"]
        assert joint.to_model(-90.0) == pytest.approx(math.radians(-90.0), abs=1e-3)
        assert joint.to_app(joint.to_model(-33.3)) == pytest.approx(-33.3)

    def test_gripper_zero_is_open_and_hundred_is_closed(self, robot):
        # The same direction the twin draws the real arm's gripper in (twin_gripper_fraction_inverted).
        robot.reset({**HOME_APP, "finger_left": 0.0})
        assert jaw_gap_mm(robot) == pytest.approx(100.0)
        robot.reset({**HOME_APP, "finger_left": 100.0})
        assert jaw_gap_mm(robot) == pytest.approx(0.0, abs=1e-6)
        robot.reset({**HOME_APP, "finger_left": 25.0})
        assert jaw_gap_mm(robot) == pytest.approx(75.0)

    def test_telemetry_has_the_damiao_keys(self, robot):
        sample = robot.telemetry()
        assert set(sample) == set(PROFILE.joint_order)
        assert set(sample["joint1"]) == {"position", "velocity", "load"}


class TestMotion:
    def test_torque_off_is_limp_and_ignores_goals(self, robot):
        robot.set_goal("joint1", 40.0)
        robot.step(1.0)
        assert robot.positions()["joint1"] == pytest.approx(0.0, abs=0.5)

    def test_it_holds_its_pose_against_gravity(self, robot):
        robot.set_torque(True)
        robot.step(2.0)
        for name in ARM:
            assert robot.positions()[name] == pytest.approx(HOME_APP[name], abs=0.3)

    def test_torque_on_holds_where_it_is_not_at_a_stale_goal(self, robot):
        robot.set_goal("joint1", 50.0)       # sent while limp: must not be acted on later
        robot.set_torque(True)
        robot.step(1.0)
        assert robot.positions()["joint1"] == pytest.approx(0.0, abs=0.5)

    def test_a_goal_is_reached(self, robot):
        robot.set_torque(True)
        robot.set_goal("joint1", 30.0)
        robot.step(3.0)
        assert robot.positions()["joint1"] == pytest.approx(30.0, abs=0.5)
        assert robot.at_goal(0.5)

    def test_speed_caps_how_fast_it_gets_there(self, robot):
        robot.set_torque(True)
        robot.set_speed_percent(30)
        rate = math.degrees(speed_percent_to_vel_limit(30))
        robot.set_goal("joint1", 60.0)
        robot.step(0.5)
        moved = robot.positions()["joint1"]
        assert moved <= rate * 0.5 + 1.0          # no faster than the cap (+ a little lag slack)
        assert moved >= 0.5 * rate * 0.5          # but genuinely moving at about that rate

    def test_goals_are_clamped_to_the_range(self, robot):
        robot.set_torque(True)
        robot.set_speed_percent(100)
        robot.set_goal("joint5", 500.0)
        robot.step(3.5)
        assert robot.positions()["joint5"] == pytest.approx(90.0, abs=0.6)

    def test_a_narrowed_range_clamps_goals(self, robot):
        robot.set_torque(True)
        robot.set_range("finger_left", 0.0, 40.0)
        robot.set_goal("finger_left", 100.0)
        robot.step(1.5)
        assert robot.positions()["finger_left"] == pytest.approx(40.0, abs=1.0)


def _down(theta: float) -> np.ndarray:
    """Tool axes for a top-down grasp: approach straight down, jaws closing along theta."""
    x = np.array([0.0, 0.0, -1.0])
    y = np.array([math.cos(theta), math.sin(theta), 0.0])
    return np.column_stack([x, y, np.cross(x, y)])


class _Picker:
    def __init__(self, robot: SimRobot, xml_path: str):
        self.robot = robot
        self.chain = KinematicChain(xml_path, ARM, TcpSpec(site=GRASP_SITE))

    def arm_q(self) -> np.ndarray:
        positions = self.robot.positions()
        return np.radians([positions[n] for n in ARM])

    def move(self, pos, rot, timeout_s: float = 3.0) -> None:
        ready = np.radians([READY_APP[n] for n in ARM])
        result = self.chain.solve_pose(pos, rot, q0=self.arm_q(), iterations=400, seeds=(ready,))
        assert result.success, f"no IK solution for {pos}"
        self.robot.set_goals({n: math.degrees(v) for n, v in zip(ARM, result.q, strict=True)})
        elapsed = 0.0
        while elapsed < timeout_s and not self.robot.at_goal(0.3):
            self.robot.step(0.05)
            elapsed += 0.05
        self.robot.step(0.2)

    def line(self, x, y, z_from, z_to, rot, steps: int = 5) -> None:
        for z in np.linspace(z_from, z_to, steps + 1)[1:]:
            self.move([x, y, z], rot, timeout_s=1.5)


class TestPickAndLift:
    @pytest.mark.parametrize("seed", [7, 21, 3])
    def test_every_object_can_be_grasped_and_lifted(self, tmp_path, seed):
        model, info = build_scene(seed=seed, out_dir=str(tmp_path))
        robot = SimRobot(model, PROFILE)
        robot.set_torque(True)
        robot.set_speed_percent(60)
        picker = _Picker(robot, info.physics_xml_path)
        for obj in info.objects:
            robot.reset(robot.positions())               # every object starts from where the scene put it
            rot = _down(math.radians(obj.yaw_deg + 90.0))  # close across the short side W
            height = obj.height_mm / 1000.0
            z_grasp = max(height / 2.0, PAD_HALF[2] + 0.004)   # the pads stay clear of the table
            robot.set_goals(READY_APP)                     # home -> ready (above the table, open)
            robot.step(6.0)
            picker.move([obj.x, obj.y, height + 0.06], rot)
            picker.line(obj.x, obj.y, height + 0.06, z_grasp, rot)
            robot.set_goal("finger_left", 100.0)
            robot.step(1.2)
            gap = jaw_gap_mm(robot)
            z_before = robot.body_pose(obj.name)[0][2]
            picker.line(obj.x, obj.y, z_grasp, 0.15, rot)
            robot.step(0.5)
            lifted_mm = 1000.0 * (robot.body_pose(obj.name)[0][2] - z_before)
            assert lifted_mm > 100.0, f"{obj.name} ({obj.shape} W={obj.width_mm} mm) was not lifted"
            # Held between the pads, not pinched by a corner: the jaw stopped close to W.
            # (A few mm under W, because MuJoCo contacts are soft and the gripper squeezes.)
            assert obj.width_mm - 5.0 < gap < obj.width_mm + 0.5, f"{obj.name}: gap {gap:.1f} vs W {obj.width_mm}"
            picker.line(obj.x, obj.y, 0.15, z_grasp + 0.002, rot)
            robot.set_goal("finger_left", 0.0)
            robot.step(1.0)
