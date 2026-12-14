"""
Scripted motions for the simulated B601-DM: move the gripper to a pose, move straight up or
down, open and close, and close gently on an object with the gripper gauge to read its width.

These drive core/sim_robot.SimRobot directly and advance the physics themselves (no Qt, no
threads), so a whole pick-and-measure runs as fast as the CPU allows - which is what makes
them usable for tests, for evaluating the measurement against ground truth, and (next) as the
scripted expert that generates training episodes.

The gauge here is the app's own core/gripper_gauge.GripperGauge, unchanged: the simulated
gripper's position actuator already behaves like the real gripper in MIT mode (force =
kp x how far the setpoint leads the jaw), so the gauge's force cap means the same thing.
In the simulator's units the gripper value is millimetres of jaw closure (0 = open at 100 mm),
so a gauge "degree" is a millimetre.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .gripper_gauge import DONE, GaugeCalibration, GaugeParams, GaugeResult, GripperGauge
from .kinematics import KinematicChain, TcpSpec
from .sim_robot import READY_APP, SimRobot, jaw_gap_mm
from .sim_scene import GRASP_SITE, PAD_HALF, SceneObject

GRIPPER = "finger_left"
GAUGE_TICK_S = 0.05                      # 20 Hz, the rate the app's gauge runs at
GRIPPER_OPEN, GRIPPER_CLOSED = 0.0, 100.0
CLEARANCE_M = 0.06                       # how far above an object's top an approach starts


def top_down_rotation(jaw_axis_rad: float) -> np.ndarray:
    """Tool axes for a grasp from straight above: approach along -z, jaws closing along the
    horizontal direction `jaw_axis_rad` (from world +x)."""
    x = np.array([0.0, 0.0, -1.0])
    y = np.array([math.cos(jaw_axis_rad), math.sin(jaw_axis_rad), 0.0])
    return np.column_stack([x, y, np.cross(x, y)])


def grasp_height(object_height_m: float) -> float:
    """Where the pad centres go: the object's mid-height, but never so low that the pads
    (which pass through the table in the simulator) would reach below its top."""
    return max(object_height_m / 2.0, PAD_HALF[2] + 0.004)


def sim_gauge_params(**overrides) -> GaugeParams:
    """The app's default gauge settings, in the simulator's millimetre units."""
    base = {"close_sign": 1, "limit_deg": GRIPPER_CLOSED}
    base.update(overrides)
    return GaugeParams(**base)


class MotionError(RuntimeError):
    pass


@dataclass
class GaugeReading:
    result: GaugeResult | None
    message: str
    jaw_gap_mm: float          # the pad gap the physics shows while held (for comparison only)


class SimArm:
    def __init__(self, robot: SimRobot, physics_xml_path: str):
        self.robot = robot
        self.arm = robot.profile.arm_joints
        self.chain = KinematicChain(physics_xml_path, self.arm, TcpSpec(site=GRASP_SITE))
        self._ready_q = np.radians([READY_APP[n] for n in self.arm])

    # ---------------------------------------------------------------- basics
    def arm_q(self) -> np.ndarray:
        positions = self.robot.positions()
        return np.radians([positions[n] for n in self.arm])

    def settle(self, seconds: float) -> None:
        self.robot.step(seconds)

    def wait_until_at_goal(self, timeout_s: float, tolerance: float = 0.3) -> bool:
        elapsed = 0.0
        while elapsed < timeout_s:
            if self.robot.at_goal(tolerance):
                return True
            self.robot.step(0.05)
            elapsed += 0.05
        return self.robot.at_goal(tolerance)

    def go_ready(self, timeout_s: float = 8.0) -> None:
        self.robot.set_goals({n: READY_APP[n] for n in self.arm})
        self.wait_until_at_goal(timeout_s)

    def set_gripper(self, value: float, seconds: float = 1.0) -> None:
        self.robot.set_goal(GRIPPER, value)
        self.robot.step(seconds)

    # ---------------------------------------------------------------- Cartesian
    def move_to(self, position, rotation, timeout_s: float = 4.0) -> None:
        result = self.chain.solve_pose(position, rotation, q0=self.arm_q(), iterations=400, seeds=(self._ready_q,))
        if not result.success:
            raise MotionError(f"no IK solution for {np.round(position, 3).tolist()}")
        self.robot.set_goals({n: math.degrees(v) for n, v in zip(self.arm, result.q, strict=True)})
        self.wait_until_at_goal(timeout_s)
        self.robot.step(0.2)

    def move_vertical(self, x: float, y: float, z_from: float, z_to: float, rotation, steps: int = 5) -> None:
        """Straight up or down in small IK steps, so the gripper does not swing into what it is
        descending onto (a single joint-space move between the end poses would)."""
        for z in np.linspace(z_from, z_to, steps + 1)[1:]:
            self.move_to([x, y, z], rotation, timeout_s=1.5)

    # ---------------------------------------------------------------- the gauge
    def run_gauge(self, params: GaugeParams | None = None, timeout_s: float = 60.0) -> GaugeReading:
        """Close gently from where the jaw is now and read where it stops, `params.repeats`
        times - GripperGauge driven at its real 20 Hz rate against the physics."""
        gauge = GripperGauge(params or sim_gauge_params())
        now = self.robot.time
        goal = gauge.start(now, self.robot.positions()[GRIPPER])
        self.robot.set_goal(GRIPPER, goal)
        held_gap = jaw_gap_mm(self.robot)
        end = now + timeout_s
        while not gauge.finished and self.robot.time < end:
            self.robot.step(GAUGE_TICK_S)
            goal = gauge.update(self.robot.time, self.robot.positions()[GRIPPER])
            if goal is not None:
                self.robot.set_goal(GRIPPER, goal)
            if gauge.state == "settling":
                held_gap = jaw_gap_mm(self.robot)
        if not gauge.finished:
            return GaugeReading(None, "timed out", held_gap)
        return GaugeReading(gauge.result if gauge.state == DONE else None, gauge.message, held_gap)

    def gauge_object(self, obj: SceneObject, params: GaugeParams | None = None) -> GaugeReading:
        """Open, come down around `obj` from above with the jaws across its short side, gauge
        its width, and lift clear again (open). The object stays where it is."""
        height = obj.height_mm / 1000.0
        rotation = top_down_rotation(math.radians(obj.yaw_deg + 90.0))
        z_low, z_high = grasp_height(height), height + CLEARANCE_M
        self.set_gripper(GRIPPER_OPEN, 0.8)
        self.move_to([obj.x, obj.y, z_high], rotation)
        self.move_vertical(obj.x, obj.y, z_high, z_low, rotation)
        reading = self.run_gauge(params)
        self.set_gripper(GRIPPER_OPEN, 0.8)
        self.move_vertical(obj.x, obj.y, z_low, z_high, rotation)
        return reading


def calibrate_gauge(arm: SimArm, blocks: list[SceneObject], params: GaugeParams | None = None) -> GaugeCalibration:
    """Gauge each reference block of known width and fit width = a + b x angle - the same
    calibration the app does with real gauge blocks between the jaws."""
    calibration = GaugeCalibration(close_sign=1)
    for block in blocks:
        reading = arm.gauge_object(block, params)
        if reading.result is None:
            raise MotionError(f"calibration block {block.name} ({block.width_mm} mm) could not be gauged: {reading.message}")
        calibration.set_point(reading.result.mean, block.width_mm)
    return calibration
