"""
The scripted expert for the measure-and-sort task in the simulator: the demonstrations an
ACT / VLA policy is trained on.

One episode, one object, one instruction - e.g. "Measure the width of the red box and sort it:
under 40 mm into the blue bin, otherwise into the orange bin." The expert does what a careful
operator would, the way a metrology cell works:

1. LOOK   - the overhead depth camera finds the object and a rough size (core/measure.py).
2. REACH  - gripper above the object, jaws across its width, opened to the rough width + 15 mm.
3. GAUGE  - straight down, then the app's own GripperGauge closes gently until the jaws stop:
            the precise width (core/gripper_gauge.py, as on the real arm).
4. GRIP   - squeeze, lift clear of the bin walls.
5. SORT   - carry to the bin the MEASURED width calls for (not the true one: a wrong
            measurement makes a wrong sort, and the labels record both), lower, release.
6. HOME   - back to the camera-clear pose.

Every control tick (`fps`, 30 by default) the commanded joint goals are the action and the
measured joint angles the state - what the app's Recorder stores - so episodes go straight
into core/recorder.py's format and on to LeRobot with tools/export_lerobot.py. The gripper's
reading while it holds the object IS the width, so a policy sees the measurement in its own
state - the hook for a "metrology VLA".

Motions are smooth (minimum-jerk) so a policy has something learnable to imitate: joint-space
for the long moves, straight Cartesian lines (IK every tick) near objects and bins.

Rendering is optional (`EpisodeCameras`, needs OpenGL): without it the episode still runs and
records state, action and labels - which is how the tests run on a headless CI runner.
"""
from __future__ import annotations

import colorsys
import math
from collections.abc import Callable
from dataclasses import asdict, dataclass, field

import mujoco
import numpy as np

from .gl_lock import GL_LOCK
from .gripper_gauge import GaugeCalibration, GripperGauge
from .measure import MeasureSettings, measure_objects
from .sim_camera import render_depth
from .sim_robot import HOME_APP, SimRobot
from .sim_scene import (
    BIN_CENTERS,
    BIN_INNER_M,
    BIN_WALL_H_M,
    CAMERA_NAME,
    CAMERA_SIZE,
    OBJECT_GROUP,
    WRIST_CAMERA_NAME,
    SceneInfo,
    SceneObject,
)
from .sim_skills import GRIPPER, MotionError, SimArm, grasp_height, sim_gauge_params, top_down_rotation

DEFAULT_FPS = 30
SIZE_THRESHOLD_MM = 40.0
BIN_NAMES = ("blue", "orange")          # BIN_CENTERS[0] is the blue bin (+y), [1] the orange one (-y)
PREOPEN_MARGIN_MM = 15.0                # the jaws open this much wider than the camera's width
SQUEEZE_MM = 10.0                       # how far past the gauge's contact the grip is commanded
APPROACH_CLEARANCE_M = 0.06             # above the object's top before going straight down
CARRY_CLEARANCE_M = 0.04                # object bottom above the bin walls while carrying
PLACE_DROP_M = 0.015                    # object bottom above the bin floor when released
JOINT_PEAK_SPEED_RAD_S = 1.0
LINEAR_PEAK_SPEED_M_S = 0.15
GAUGE_SPEED_MM_S = 20.0
DEPTH_GROUPS = (1, 1, 1, 0, 1, 0)

# hue (degrees) upper bounds -> colour name, for the instruction
_HUE_NAMES = ((15, "red"), (40, "orange"), (70, "yellow"), (160, "green"), (200, "cyan"),
              (255, "blue"), (290, "purple"), (345, "pink"), (361, "red"))


def color_name(rgba) -> str:
    hue, _, _ = colorsys.rgb_to_hsv(*rgba[:3])
    degrees = hue * 360.0
    return next(name for limit, name in _HUE_NAMES if degrees < limit)


def describe(obj: SceneObject) -> str:
    return f"{color_name(obj.rgba)} {obj.shape}"


def instruction(obj: SceneObject, threshold_mm: float = SIZE_THRESHOLD_MM) -> str:
    return (f"Measure the width of the {describe(obj)} and sort it: under {threshold_mm:.0f} mm into the "
            f"{BIN_NAMES[0]} bin, otherwise into the {BIN_NAMES[1]} bin.")


def pickable_targets(info: SceneInfo) -> list[SceneObject]:
    """Objects an instruction can name without ambiguity (no other object of the same colour and shape)."""
    names = [describe(o) for o in info.objects]
    return [o for o, n in zip(info.objects, names, strict=True) if names.count(n) == 1]


def min_jerk(s: np.ndarray | float) -> np.ndarray | float:
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


@dataclass
class EpisodeResult:
    success: bool
    message: str
    instruction: str
    target: str
    true_size_mm: tuple[float, float, float]
    camera_size_mm: tuple[float, float, float] | None = None
    gauge_angle: float | None = None
    gauge_width_mm: float | None = None
    bin_chosen: str | None = None
    bin_correct: str | None = None
    placed_in: str | None = None
    frames: int = 0
    phases: list[tuple[str, int]] = field(default_factory=list)   # (phase, first frame)

    def labels(self) -> dict:
        return asdict(self)


class EpisodeCameras:
    """RGB from the scene's top and wrist cameras for recording. Needs an OpenGL context (it
    renders the full model with its visual meshes); call close() when done."""

    def __init__(self, xml_path: str, size: tuple[int, int] = (320, 240),
                 cameras: tuple[str, ...] = (CAMERA_NAME, WRIST_CAMERA_NAME)):
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.cameras = cameras
        with GL_LOCK:
            self.renderer = mujoco.Renderer(self.model, height=size[1], width=size[0])
        self.option = mujoco.MjvOption()
        self.option.geomgroup[3] = 0                # the robot's coarse collision hulls
        self.option.geomgroup[OBJECT_GROUP] = 1

    def render(self, qpos: np.ndarray) -> dict[str, np.ndarray]:
        self.data.qpos[:] = qpos
        mujoco.mj_forward(self.model, self.data)
        frames = {}
        with GL_LOCK:
            for camera in self.cameras:
                self.renderer.update_scene(self.data, camera=camera, scene_option=self.option)
                frames[camera] = self.renderer.render().copy()
        return frames

    def close(self) -> None:
        with GL_LOCK:
            self.renderer.close()


Tick = Callable[[dict[str, float], dict[str, float]], None]    # (state, action) after each control step


class MeasureSortExpert:
    def __init__(self, robot: SimRobot, info: SceneInfo, calibration: GaugeCalibration | None = None,
                 threshold_mm: float = SIZE_THRESHOLD_MM, fps: int = DEFAULT_FPS):
        self.robot = robot
        self.info = info
        self.arm = SimArm(robot, info.physics_xml_path)
        self.calibration = calibration
        self.threshold_mm = threshold_mm
        self.fps = fps
        self.dt = 1.0 / fps
        self.joints = list(robot.profile.arm_joints)
        self._goal = dict(robot.goals())
        self._tick: Tick | None = None
        self._frames = 0
        self._phases: list[tuple[str, int]] = []
        robot.set_torque(True)
        robot.set_speed_percent(100)

    # ---------------------------------------------------------------- control loop
    def _step(self) -> None:
        self.robot.set_goals(self._goal)
        self.robot.step(self.dt)
        self._frames += 1
        if self._tick is not None:
            self._tick(self.robot.positions(), dict(self._goal))

    def _phase(self, name: str) -> None:
        self._phases.append((name, self._frames))

    def _arm_goal_q(self) -> np.ndarray:
        return np.radians([self._goal[n] for n in self.joints])

    def _set_arm_q(self, q: np.ndarray) -> None:
        for name, value in zip(self.joints, q, strict=True):
            self._goal[name] = math.degrees(float(value))

    def hold(self, seconds: float) -> None:
        for _ in range(max(1, round(seconds / self.dt))):
            self._step()

    def joint_move(self, q_target: np.ndarray, gripper: float | None = None) -> None:
        q0 = self._arm_goal_q()
        g0 = self._goal[GRIPPER]
        span = float(np.max(np.abs(q_target - q0)))
        duration = max(0.8, 1.875 * span / JOINT_PEAK_SPEED_RAD_S)
        steps = max(1, round(duration / self.dt))
        for i in range(1, steps + 1):
            s = min_jerk(i / steps)
            self._set_arm_q(q0 + s * (q_target - q0))
            if gripper is not None:
                self._goal[GRIPPER] = g0 + s * (gripper - g0)
            self._step()

    def solve(self, position, rotation, q0: np.ndarray, iterations: int = 400) -> np.ndarray:
        result = self.arm.chain.solve_pose(position, rotation, q0=q0, iterations=iterations,
                                           seeds=(self.arm._ready_q,))
        if not result.success:
            raise MotionError(f"no IK solution for {np.round(position, 3).tolist()}")
        return result.q

    def linear_move(self, start, end, rotation, gripper: float | None = None) -> None:
        """A straight line of the grasp point from `start` to `end` (world, m), IK every tick."""
        start, end = np.asarray(start, float), np.asarray(end, float)
        g0 = self._goal[GRIPPER]
        duration = max(0.6, 1.875 * float(np.linalg.norm(end - start)) / LINEAR_PEAK_SPEED_M_S)
        steps = max(1, round(duration / self.dt))
        q = self._arm_goal_q()
        for i in range(1, steps + 1):
            s = min_jerk(i / steps)
            point = start + s * (end - start)
            try:
                q = self.solve(point, rotation, q, iterations=100)
            except MotionError:      # a harder step: the full solver, from the last pose and the seeds
                q = self.solve(point, rotation, q)
            self._set_arm_q(q)
            if gripper is not None:
                self._goal[GRIPPER] = g0 + s * (gripper - g0)
            self._step()

    # ---------------------------------------------------------------- perception
    def look(self, target: SceneObject):
        """Find `target` with the overhead depth camera: (centre xy, jaw angle, measured object)."""
        frame = render_depth(self.robot.model, self.robot.data, CAMERA_NAME, *CAMERA_SIZE, DEPTH_GROUPS)
        found, _ = measure_objects(frame.depth, frame.intrinsics, MeasureSettings())
        truth = np.array([*self.robot.body_pose(target.name)[0][:2], 0.0])
        best, best_d = None, 0.03
        for obj in found:
            world = frame.optical_to_world(obj.center)
            d = float(np.hypot(*(world[:2] - truth[:2])))
            if d < best_d:
                best, best_d = (obj, world), d
        if best is None:
            raise MotionError(f"the camera did not find the {describe(target)}")
        obj, world = best
        long_world = frame.cam_rot @ obj.long_axis
        jaw = math.atan2(long_world[1], long_world[0]) + math.pi / 2     # close across the width
        jaw = (jaw + math.pi / 2) % math.pi - math.pi / 2                 # the jaw is symmetric
        return world[:2], jaw, obj

    # ---------------------------------------------------------------- gauge
    def gauge(self) -> float:
        """Close gently until the jaws stop on the object; returns the gauge reading (gripper units)."""
        gauge = GripperGauge(sim_gauge_params(repeats=1, speed_deg_s=GAUGE_SPEED_MM_S))
        self._goal[GRIPPER] = gauge.start(self.robot.time, self.robot.positions()[GRIPPER])
        deadline = self.robot.time + 20.0
        while not gauge.angles:
            self._step()
            if gauge.finished or self.robot.time > deadline:
                raise MotionError(f"the gauge did not get a reading: {gauge.message or 'timed out'}")
            goal = gauge.update(self.robot.time, self.robot.positions()[GRIPPER])
            if goal is not None:
                self._goal[GRIPPER] = goal
        return float(gauge.angles[-1])

    def width_from_gauge(self, reading: float) -> float:
        if self.calibration is not None and self.calibration.usable:
            return float(self.calibration.width_mm(reading))
        return 100.0 - reading          # the simulator's nominal scale: 1 unit = 1 mm of closure

    # ---------------------------------------------------------------- the episode
    def run(self, target: SceneObject, on_tick: Tick | None = None) -> EpisodeResult:
        self._tick, self._frames, self._phases = on_tick, 0, []
        result = EpisodeResult(False, "", instruction(target, self.threshold_mm), target.name,
                               (target.length_mm, target.width_mm, target.height_mm))
        result.bin_correct = BIN_NAMES[0] if target.width_mm < self.threshold_mm else BIN_NAMES[1]
        try:
            self._run(target, result)
            result.success = result.placed_in == result.bin_chosen
            result.message = "placed" if result.success else f"ended up in: {result.placed_in or 'no bin'}"
        except MotionError as exc:
            result.message = str(exc)
        result.frames, result.phases = self._frames, list(self._phases)
        self._tick = None
        return result

    def _run(self, target: SceneObject, result: EpisodeResult) -> None:
        self._phase("look")
        self.hold(0.3)                                   # a still first frame or two
        (x, y), jaw, seen = self.look(target)
        result.camera_size_mm = (round(seen.length_mm, 2), round(seen.width_mm, 2), round(seen.height_mm, 2))
        height = seen.height_mm / 1000.0
        z_grasp = grasp_height(height)
        above = np.array([x, y, height + APPROACH_CLEARANCE_M])
        # The jaws are symmetric: jaw and jaw + 180 deg grip the same. Take the one that leaves
        # the wrist roll (joint 6) furthest from its +-180 deg stops, or a later straight move can
        # run into one.
        options = []
        for angle in (jaw, jaw + math.pi):
            try:
                q = self.solve(above, top_down_rotation(angle), self._arm_goal_q())
            except MotionError:
                continue
            options.append((abs(float(q[-1])), angle, q))
        if not options:
            raise MotionError(f"cannot reach above the {describe(target)}")
        _, jaw, q_above = min(options, key=lambda o: o[0])
        rotation = top_down_rotation(jaw)
        grasp = np.array([x, y, z_grasp])
        preopen = max(0.0, 100.0 - min(100.0, seen.width_mm + PREOPEN_MARGIN_MM))

        self._phase("reach")
        self.joint_move(q_above, gripper=preopen)
        self.linear_move(above, grasp, rotation)
        self.hold(0.2)

        self._phase("gauge")
        reading = self.gauge()
        result.gauge_angle = round(reading, 3)
        width = self.width_from_gauge(reading)
        result.gauge_width_mm = round(width, 3)
        chosen = 0 if width < self.threshold_mm else 1
        result.bin_chosen = BIN_NAMES[chosen]

        self._phase("grip")
        squeeze = min(100.0, reading + SQUEEZE_MM)
        steps = max(1, round(0.3 / self.dt))
        start = self._goal[GRIPPER]
        for i in range(1, steps + 1):
            self._goal[GRIPPER] = start + (squeeze - start) * i / steps
            self._step()
        self.hold(0.2)
        carry_z = z_grasp + BIN_WALL_H_M + CARRY_CLEARANCE_M
        lifted = np.array([x, y, carry_z])
        self.linear_move(grasp, lifted, rotation)

        self._phase("sort")
        bx, by = BIN_CENTERS[chosen]
        over_bin = np.array([bx, by, carry_z])
        self.linear_move(lifted, over_bin, rotation)
        place = np.array([bx, by, z_grasp + PLACE_DROP_M])
        self.linear_move(over_bin, place, rotation)
        self._phase("release")
        self.linear_move(place, place, rotation, gripper=max(0.0, reading - PREOPEN_MARGIN_MM))
        self.hold(0.3)
        self.linear_move(place, over_bin, rotation)

        self._phase("home")
        self.joint_move(np.radians([HOME_APP[n] for n in self.joints]), gripper=0.0)
        self.hold(0.5)
        result.placed_in = self.bin_of(target.name)

    def bin_of(self, name: str) -> str | None:
        """Which bin the object is resting in now, if any."""
        pos, _ = self.robot.body_pose(name)
        for (cx, cy), bin_name in zip(BIN_CENTERS, BIN_NAMES, strict=True):
            if abs(pos[0] - cx) < BIN_INNER_M / 2 and abs(pos[1] - cy) < BIN_INNER_M / 2 and pos[2] < 0.08:
                return bin_name
        return None
