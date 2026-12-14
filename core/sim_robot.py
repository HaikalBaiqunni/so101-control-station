"""
The simulated reBot B601-DM: MuJoCo physics stepping a scene from core/sim_scene.py,
spoken to in exactly the units and conventions the real arm uses, so everything that
already drives the real follower (jog, Cartesian jog, teaching playback, the leader
relay, the recorder) drives this one unchanged.

Units ("app degrees"): every joint is reported and commanded in the robot profile's
own ranges (RobotProfile.preview_ranges) - degrees for the arm joints, 0..100 for the
gripper - mapped onto the model's joint ranges the SAME way the digital twin maps them
(see MainWindow._positions_to_fractions): a fraction of the range, flipped for a
profile whose gripper runs the other way. Using the twin's mapping is what guarantees
that the pose the twin draws, the pose Cartesian jogging computes and the pose the
simulator holds are one and the same. For the B601-DM that means gripper 0 = open
(100 mm between the pads) and 100 = closed.

Motion: like the real motors in POS_VEL mode, a goal is approached at a capped speed
(the Speed slider's velocity limit, see damiao_bus.speed_percent_to_vel_limit) rather
than jumped to. The position actuators then track that moving setpoint.

Torque OFF: actuators stop correcting position (the setpoint follows the measured
pose), so the arm goes limp. The links are gravity-compensated (see sim_scene), so it
floats where it is instead of collapsing - there is no hand to catch it in a sim.

Pure MuJoCo, no Qt.
"""
from __future__ import annotations

import mujoco
import numpy as np

from .damiao_bus import speed_percent_to_vel_limit
from .robot_profiles import RobotProfile

# Where the arm starts: folded up over its own base, gripper open, so the overhead camera
# sees every object on the table. Found by rendering the camera's segmentation for a grid of
# poses and keeping one that hides no object pixel, with no link closer than 15 cm to the
# camera. (A pose with the gripper above the middle of the table, pointing down, hid them.)
# Arm joints in degrees, gripper 0..100 with 0 = open.
HOME_APP = {"joint1": 0.0, "joint2": -30.0, "joint3": -110.0, "joint4": 90.0,
            "joint5": 0.0, "joint6": 0.0, "finger_left": 0.0}
# Gripper 20 cm above the middle of the table, pointing straight down: the place a pick starts
# from, and a good starting guess for IK toward anything on the table (from HOME, folded up,
# a gradient IK can stall against the joint limits). Found with KinematicChain.solve_pose.
READY_APP = {"joint1": 0.0, "joint2": -87.1, "joint3": -83.4, "joint4": 86.2,
             "joint5": 0.0, "joint6": 0.0, "finger_left": 0.0}

GRIPPER_RATE_FRACTION_S = 1.2   # full stroke in ~0.8 s, independent of the Speed slider
DEFAULT_SPEED_PERCENT = 30.0


class _Joint:
    __slots__ = ("name", "jid", "qadr", "dadr", "act", "mlo", "mhi", "alo", "ahi", "inverted", "is_gripper")

    def __init__(self, model: mujoco.MjModel, name: str, app_range: tuple[float, float],
                 inverted: bool, is_gripper: bool):
        self.name = name
        self.jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if self.jid < 0:
            raise ValueError(f"joint '{name}' is not in the scene model")
        self.qadr = int(model.jnt_qposadr[self.jid])
        self.dadr = int(model.jnt_dofadr[self.jid])
        acts = [a for a in range(model.nu)
                if model.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT and model.actuator_trnid[a][0] == self.jid]
        if not acts:
            raise ValueError(f"joint '{name}' has no actuator in the scene model")
        self.act = acts[0]
        self.mlo, self.mhi = (float(v) for v in model.jnt_range[self.jid])
        self.alo, self.ahi = (float(v) for v in app_range)
        self.inverted = inverted
        self.is_gripper = is_gripper

    def to_model(self, app: float) -> float:
        frac = (app - self.alo) / (self.ahi - self.alo)
        frac = max(0.0, min(1.0, frac))
        if self.inverted:
            frac = 1.0 - frac
        return self.mlo + frac * (self.mhi - self.mlo)

    def to_app(self, value: float) -> float:
        frac = (value - self.mlo) / (self.mhi - self.mlo)
        if self.inverted:
            frac = 1.0 - frac
        return self.alo + frac * (self.ahi - self.alo)

    def app_per_model(self) -> float:
        return (self.ahi - self.alo) / (self.mhi - self.mlo)


class SimRobot:
    def __init__(self, model: mujoco.MjModel, profile: RobotProfile, home: dict[str, float] | None = None):
        self.model = model
        self.data = mujoco.MjData(model)
        self.profile = profile
        gripper = profile.joint_order[-1]
        self.joints: dict[str, _Joint] = {
            name: _Joint(model, name, profile.preview_ranges[name],
                         inverted=(name == gripper and profile.twin_gripper_fraction_inverted),
                         is_gripper=(name == gripper))
            for name in profile.joint_order
        }
        self.app_ranges: dict[str, tuple[float, float]] = {n: (j.alo, j.ahi) for n, j in self.joints.items()}
        self.torque_on = False
        self.speed_percent = DEFAULT_SPEED_PERCENT
        self._goal: dict[str, float] = {}          # model units
        self._setpoint: dict[str, float] = {}      # model units, slewed toward _goal
        self.reset(home if home is not None else HOME_APP)

    # ---------------------------------------------------------------- state
    def reset(self, pose_app: dict[str, float]) -> None:
        """Put the arm at `pose_app` (app units) with the scene's objects where the
        scene placed them, at rest, holding that pose if torque is on."""
        mujoco.mj_resetData(self.model, self.data)
        for name, joint in self.joints.items():
            if name in pose_app:
                self.data.qpos[joint.qadr] = joint.to_model(pose_app[name])
        self._sync_mimics()
        mujoco.mj_forward(self.model, self.data)
        self._setpoint = {n: float(self.data.qpos[j.qadr]) for n, j in self.joints.items()}
        self._goal = dict(self._setpoint)
        self._write_ctrl()

    def _sync_mimics(self) -> None:
        """Start the gripper's mimic finger where its equality constraint wants it, so the
        first steps are not spent pulling it into place."""
        driven = {joint.jid for joint in self.joints.values()}
        for i in range(self.model.neq):
            if self.model.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT:
                continue
            a, b = int(self.model.eq_obj1id[i]), int(self.model.eq_obj2id[i])
            c0, c1 = self.model.eq_data[i][0], self.model.eq_data[i][1]
            qa, qb = self.model.jnt_qposadr[a], self.model.jnt_qposadr[b]
            # The constraint is q[obj1] = c0 + c1 * q[obj2]; set whichever side is NOT commanded.
            if a in driven and b not in driven and c1 != 0:
                self.data.qpos[qb] = (self.data.qpos[qa] - c0) / c1
            elif b in driven and a not in driven:
                self.data.qpos[qa] = c0 + c1 * self.data.qpos[qb]

    @property
    def time(self) -> float:
        return float(self.data.time)

    def positions(self) -> dict[str, float]:
        return {n: j.to_app(float(self.data.qpos[j.qadr])) for n, j in self.joints.items()}

    def goals(self) -> dict[str, float]:
        return {n: self.joints[n].to_app(v) for n, v in self._goal.items()}

    def telemetry(self) -> dict[str, dict[str, float]]:
        """The same keys DamiaoBus.read_telemetry reports: position (app units),
        velocity (app units per second) and load (actuator force: N*m for the arm,
        N for the gripper slide)."""
        out = {}
        for name, joint in self.joints.items():
            out[name] = {
                "position": joint.to_app(float(self.data.qpos[joint.qadr])),
                "velocity": float(self.data.qvel[joint.dadr]) * joint.app_per_model(),
                "load": float(self.data.actuator_force[joint.act]),
            }
        return out

    def qpos(self) -> np.ndarray:
        return self.data.qpos.copy()

    def body_pose(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        """(position, 3x3 rotation) of a body in the world frame."""
        bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
        if bid < 0:
            raise ValueError(f"no body '{name}' in the scene")
        return self.data.xpos[bid].copy(), self.data.xmat[bid].reshape(3, 3).copy()

    # ---------------------------------------------------------------- commands
    def set_goal(self, name: str, app_value: float) -> None:
        joint = self.joints.get(name)
        if joint is None:
            return
        lo, hi = self.app_ranges[name]
        self._goal[name] = joint.to_model(max(lo, min(hi, app_value)))

    def set_goals(self, goals: dict[str, float]) -> None:
        for name, value in goals.items():
            self.set_goal(name, value)

    def set_range(self, name: str, lo: float, hi: float) -> None:
        """Narrow (never widen past the model's own) clamp for one joint's goals."""
        joint = self.joints.get(name)
        if joint is None:
            return
        full_lo, full_hi = joint.alo, joint.ahi
        self.app_ranges[name] = (max(full_lo, min(lo, hi)), min(full_hi, max(lo, hi)))

    def set_torque(self, enabled: bool) -> None:
        """Torque ON holds the CURRENT pose (never lunges at a stale goal), like the
        real workers do."""
        if enabled and not self.torque_on:
            current = {n: float(self.data.qpos[j.qadr]) for n, j in self.joints.items()}
            self._goal = dict(current)
            self._setpoint = dict(current)
        self.torque_on = enabled

    def set_speed_percent(self, percent: float) -> None:
        self.speed_percent = max(1.0, min(100.0, float(percent)))

    # ---------------------------------------------------------------- physics
    def _rate(self, joint: _Joint) -> float:
        """Model units per second the setpoint may move."""
        if joint.is_gripper:
            return GRIPPER_RATE_FRACTION_S * (joint.mhi - joint.mlo)
        return speed_percent_to_vel_limit(self.speed_percent)

    def _write_ctrl(self) -> None:
        for name, joint in self.joints.items():
            self.data.ctrl[joint.act] = self._setpoint[name]

    def step(self, seconds: float) -> None:
        """Advance the simulation by `seconds` (rounded to whole physics steps)."""
        dt = float(self.model.opt.timestep)
        for _ in range(max(1, int(round(seconds / dt)))):
            for name, joint in self.joints.items():
                if not self.torque_on:
                    # limp: no correction toward anything, only the actuator's damping
                    self._setpoint[name] = float(self.data.qpos[joint.qadr])
                    self._goal[name] = self._setpoint[name]
                    continue
                limit = self._rate(joint) * dt
                current = self._setpoint[name]
                self._setpoint[name] = current + max(-limit, min(limit, self._goal[name] - current))
            self._write_ctrl()
            mujoco.mj_step(self.model, self.data)

    def at_goal(self, tolerance_app: float = 0.5) -> bool:
        """Every joint's measured position is within `tolerance_app` of its goal."""
        positions = self.positions()
        return all(abs(positions[n] - v) <= tolerance_app for n, v in self.goals().items())


def jaw_gap_mm(robot: SimRobot) -> float:
    """Distance between the finger pads' inner faces, from the finger joint (see sim_scene:
    the pads meet at a finger value of 0 and each finger slides up to 50 mm)."""
    joint = robot.joints[robot.profile.joint_order[-1]]
    return 2000.0 * float(robot.data.qpos[joint.qadr])
