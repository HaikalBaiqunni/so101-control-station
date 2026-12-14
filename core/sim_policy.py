"""
Run a trained LeRobot policy (ACT, SmolVLA, ...) closed-loop in the simulated workcell.

This is the sim half of the policy runner: the same loop that will drive the real arm later,
so a policy that cannot do the job here is not worth trying on hardware. Every control tick
(30 fps, the rate the episodes were recorded at) it

  1. reads the robot's joint angles (the state) and renders the top and wrist cameras,
  2. asks the policy for an action - joint goals in degrees, gripper 0..100, in the app's units,
  3. sets them as the robot's goals and advances the physics by one tick,

until the object is in a bin and the arm is back home, or the time runs out. Success is judged
from the physics, never from the policy: which bin the object rests in, and which bin its TRUE
width calls for.

torch and lerobot are imported only when a policy is loaded, so importing this module (and the
GUI) does not need them. Rendering needs OpenGL, like core/sim_expert.EpisodeCameras.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np

from .sim_expert import (
    BIN_NAMES,
    DEFAULT_FPS,
    SIZE_THRESHOLD_MM,
    EpisodeCameras,
    instruction,
)
from .sim_robot import HOME_APP, SimRobot
from .sim_scene import BIN_CENTERS, BIN_INNER_M, SceneInfo, SceneObject

MAX_EPISODE_S = 30.0
HOME_TOLERANCE_DEG = 6.0
HOME_HOLD_S = 0.5


class LoadedPolicy:
    """A checkpoint's policy and its pre/post-processing (normalisation), on one device."""

    def __init__(self, checkpoint: str, device: str | None = None):
        import torch
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import get_policy_class, make_pre_post_processors

        self.torch = torch
        self.device = torch.device(device or ("cuda" if torch.cuda.is_available() else "cpu"))
        config = PreTrainedConfig.from_pretrained(checkpoint)
        config.device = self.device.type
        self.policy = get_policy_class(config.type).from_pretrained(checkpoint, config=config)
        self.policy.to(self.device).eval()
        self.pre, self.post = make_pre_post_processors(config, pretrained_path=checkpoint)
        self.type = config.type
        self.image_keys = [k for k in config.input_features if "image" in k]
        self.reset()

    def reset(self) -> None:
        self.policy.reset()
        for pipeline in (self.pre, self.post):
            reset = getattr(pipeline, "reset", None)
            if reset is not None:
                reset()

    def act(self, observation: dict[str, np.ndarray], task: str = "") -> np.ndarray:
        from lerobot.common.control_utils import predict_action

        action = predict_action(observation, self.policy, self.device, self.pre, self.post,
                                use_amp=False, task=task)
        return action.squeeze(0).detach().cpu().numpy()


@dataclass
class RolloutResult:
    placed_in: str | None
    bin_correct: str
    success: bool                # in the bin the true width calls for
    in_any_bin: bool
    frames: int
    seconds: float               # simulated
    homed: bool
    true_width_mm: float
    message: str = ""

    def labels(self) -> dict:
        return asdict(self)


def bin_of(robot: SimRobot, name: str) -> str | None:
    pos, _ = robot.body_pose(name)
    for (cx, cy), bin_name in zip(BIN_CENTERS, BIN_NAMES, strict=True):
        if abs(pos[0] - cx) < BIN_INNER_M / 2 and abs(pos[1] - cy) < BIN_INNER_M / 2 and pos[2] < 0.08:
            return bin_name
    return None


def at_home(robot: SimRobot) -> bool:
    positions = robot.positions()
    return all(abs(positions[n] - HOME_APP[n]) < HOME_TOLERANCE_DEG for n in robot.profile.arm_joints)


def run_policy(policy: LoadedPolicy, robot: SimRobot, info: SceneInfo, target: SceneObject,
               cameras: EpisodeCameras, threshold_mm: float = SIZE_THRESHOLD_MM, fps: int = DEFAULT_FPS,
               max_seconds: float = MAX_EPISODE_S, with_task: bool = True, on_frame=None) -> RolloutResult:
    """One closed-loop episode. `with_task` passes the language instruction (ignored by ACT).
    `on_frame(frames_dict)` sees each tick's camera images (for making a video)."""
    joints = list(robot.profile.joint_order)
    dt = 1.0 / fps
    task = instruction(target, threshold_mm) if with_task else ""
    robot.set_torque(True)
    robot.set_speed_percent(100)
    policy.reset()
    steps = int(max_seconds * fps)
    homed_for = 0
    moved = False
    frames = 0
    for step in range(steps):
        frames = step + 1
        images = cameras.render(robot.qpos())
        if on_frame is not None:
            on_frame(images)
        positions = robot.positions()
        observation = {"observation.state": np.array([positions[n] for n in joints], np.float32)}
        for key in policy.image_keys:
            observation[key] = np.ascontiguousarray(images[key.rsplit(".", 1)[-1]])
        action = policy.act(observation, task)
        robot.set_goals({n: float(v) for n, v in zip(joints, action, strict=True)})
        robot.step(dt)
        placed = bin_of(robot, target.name)
        moved = moved or not at_home(robot)
        homed_for = homed_for + 1 if (placed and moved and at_home(robot)) else 0
        if homed_for >= HOME_HOLD_S * fps:
            break
    placed = bin_of(robot, target.name)
    correct = BIN_NAMES[0] if target.width_mm < threshold_mm else BIN_NAMES[1]
    return RolloutResult(placed, correct, placed == correct, placed is not None, frames, frames * dt,
                         at_home(robot), target.width_mm,
                         "" if placed else "the object is not in a bin")
