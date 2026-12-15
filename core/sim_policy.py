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

from concurrent.futures import ThreadPoolExecutor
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
DEFAULT_IMAGE_SIZE = (320, 240)   # (w, h) the generator records at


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
        shapes = [config.input_features[k].shape for k in self.image_keys]
        self.image_size = (int(shapes[0][-1]), int(shapes[0][-2])) if shapes else DEFAULT_IMAGE_SIZE   # (w, h)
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


_TORCH_THREAD: ThreadPoolExecutor | None = None


def torch_thread() -> ThreadPoolExecutor:
    """One long-lived thread for everything torch does in the app (see ThreadBoundPolicy)."""
    global _TORCH_THREAD
    if _TORCH_THREAD is None:
        _TORCH_THREAD = ThreadPoolExecutor(max_workers=1, thread_name_prefix="torch")
    return _TORCH_THREAD


class ThreadBoundPolicy:
    """A LoadedPolicy whose every call - loading included - runs on torch_thread().

    Why: in the app the simulation runs the policy on its own QThread, which ends on Disconnect.
    A thread that has used CUDA ending while other threads make OpenGL calls (the twin, the sim
    cameras) deadlocked the whole app on Windows with the NVIDIA driver (seen: the GUI hung on
    Disconnect after a run; a CPU stand-in policy never did). Keeping CUDA on one thread that
    lives as long as the app avoids that thread exit. The evaluation tool does not need this."""

    def __init__(self, checkpoint: str, device: str | None = None):
        self._thread = torch_thread()
        self._policy: LoadedPolicy = self._thread.submit(LoadedPolicy, checkpoint, device).result()

    def __getattr__(self, name):          # type, device, image_keys, image_size
        return getattr(self._policy, name)

    def reset(self) -> None:
        self._thread.submit(self._policy.reset).result()

    def act(self, observation: dict[str, np.ndarray], task: str = "") -> np.ndarray:
        return self._thread.submit(self._policy.act, observation, task).result()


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


class PolicyRollout:
    """One closed-loop episode, one control tick at a time, so a GUI thread can pace it and show
    it live (core/sim_worker.py); run_policy() runs it to the end. The robot is used as it is:
    the caller puts it where the episode starts (the evaluation builds a fresh scene)."""

    def __init__(self, policy: LoadedPolicy, robot: SimRobot, target: SceneObject, cameras: EpisodeCameras,
                 threshold_mm: float = SIZE_THRESHOLD_MM, fps: int = DEFAULT_FPS,
                 max_seconds: float = MAX_EPISODE_S, with_task: bool = True):
        self.policy, self.robot, self.target, self.cameras = policy, robot, target, cameras
        self.threshold_mm = threshold_mm
        self.dt = 1.0 / fps
        self.fps = fps
        self.max_frames = int(max_seconds * fps)
        self.task = instruction(target, threshold_mm) if with_task else ""
        self.joints = list(robot.profile.joint_order)
        self.frames = 0
        self.done = False
        self._homed_for = 0
        self._moved = False
        robot.set_torque(True)
        robot.set_speed_percent(100)
        policy.reset()

    @property
    def seconds(self) -> float:
        return self.frames * self.dt

    def step(self, on_frame=None) -> bool:
        """Advance one tick (observe, act, simulate). Returns True once the episode is over:
        the object is in a bin and the arm has been home for HOME_HOLD_S, or the time is up."""
        if self.done:
            return True
        robot = self.robot
        self.frames += 1
        images = self.cameras.render(robot.qpos())
        if on_frame is not None:
            on_frame(images)
        positions = robot.positions()
        observation = {"observation.state": np.array([positions[n] for n in self.joints], np.float32)}
        for key in self.policy.image_keys:
            observation[key] = np.ascontiguousarray(images[key.rsplit(".", 1)[-1]])
        action = self.policy.act(observation, self.task)
        robot.set_goals({n: float(v) for n, v in zip(self.joints, action, strict=True)})
        robot.step(self.dt)
        placed = bin_of(robot, self.target.name)
        self._moved = self._moved or not at_home(robot)
        self._homed_for = self._homed_for + 1 if (placed and self._moved and at_home(robot)) else 0
        self.done = self._homed_for >= HOME_HOLD_S * self.fps or self.frames >= self.max_frames
        return self.done

    def result(self) -> RolloutResult:
        robot, target = self.robot, self.target
        placed = bin_of(robot, target.name)
        correct = BIN_NAMES[0] if target.width_mm < self.threshold_mm else BIN_NAMES[1]
        return RolloutResult(placed, correct, placed == correct, placed is not None, self.frames, self.seconds,
                             at_home(robot), target.width_mm,
                             "" if placed else "the object is not in a bin")


def run_policy(policy: LoadedPolicy, robot: SimRobot, info: SceneInfo, target: SceneObject,
               cameras: EpisodeCameras, threshold_mm: float = SIZE_THRESHOLD_MM, fps: int = DEFAULT_FPS,
               max_seconds: float = MAX_EPISODE_S, with_task: bool = True, on_frame=None) -> RolloutResult:
    """One closed-loop episode. `with_task` passes the language instruction (ignored by ACT).
    `on_frame(frames_dict)` sees each tick's camera images (for making a video)."""
    rollout = PolicyRollout(policy, robot, target, cameras, threshold_mm, fps, max_seconds, with_task)
    while not rollout.step(on_frame):
        pass
    return rollout.result()
