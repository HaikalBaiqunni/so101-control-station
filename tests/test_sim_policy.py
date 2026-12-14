"""Tests for core/sim_policy.py's closed-loop runner, with no torch and no OpenGL: a stand-in
policy replays an expert episode's recorded actions, and stand-in cameras return blank images.
If the loop feeds the state back and applies actions the way the recording did, the replay
must reproduce the expert's result."""
from __future__ import annotations

import json
import os

import numpy as np

import tools.generate_sim_dataset as gen
from core.robot_profiles import PROFILES
from core.sim_policy import at_home, bin_of, run_policy
from core.sim_robot import SimRobot
from core.sim_scene import build_scene

PROFILE = PROFILES["rebot_b601_dm"]


class BlankCameras:
    def render(self, qpos):
        blank = np.zeros((24, 32, 3), np.uint8)
        return {"top": blank, "wrist": blank}


class ReplayPolicy:
    image_keys = ["observation.images.top", "observation.images.wrist"]

    def __init__(self, actions):
        self.actions = actions
        self.t = 0
        self.seen = []

    def reset(self):
        self.t = 0

    def act(self, observation, task=""):
        self.seen.append((observation, task))
        action = self.actions[min(self.t, len(self.actions) - 1)]
        self.t += 1
        return action


def test_replaying_an_expert_episode_reproduces_its_result(tmp_path):
    summary = gen.generate(str(tmp_path / "rec"), "t", episodes=1, seed=5, threshold_mm=40.0, video=False,
                           size=(32, 24), scene_dir=str(tmp_path / "scenes"), log=lambda *_: None, objects=1)
    folder = os.path.join(summary["dataset"], "episode_000000")
    labels = json.load(open(os.path.join(folder, "meta.json"), encoding="utf-8"))["labels"]
    actions = np.load(os.path.join(folder, "data.npz"))["action"]

    model, info = build_scene(seed=labels["scene_seed"], object_count=1, out_dir=str(tmp_path / "scenes2"))
    target = next(o for o in info.objects if o.name == labels["target"])
    robot = SimRobot(model, PROFILE)
    policy = ReplayPolicy(actions)
    result = run_policy(policy, robot, info, target, BlankCameras(), 40.0)

    assert result.success and result.in_any_bin and result.homed
    assert result.placed_in == labels["bin_chosen"] == labels["bin_correct"]
    # the loop fed the state (7 joints, degrees) and both camera images, and the language task
    observation, task = policy.seen[0]
    assert observation["observation.state"].shape == (len(PROFILE.joint_order),)
    assert set(observation) == {"observation.state", *ReplayPolicy.image_keys}
    assert task.startswith("Measure the width of the")
    assert result.frames <= len(actions) + 5


def test_a_policy_that_does_nothing_fails_cleanly(tmp_path):
    model, info = build_scene(seed=11, object_count=1, out_dir=str(tmp_path))
    robot = SimRobot(model, PROFILE)
    home = np.array([robot.positions()[n] for n in PROFILE.joint_order])

    class Idle(ReplayPolicy):
        pass

    result = run_policy(Idle([home]), robot, info, info.objects[0], BlankCameras(), 40.0, max_seconds=2.0,
                        with_task=False)
    assert not result.success and not result.in_any_bin and result.placed_in is None
    assert result.homed and result.frames == 60
    assert bin_of(robot, info.objects[0].name) is None and at_home(robot)
