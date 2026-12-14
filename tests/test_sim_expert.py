"""Tests for core/sim_expert.py (the scripted measure-and-sort expert) and
tools/generate_sim_dataset.py. Physics only - nothing renders, so it runs headless."""
from __future__ import annotations

import json
import os

import numpy as np
import pytest

from core.robot_profiles import PROFILES
from core.sim_expert import (
    BIN_NAMES,
    MeasureSortExpert,
    color_name,
    instruction,
    min_jerk,
    pickable_targets,
)
from core.sim_robot import SimRobot
from core.sim_scene import SceneInfo, SceneObject, build_scene

PROFILE = PROFILES["rebot_b601_dm"]


def obj(name="o", shape="box", rgba=(1.0, 0.0, 0.0, 1.0), width=30.0):
    return SceneObject(name, shape, 50.0, width, 30.0, 0.28, 0.0, 0.0, rgba)


def test_colour_names():
    assert color_name((1.0, 0.1, 0.1, 1)) == "red"
    assert color_name((0.1, 0.3, 1.0, 1)) == "blue"
    assert color_name((0.1, 0.9, 0.2, 1)) == "green"
    assert color_name((1.0, 0.55, 0.1, 1)) == "orange"


def test_instruction_names_the_object_and_the_rule():
    text = instruction(obj(shape="cylinder"), 40.0)
    assert "red cylinder" in text and "40 mm" in text and BIN_NAMES[0] in text and BIN_NAMES[1] in text


def test_only_unambiguous_objects_are_targets():
    info = SceneInfo(0, "", "", [obj("a"), obj("b"), obj("c", "cylinder")], [])
    assert [o.name for o in pickable_targets(info)] == ["c"]


def test_min_jerk_starts_and_ends_at_rest():
    assert min_jerk(0.0) == 0.0 and min_jerk(1.0) == pytest.approx(1.0)
    assert min_jerk(0.5) == pytest.approx(0.5)
    eps = 1e-4
    assert (min_jerk(eps) - min_jerk(0.0)) / eps < 1e-6


@pytest.mark.parametrize("seed", [201, 205])
def test_expert_measures_and_sorts(tmp_path, seed):
    model, info = build_scene(seed=seed, out_dir=str(tmp_path))
    target = pickable_targets(info)[0]
    robot = SimRobot(model, PROFILE)
    actions = []
    result = MeasureSortExpert(robot, info).run(target, on_tick=lambda s, a: actions.append(a))
    assert result.success, result.message
    assert result.frames == len(actions) > 200
    assert result.placed_in == result.bin_chosen
    assert result.gauge_width_mm == pytest.approx(target.width_mm, abs=1.0)
    assert result.camera_size_mm[1] == pytest.approx(target.width_mm, abs=2.0)
    assert [name for name, _ in result.phases] == ["look", "reach", "gauge", "grip", "sort", "release", "home"]
    # smooth commands: no joint jumps more than a few degrees between two frames (30 fps)
    arm = np.array([[a[n] for n in PROFILE.arm_joints] for a in actions])
    assert np.abs(np.diff(arm, axis=0)).max() < 5.0
    labels = result.labels()
    json.dumps(labels)
    assert labels["instruction"] == result.instruction


def test_generate_dataset_without_video(tmp_path):
    import tools.generate_sim_dataset as gen

    summary = gen.generate(str(tmp_path / "rec"), "t", episodes=2, seed=3, threshold_mm=40.0, video=False,
                           size=(64, 48), scene_dir=str(tmp_path / "scenes"), log=lambda *_: None)
    assert summary["episodes"] == 2
    folder = os.path.join(summary["dataset"], "episode_000001")
    meta = json.load(open(os.path.join(folder, "meta.json"), encoding="utf-8"))
    assert meta["task"].startswith("Measure the width of the")
    assert meta["labels"]["success"] and "scene_seed" in meta["labels"]
    data = np.load(os.path.join(folder, "data.npz"))
    assert data["state"].shape == (meta["frames"], len(PROFILE.joint_order))
    generation = json.load(open(os.path.join(summary["dataset"], "generation.json"), encoding="utf-8"))
    assert generation["gauge_calibration"]["points"]
