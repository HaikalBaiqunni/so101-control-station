"""core/mjcf.strip_visuals must change nothing kinematics, gravity or physics depend on.

The kinematic chain and the gravity model load the bundled robots through it, to save the
memory of their visual meshes, so it is checked here against the full models directly.
"""
from __future__ import annotations

import os

import mujoco
import numpy as np
import pytest

from core.mjcf import load_without_visuals

ROOT = os.path.join(os.path.dirname(__file__), "..", "models")
MODELS = [os.path.join(ROOT, "rebot_b601_dm", "rebot_b601_dm.xml"), os.path.join(ROOT, "so101", "scene.xml")]


@pytest.fixture(params=MODELS, ids=["rebot_b601_dm", "so101"])
def pair(request):
    if not os.path.exists(request.param):
        pytest.skip("bundled model not present")
    return mujoco.MjModel.from_xml_path(request.param), load_without_visuals(request.param)


def test_state_layout_bodies_and_joints_are_unchanged(pair):
    full, light = pair
    assert (light.nq, light.nv, light.nbody, light.njnt, light.nsite, light.nu) == (
        full.nq, full.nv, full.nbody, full.njnt, full.nsite, full.nu)
    # Only massless, contact-free geoms go: the B601-DM's visuals are such (density 0), the
    # SO-101's carry the default density, so its model keeps them and is simply unchanged.
    assert light.nmeshvert <= full.nmeshvert


def test_the_b601_actually_gets_lighter():
    if not os.path.exists(MODELS[0]):
        pytest.skip("bundled model not present")
    full, light = mujoco.MjModel.from_xml_path(MODELS[0]), load_without_visuals(MODELS[0])
    assert light.nmeshvert < 0.6 * full.nmeshvert


def test_masses_and_inertias_are_unchanged(pair):
    full, light = pair
    assert light.body_mass == pytest.approx(full.body_mass)
    assert light.body_inertia == pytest.approx(full.body_inertia)
    assert light.body_ipos == pytest.approx(full.body_ipos)


@pytest.mark.parametrize("seed", range(3))
def test_poses_and_gravity_torques_are_unchanged(pair, seed):
    full, light = pair
    rng = np.random.default_rng(seed)
    q = np.array([rng.uniform(lo, hi) if lo < hi else rng.uniform(-1, 1) for lo, hi in full.jnt_range])
    results = []
    for model in (full, light):
        data = mujoco.MjData(model)
        data.qpos[: len(q)] = q[: model.nq]
        mujoco.mj_forward(model, data)          # zero velocity: qfrc_bias is gravity alone
        results.append((data.xpos.copy(), data.xquat.copy(), data.qfrc_bias.copy()))
    (xpos_f, xquat_f, bias_f), (xpos_l, xquat_l, bias_l) = results
    assert xpos_l == pytest.approx(xpos_f, abs=1e-9)
    assert xquat_l == pytest.approx(xquat_f, abs=1e-9)
    assert bias_l == pytest.approx(bias_f, abs=1e-9)
