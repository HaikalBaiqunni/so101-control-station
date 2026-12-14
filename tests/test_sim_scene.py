"""Tests for core/sim_scene.py - the simulated reBot B601-DM workcell.

Physics and geometry only: nothing renders, so no GL is needed.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np
import pytest

from core.sim_scene import (
    BIN_CENTERS,
    BOX_W_MM,
    CAMERA_NAME,
    CONTACT_OBJECT,
    CONTACT_ROBOT,
    CONTACT_STATIC,
    CYLINDER_D_MM,
    GRASP_SITE,
    MAX_JAW_GAP_M,
    OBJECT_GROUP,
    PICK_REGION,
    build_scene,
    prune_scene_dir,
    random_objects,
)


@pytest.fixture(scope="module")
def scene(tmp_path_factory):
    return build_scene(seed=11, out_dir=str(tmp_path_factory.mktemp("scenes")))


def _id(model, kind, name):
    return mujoco.mj_name2id(model, kind, name)


class TestRandomObjects:
    def test_same_seed_same_objects(self):
        a = random_objects(np.random.default_rng(5), 3)
        b = random_objects(np.random.default_rng(5), 3)
        assert a == b

    def test_different_seeds_differ(self):
        assert random_objects(np.random.default_rng(5), 3) != random_objects(np.random.default_rng(6), 3)

    @pytest.mark.parametrize("seed", range(20))
    def test_objects_fit_the_pick_region_and_the_gripper_and_do_not_overlap(self, seed):
        objects = random_objects(np.random.default_rng(seed), 3)
        (x_lo, x_hi), (y_lo, y_hi) = PICK_REGION
        for obj in objects:
            assert x_lo <= obj.x <= x_hi and y_lo <= obj.y <= y_hi
            assert obj.length_mm >= obj.width_mm          # L is the long side by definition
            assert obj.width_mm <= max(BOX_W_MM[1], CYLINDER_D_MM[1])
            assert obj.width_mm / 1000.0 < MAX_JAW_GAP_M  # the gripper can close across W
            if obj.shape == "cylinder":
                assert obj.length_mm == obj.width_mm      # footprint of a cylinder: L = W = diameter
        for i, a in enumerate(objects):
            for b in objects[i + 1:]:
                reach = 0.5 * (math.hypot(a.length_mm, a.width_mm) + math.hypot(b.length_mm, b.width_mm)) / 1000.0
                assert math.hypot(a.x - b.x, a.y - b.y) > reach


class TestScene:
    def test_both_written_xmls_reload_with_the_same_state_layout(self, scene):
        model, info = scene
        physics = mujoco.MjModel.from_xml_path(info.physics_xml_path)
        assert (physics.nq, physics.nbody, physics.ngeom, physics.ncam) == (
            model.nq, model.nbody, model.ngeom, model.ncam)
        full = mujoco.MjModel.from_xml_path(info.xml_path)
        # the twin takes the simulator's qpos as-is, so the layouts must match exactly
        assert (full.nq, full.nbody, full.ncam, full.nsite) == (model.nq, model.nbody, model.ncam, model.nsite)
        assert full.ngeom > model.ngeom                     # the full one keeps the visual meshes
        assert full.body_mass == pytest.approx(model.body_mass)

    def test_the_physics_model_has_no_visual_only_geoms(self, scene):
        model, _ = scene
        for g in range(model.ngeom):
            assert model.geom_contype[g] or model.geom_conaffinity[g] or model.geom_group[g] == 3                 or model.geom_bodyid[g] == 0, mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g)

    def test_ground_truth_matches_the_geoms(self, scene):
        model, info = scene
        for obj in info.objects:
            gid = _id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{obj.name}_geom")
            size = model.geom_size[gid]
            if obj.shape == "box":
                assert 2000 * size[0] == pytest.approx(obj.length_mm, abs=0.05)
                assert 2000 * size[1] == pytest.approx(obj.width_mm, abs=0.05)
            else:
                assert 2000 * size[0] == pytest.approx(obj.length_mm, abs=0.05)
            assert model.geom_group[gid] == OBJECT_GROUP

    def test_objects_are_free_bodies_resting_on_the_table(self, scene):
        model, info = scene
        data = mujoco.MjData(model)
        for _ in range(500):
            mujoco.mj_step(model, data)
        for obj in info.objects:
            bid = _id(model, mujoco.mjtObj.mjOBJ_BODY, obj.name)
            assert data.xpos[bid][2] == pytest.approx(obj.height_mm / 2000.0, abs=0.002)
            assert np.hypot(data.xpos[bid][0] - obj.x, data.xpos[bid][1] - obj.y) < 0.002

    def test_the_camera_looks_straight_down_with_the_robot_at_the_bottom(self, scene):
        model, _ = scene
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        cid = _id(model, mujoco.mjtObj.mjOBJ_CAMERA, CAMERA_NAME)
        rot = data.cam_xmat[cid].reshape(3, 3)
        assert -rot[:, 2] == pytest.approx([0, 0, -1], abs=1e-6)   # looks along its own -z
        assert rot[:, 1] == pytest.approx([1, 0, 0], abs=1e-6)     # image up = away from the robot

    def test_bins_exist_where_declared(self, scene):
        model, info = scene
        for index, (x, y) in enumerate(BIN_CENTERS):
            bid = _id(model, mujoco.mjtObj.mjOBJ_BODY, f"bin_{index}")
            assert model.body_pos[bid][:2] == pytest.approx([x, y])
        assert info.bins == list(BIN_CENTERS)


class TestGripperFix:
    def test_pad_gap_is_twice_the_finger_slide(self, scene):
        model, _ = scene
        data = mujoco.MjData(model)
        left = model.jnt_qposadr[_id(model, mujoco.mjtObj.mjOBJ_JOINT, "finger_left")]
        right = model.jnt_qposadr[_id(model, mujoco.mjtObj.mjOBJ_JOINT, "finger_right")]
        pads = [_id(model, mujoco.mjtObj.mjOBJ_GEOM, f"finger_{s}_link_pad") for s in ("left", "right")]
        for slide in (0.0, 0.013, 0.05):
            data.qpos[left], data.qpos[right] = slide, -slide
            mujoco.mj_forward(model, data)
            gap = mujoco.mj_geomDistance(model, data, pads[0], pads[1], 1.0, np.zeros(6))
            assert gap == pytest.approx(2 * slide, abs=1e-6)

    def test_the_finger_hull_meshes_no_longer_collide(self, scene):
        model, _ = scene
        for side in ("finger_left_link", "finger_right_link"):
            bid = _id(model, mujoco.mjtObj.mjOBJ_BODY, side)
            colliding = [g for g in range(model.ngeom)
                         if model.geom_bodyid[g] == bid and (model.geom_contype[g] or model.geom_conaffinity[g])]
            assert [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) for g in colliding] == [f"{side}_pad"]

    def test_grasp_site_sits_between_the_pads(self, scene):
        model, _ = scene
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        site = data.site_xpos[_id(model, mujoco.mjtObj.mjOBJ_SITE, GRASP_SITE)]
        pads = [data.geom_xpos[_id(model, mujoco.mjtObj.mjOBJ_GEOM, f"finger_{s}_link_pad")] for s in ("left", "right")]
        assert site == pytest.approx((pads[0] + pads[1]) / 2, abs=1e-6)


class TestContacts:
    def test_the_robot_touches_objects_but_not_furniture_or_itself(self):
        def touches(a, b):
            return bool((a[0] & b[1]) or (b[0] & a[1]))

        assert touches(CONTACT_ROBOT, CONTACT_OBJECT)
        assert touches(CONTACT_STATIC, CONTACT_OBJECT)
        assert touches(CONTACT_OBJECT, CONTACT_OBJECT)
        assert not touches(CONTACT_ROBOT, CONTACT_STATIC)
        assert not touches(CONTACT_ROBOT, CONTACT_ROBOT)

    def test_no_robot_contact_at_rest(self, scene):
        # The base hull used to overlap link1's and lock joint 1 solid.
        model, _ = scene
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        robot_bodies = {_id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in
                        ("link1", "link2", "link3", "link4", "link5", "link6")}
        for i in range(data.ncon):
            c = data.contact[i]
            assert model.geom_bodyid[c.geom1] not in robot_bodies
            assert model.geom_bodyid[c.geom2] not in robot_bodies

    def test_arm_links_are_gravity_compensated(self, scene):
        model, _ = scene
        for name in ("link1", "link6", "finger_left_link"):
            assert model.body_gravcomp[_id(model, mujoco.mjtObj.mjOBJ_BODY, name)] == 1.0


def test_prune_keeps_only_the_newest(tmp_path):
    for seed in range(4):
        build_scene(seed=seed, out_dir=str(tmp_path))
    prune_scene_dir(str(tmp_path), keep=2)
    names = sorted(f.name for f in tmp_path.iterdir())
    assert len(names) == 4                                   # two scenes, each full + physics
    assert sum(n.endswith("_physics.xml") for n in names) == 2
