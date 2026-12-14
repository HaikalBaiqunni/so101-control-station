"""Tests for core/measure.py (sizes from one overhead depth image) and core/sim_camera.py
(GPU-free depth from the simulator), checked against the simulated scenes' true sizes.

Synthetic cases pin down the geometry; the simulator cases are the real acceptance test:
every object of a few random scenes measured to about a millimetre."""
from __future__ import annotations

import math

import numpy as np
import pytest

from core.measure import (
    Intrinsics,
    MeasureSettings,
    depth_to_points,
    draw_measurements,
    fit_plane,
    measure_objects,
)
from core.robot_profiles import PROFILES
from core.sim_camera import add_depth_noise, camera_intrinsics, render_depth
from core.sim_robot import SimRobot
from core.sim_scene import CAMERA_FOVY_DEG, CAMERA_NAME, CAMERA_SIZE, build_scene

PROFILE = PROFILES["rebot_b601_dm"]
VISIBLE = [1, 1, 1, 0, 1, 0]       # everything but the robot's coarse collision hulls


def flat_table(k: Intrinsics, distance: float = 0.7) -> np.ndarray:
    return np.full((k.height, k.width), distance)


def add_box(depth: np.ndarray, k: Intrinsics, cx: float, cy: float, length: float, width: float,
            height: float, yaw_deg: float = 0.0, table: float = 0.7) -> None:
    """Paint a box seen from straight above (top face only) into a fronto-parallel table."""
    pts = depth_to_points(np.full(depth.shape, table - height), k)
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    dx, dy = pts[..., 0] - cx, pts[..., 1] - cy
    inside = (np.abs(c * dx + s * dy) <= length / 2) & (np.abs(-s * dx + c * dy) <= width / 2)
    depth[inside] = table - height


class TestGeometry:
    def test_intrinsics_from_fovy(self):
        k = Intrinsics.from_fovy(90.0, 640, 480)
        assert k.fx == pytest.approx(240.0)
        assert (k.cx, k.cy) == (319.5, 239.5)

    def test_points_round_trip_through_projection(self):
        k = Intrinsics.from_fovy(50.0, 64, 48)
        pts = depth_to_points(np.full((48, 64), 0.5), k)
        uv = k.project(pts)
        assert uv[10, 20] == pytest.approx([20, 10])
        assert np.all(pts[..., 2] == 0.5)

    def test_invalid_depth_becomes_nan(self):
        k = Intrinsics.from_fovy(50.0, 4, 3)
        depth = np.full((3, 4), 0.5)
        depth[0, 0] = 0.0
        depth[1, 1] = np.nan
        pts = depth_to_points(depth, k)
        assert np.isnan(pts[0, 0]).all() and np.isnan(pts[1, 1]).all()

    def test_plane_of_a_tilted_table(self):
        k = Intrinsics.from_fovy(50.0, 160, 120)
        u, _ = np.meshgrid(np.arange(160), np.arange(120))
        depth = 0.6 / (1.0 - 0.2 * (u - k.cx) / k.fx)   # the plane z = 0.6 + 0.2 x
        plane = fit_plane(depth_to_points(depth, k).reshape(-1, 3))
        assert plane.normal[2] < 0                       # toward the camera
        assert np.abs(plane.height(depth_to_points(depth, k).reshape(-1, 3))).max() < 1e-6


class TestSynthetic:
    K = Intrinsics.from_fovy(50.0, 640, 480)

    def test_box_size_and_height(self):
        depth = flat_table(self.K)
        add_box(depth, self.K, 0.02, -0.03, 0.08, 0.05, 0.04, yaw_deg=30.0)
        found, _ = measure_objects(depth, self.K)
        assert len(found) == 1
        obj = found[0]
        assert obj.length_mm == pytest.approx(80.0, abs=1.5)
        assert obj.width_mm == pytest.approx(50.0, abs=1.5)
        assert obj.height_mm == pytest.approx(40.0, abs=0.5)
        assert abs(obj.yaw_deg - 30.0) < 2.0
        assert abs(abs(obj.long_axis @ np.array([math.cos(math.radians(30)), math.sin(math.radians(30)), 0])) - 1) < 0.01
        assert obj.center[:2] == pytest.approx([0.02, -0.03], abs=0.002)

    def test_flat_table_has_no_objects(self):
        found, _ = measure_objects(flat_table(self.K), self.K)
        assert found == []

    def test_object_cut_off_by_the_image_edge_is_skipped(self):
        depth = flat_table(self.K)
        add_box(depth, self.K, 0.0, 0.0, 0.05, 0.05, 0.03)
        add_box(depth, self.K, 0.40, 0.0, 0.08, 0.05, 0.03)   # runs off the right edge
        found, _ = measure_objects(depth, self.K)
        assert len(found) == 1 and found[0].center[0] == pytest.approx(0.0, abs=0.002)

    def test_hollow_ring_is_skipped(self):
        depth = flat_table(self.K)
        add_box(depth, self.K, 0.0, 0.0, 0.12, 0.12, 0.05)
        add_box(depth, self.K, 0.0, 0.0, 0.11, 0.11, 0.0)       # carve the inside back to table
        found, _ = measure_objects(depth, self.K)
        assert found == []

    def test_roi_limits_where_objects_may_be(self):
        depth = flat_table(self.K)
        add_box(depth, self.K, -0.08, 0.0, 0.04, 0.04, 0.03)
        add_box(depth, self.K, 0.08, 0.0, 0.04, 0.04, 0.03)
        roi = np.zeros(depth.shape, bool)
        roi[:, 320:] = True
        found, _ = measure_objects(depth, self.K, roi=roi)
        assert len(found) == 1 and found[0].center[0] > 0

    def test_draw_keeps_the_image_and_outlines_objects(self):
        depth = flat_table(self.K)
        add_box(depth, self.K, 0.0, 0.0, 0.06, 0.04, 0.03)
        found, _ = measure_objects(depth, self.K)
        image = np.zeros((480, 640, 3), np.uint8)
        out = draw_measurements(image, found)
        assert out.shape == image.shape and out.any() and not image.any()


class TestSimulatedCamera:
    def test_intrinsics_match_the_scene_camera(self, tmp_path):
        model, _ = build_scene(seed=1, out_dir=str(tmp_path))
        k = camera_intrinsics(model, CAMERA_NAME, *CAMERA_SIZE)
        assert k == Intrinsics.from_fovy(CAMERA_FOVY_DEG, *CAMERA_SIZE)

    def test_depth_of_the_bare_table_under_the_camera(self, tmp_path):
        model, _ = build_scene(seed=1, object_count=0, out_dir=str(tmp_path))
        robot = SimRobot(model, PROFILE)
        frame = render_depth(robot.model, robot.data, CAMERA_NAME, 64, 48, VISIBLE)
        centre = frame.depth[23:25, 31:33].mean()
        assert centre == pytest.approx(0.70, abs=1e-4)
        assert frame.world_to_optical(frame.optical_to_world(np.array([0.1, 0.2, 0.3]))) == pytest.approx([0.1, 0.2, 0.3])

    def test_unknown_camera(self, tmp_path):
        model, _ = build_scene(seed=1, out_dir=str(tmp_path))
        with pytest.raises(ValueError):
            camera_intrinsics(model, "nope", 64, 48)

    def test_noise_grows_with_distance_and_keeps_holes(self):
        rng = np.random.default_rng(0)
        depth = np.full((100, 100), 1.0)
        depth[:, :50] = 0.5
        depth[0, 0] = 0.0
        noisy = add_depth_noise(depth, rng, edge_dropout=False)
        assert noisy[0, 0] == 0.0
        assert np.std(noisy[:, 60:] - 1.0) > 3 * np.std(noisy[1:, :40] - 0.5)


@pytest.mark.parametrize("noisy", [False, True], ids=["clean", "noisy"])
def test_sim_objects_measured_to_about_a_millimetre(tmp_path, noisy):
    errors = []
    for seed in range(3):
        model, info = build_scene(seed=seed, out_dir=str(tmp_path))
        robot = SimRobot(model, PROFILE)
        robot.step(0.3)
        frame = render_depth(robot.model, robot.data, CAMERA_NAME, *CAMERA_SIZE, VISIBLE)
        depth = add_depth_noise(frame.depth, np.random.default_rng(seed)) if noisy else frame.depth
        found, _ = measure_objects(depth, frame.intrinsics, MeasureSettings(seed=seed))
        assert len(found) == len(info.objects), f"seed {seed}"
        for obj in info.objects:
            pos, _ = robot.body_pose(obj.name)
            truth = frame.world_to_optical(np.array([pos[0], pos[1], 0.0]))
            match = min(found, key=lambda m: np.linalg.norm(m.center - truth))
            assert np.linalg.norm(match.center - truth) < 0.003
            errors.append((match.length_mm - obj.length_mm, match.width_mm - obj.width_mm,
                           match.height_mm - obj.height_mm))
    errors = np.abs(np.array(errors))
    assert errors.max() < 3.0
    assert errors.mean() < 1.0
