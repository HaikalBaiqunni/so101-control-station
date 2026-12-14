"""
Depth images from a MuJoCo camera without a GPU, for measuring in the simulator.

`render_depth` casts one ray per pixel with mj_multiRay - the same z-depth an OpenGL depth
render of that camera gives (checked against it: identical to well under 0.01 mm), but with
no GL context, so it works on a headless CI runner and from any thread.

Depth follows the RealSense convention core/measure.py expects: metres along the optical
axis, in the optical frame (x right, y down, z forward). `add_depth_noise` makes it look a
little more like a real stereo camera's.

Pure MuJoCo + numpy, no Qt.
"""
from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from .measure import Intrinsics

# MuJoCo cameras look along their -z with y up; the optical frame looks along +z with y down.
_OPTICAL_TO_MUJOCO = np.diag([1.0, -1.0, -1.0])


@dataclass
class DepthFrame:
    depth: np.ndarray          # (H, W) metres along the optical axis; 0 where nothing was hit
    geom_ids: np.ndarray       # (H, W) id of the geom each pixel sees, -1 for none
    intrinsics: Intrinsics
    cam_pos: np.ndarray        # camera position, world frame
    cam_rot: np.ndarray        # optical frame -> world rotation (3 x 3)

    def world_to_optical(self, points_world: np.ndarray) -> np.ndarray:
        return (np.asarray(points_world) - self.cam_pos) @ self.cam_rot

    def optical_to_world(self, points_optical: np.ndarray) -> np.ndarray:
        return np.asarray(points_optical) @ self.cam_rot.T + self.cam_pos


def camera_intrinsics(model: mujoco.MjModel, camera: str, width: int, height: int) -> Intrinsics:
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera)
    if cid < 0:
        raise ValueError(f"no camera '{camera}' in the model")
    return Intrinsics.from_fovy(float(model.cam_fovy[cid]), width, height)


def render_depth(model: mujoco.MjModel, data: mujoco.MjData, camera: str, width: int, height: int,
                 geomgroup=None, max_range_m: float = 5.0) -> DepthFrame:
    """Depth seen by `camera` in the current state of `data` (kinematics must be current).
    `geomgroup` (6 flags) limits which geom groups are seen - e.g. leave the robot's coarse
    collision hulls (group 3) out, as a real camera would see its true shape instead."""
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera)
    if cid < 0:
        raise ValueError(f"no camera '{camera}' in the model")
    k = Intrinsics.from_fovy(float(model.cam_fovy[cid]), width, height)
    u, v = np.meshgrid(np.arange(width, dtype=np.float64), np.arange(height, dtype=np.float64))
    rays_optical = np.stack([(u - k.cx) / k.fx, (v - k.cy) / k.fy, np.ones_like(u)], -1).reshape(-1, 3)
    rot = data.cam_xmat[cid].reshape(3, 3) @ _OPTICAL_TO_MUJOCO     # optical -> world
    rays_world = rays_optical @ rot.T
    lengths = np.linalg.norm(rays_world, axis=1)
    unit = rays_world / lengths[:, None]
    n = width * height
    geom_ids = np.zeros(n, np.int32)
    dist = np.zeros(n)
    group = None if geomgroup is None else np.asarray(geomgroup, np.uint8)
    mujoco.mj_multiRay(model, data, data.cam_xpos[cid].copy(), unit.reshape(-1).copy(), group,
                       True, -1, geom_ids, dist, None, n, max_range_m)
    # distance along each ray -> distance along the optical axis (the ray's z component is 1 before normalising)
    depth = np.where(geom_ids >= 0, dist / lengths, 0.0)
    return DepthFrame(depth.reshape(height, width), geom_ids.reshape(height, width), k,
                      data.cam_xpos[cid].copy(), rot)


def add_depth_noise(depth: np.ndarray, rng: np.random.Generator, sigma_at_1m: float = 0.002,
                    edge_dropout: bool = True) -> np.ndarray:
    """A rough stereo-camera noise model: Gaussian depth noise growing with distance squared
    (as a stereo camera's does - ~1 mm at 0.7 m with the default) and, optionally, missing
    readings along depth edges, where a real camera's two views disagree."""
    noisy = depth + rng.normal(0.0, 1.0, depth.shape) * sigma_at_1m * depth ** 2
    noisy[depth <= 0] = 0.0
    if edge_dropout:
        jump = np.zeros(depth.shape, bool)
        jump[:, 1:] |= np.abs(np.diff(depth, axis=1)) > 0.01
        jump[1:, :] |= np.abs(np.diff(depth, axis=0)) > 0.01
        noisy[jump & (rng.random(depth.shape) < 0.5)] = 0.0
    return noisy


class SimDepthCamera:
    """The scene's top camera as a depth sensor, for measuring from a snapshot of the running
    simulation: load the scene's physics model once, then render any full qpos of it."""

    VISIBLE_GROUPS = (1, 1, 1, 0, 1, 0)    # everything but the robot's coarse collision hulls

    def __init__(self, physics_xml_path: str, camera: str, width: int, height: int):
        self.path = physics_xml_path
        self.camera, self.width, self.height = camera, width, height
        self.model = mujoco.MjModel.from_xml_path(physics_xml_path)
        self.data = mujoco.MjData(self.model)

    def render(self, qpos: np.ndarray) -> DepthFrame:
        self.data.qpos[:] = qpos
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)
        return render_depth(self.model, self.data, self.camera, self.width, self.height, self.VISIBLE_GROUPS)

    def body_position(self, name: str) -> np.ndarray:
        """World position of a body in the last rendered state."""
        return self.data.body(name).xpos.copy()


def depth_preview(depth: np.ndarray, near: float | None = None, far: float | None = None) -> np.ndarray:
    """An RGB picture of a depth image (near = bright), for showing what was measured."""
    import cv2

    valid = depth > 0
    if not valid.any():
        return np.zeros(depth.shape + (3,), np.uint8)
    if far is None:   # the table fills most of the view: show it mid-grey, what stands on it brighter
        far = float(np.median(depth[valid])) + 0.05
    near = far - 0.20 if near is None else near
    scaled = np.clip((far - depth) / max(far - near, 1e-6), 0.0, 1.0)
    gray = (scaled * 255).astype(np.uint8)
    gray[~valid] = 0
    return cv2.cvtColor(cv2.applyColorMap(gray, cv2.COLORMAP_BONE), cv2.COLOR_BGR2RGB)
