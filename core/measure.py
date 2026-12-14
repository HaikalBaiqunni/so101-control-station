"""
Measure objects on a table from one overhead depth image: length, width and height in
millimetres, plus where each object is - for the pick-and-measure demo.

Input is a depth image (metres along the optical axis, 0 or NaN = no reading) and the
camera's pinhole intrinsics - what a RealSense gives for an aligned depth frame, and what
core/sim_camera.py renders from the simulator. Nothing here knows which one it came from.

Steps:
1. Back-project every pixel to a 3D point in the camera's optical frame
   (x right, y down, z forward - the OpenCV / RealSense convention).
2. Find the table: a RANSAC plane fit, then a least-squares refit on its inliers.
3. Objects are what stands more than a few millimetres above that plane, split into
   connected blobs. Blobs touching the image border (the robot's base, anything cut off)
   and hollow ones (a bin is four thin walls) are left out - they cannot be measured whole.
4. Each blob's points are projected straight down onto the table plane. Their smallest
   enclosing rectangle is the footprint: L is its long side, W its short side - so a
   cylinder reads L = W = its diameter. H is the top of the blob above the plane.

No camera-to-robot calibration is needed to MEASURE: sizes come from the depth geometry
alone. (Telling the robot where to pick does need it - that is a later step.)

No edge correction is applied. A footprint built from pixel centres would sit up to a pixel
inside a top face's edges, but the side faces a perspective view also sees project exactly
onto those edges. Measured over 90 simulated objects at 640 x 480, adding a pixel back turned
a -0.3 mm bias into +1.0 mm, so it is left out.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    """Pinhole intrinsics in pixels, for an image `width` x `height`. Pixel (u, v) is the
    pixel's index; its centre is at (u, v) in these coordinates."""
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_fovy(cls, fovy_deg: float, width: int, height: int) -> Intrinsics:
        """Square pixels, principal point at the image centre - e.g. a MuJoCo camera."""
        f = (height / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)
        return cls(f, f, (width - 1) / 2.0, (height - 1) / 2.0, width, height)

    def project(self, points: np.ndarray) -> np.ndarray:
        """Optical-frame points (..., 3) -> pixel coordinates (..., 2)."""
        z = points[..., 2]
        return np.stack([self.fx * points[..., 0] / z + self.cx, self.fy * points[..., 1] / z + self.cy], -1)


@dataclass
class Plane:
    """n . p + d = 0, with n pointing toward the camera: n . p + d is the height above it."""
    normal: np.ndarray
    offset: float

    def height(self, points: np.ndarray) -> np.ndarray:
        return points @ self.normal + self.offset

    def basis(self) -> tuple[np.ndarray, np.ndarray]:
        """Two orthonormal in-plane axes that follow the image's x and y directions as closely
        as possible - so an angle from e1 toward e2 turns the way an angle in the image does."""
        e1 = np.array([1.0, 0.0, 0.0]) - self.normal * self.normal[0]
        e1 /= np.linalg.norm(e1)
        return e1, np.cross(e1, self.normal)


@dataclass
class MeasuredObject:
    length_mm: float
    width_mm: float
    height_mm: float
    center: np.ndarray              # footprint centre ON the table plane, optical frame (m)
    yaw_deg: float                  # long side's direction, from the plane's e1 toward e2 (-90..90)
    long_axis: np.ndarray           # unit vector along the long side, in the plane, optical frame
    pixels: int
    corners_px: np.ndarray = field(repr=False)   # the footprint drawn at the object's top, 4 x 2 pixels
    bbox_px: tuple[int, int, int, int] = (0, 0, 0, 0)   # x, y, w, h of the blob in the image


@dataclass
class MeasureSettings:
    min_height_m: float = 0.004      # lower than this above the table is table (and depth noise)
    max_height_m: float = 0.25       # taller than this is not a pickable object
    min_area_px: int = 60
    min_solidity: float = 0.80       # blob area / convex hull area: a bin's walls score far lower
    plane_threshold_m: float = 0.003
    ransac_iterations: int = 200
    ransac_samples: int = 4000
    seed: int = 0


def depth_to_points(depth: np.ndarray, k: Intrinsics) -> np.ndarray:
    """(H, W) depth in metres -> (H, W, 3) optical-frame points; invalid pixels become NaN."""
    h, w = depth.shape
    u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    z = np.where(np.isfinite(depth) & (depth > 0), depth, np.nan).astype(np.float64)
    return np.stack([(u - k.cx) / k.fx * z, (v - k.cy) / k.fy * z, z], -1)


def fit_plane(points: np.ndarray, settings: MeasureSettings = MeasureSettings()) -> Plane:
    """The dominant plane among `points` (N, 3) - the table, which fills most of an overhead view."""
    pts = points[np.all(np.isfinite(points), axis=1)]
    if len(pts) < 3:
        raise ValueError("not enough valid depth to find the table")
    rng = np.random.default_rng(settings.seed)
    sample = pts[rng.choice(len(pts), min(settings.ransac_samples, len(pts)), replace=False)]
    best_inliers = None
    for _ in range(settings.ransac_iterations):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        inliers = np.abs((sample - a) @ n) < settings.plane_threshold_m
        if best_inliers is None or inliers.sum() > best_inliers.sum():
            best_inliers = inliers
    if best_inliers is None or best_inliers.sum() < 3:
        raise ValueError("could not find the table plane")
    # least-squares refit on the inliers: the normal is the direction of least spread
    inl = sample[best_inliers]
    centroid = inl.mean(axis=0)
    _, _, vt = np.linalg.svd(inl - centroid, full_matrices=False)
    n = vt[-1]
    if n @ (-centroid) < 0:      # point toward the camera (at the origin)
        n = -n
    return Plane(n, float(-n @ centroid))


def measure_objects(depth: np.ndarray, k: Intrinsics, settings: MeasureSettings = MeasureSettings(),
                    roi: np.ndarray | None = None) -> tuple[list[MeasuredObject], Plane]:
    """Every measurable object in the view, largest first, and the table plane it stands on.
    `roi` (H x W bool), if given, restricts where objects may be."""
    points = depth_to_points(depth, k)
    plane = fit_plane(points.reshape(-1, 3), settings)
    height = plane.height(points.reshape(-1, 3)).reshape(depth.shape)
    with np.errstate(invalid="ignore"):
        mask = (height > settings.min_height_m) & (height < settings.max_height_m)
    if roi is not None:
        mask &= roi
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    e1, e2 = plane.basis()
    h_img, w_img = depth.shape
    found: list[MeasuredObject] = []
    for label in range(1, count):
        x, y, w, h, area = stats[label]
        if area < settings.min_area_px:
            continue
        if x == 0 or y == 0 or x + w >= w_img or y + h >= h_img:
            continue                                  # cut off by the image edge: cannot be measured whole
        blob = labels == label
        contours, _ = cv2.findContours(blob.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        hull_area = cv2.contourArea(cv2.convexHull(np.vstack(contours)))
        if hull_area <= 0 or area / hull_area < settings.min_solidity:
            continue                                  # hollow: a bin, a ring - not one solid object
        pts = points[blob]
        hts = height[blob]
        good = np.all(np.isfinite(pts), axis=1)
        pts, hts = pts[good], hts[good]
        if len(pts) < settings.min_area_px:
            continue
        on_plane = pts - np.outer(hts, plane.normal)
        uv = np.stack([on_plane @ e1, on_plane @ e2], -1)
        origin = uv.mean(axis=0)
        (rcx, rcy), (side_a, side_b), angle = cv2.minAreaRect(((uv - origin) * 1000.0).astype(np.float32))
        # The top face fills most of an overhead view of a blob, the visible side faces sit lower:
        # the median of the upper part is the top's height, unbiased by depth noise (a high
        # percentile was pushed up by ~2 sigma of it - 1.6 mm measured with stereo-like noise).
        top = float(np.median(hts[hts >= np.percentile(hts, 60)]))
        length, width = max(side_a, side_b), min(side_a, side_b)
        # Which side is "long" comes straight from the box's own corners, not from the angle
        # minAreaRect reports - its angle convention has changed between OpenCV versions.
        rect_box = cv2.boxPoints(((rcx, rcy), (side_a, side_b), angle))
        edge_a, edge_b = rect_box[1] - rect_box[0], rect_box[2] - rect_box[1]
        long_edge = edge_a if np.linalg.norm(edge_a) >= np.linalg.norm(edge_b) else edge_b
        long_angle = math.degrees(math.atan2(float(long_edge[1]), float(long_edge[0])))
        yaw = (long_angle + 90.0) % 180.0 - 90.0
        long_axis = math.cos(math.radians(yaw)) * e1 + math.sin(math.radians(yaw)) * e2
        center_uv = origin + np.array([rcx, rcy]) / 1000.0
        plane_origin = -plane.offset * plane.normal          # the plane's point nearest the camera
        center = plane_origin + center_uv[0] * e1 + center_uv[1] * e2
        center = center - plane.height(center) * plane.normal   # exactly on the plane
        box = cv2.boxPoints(((rcx, rcy), (side_a, side_b), angle)) / 1000.0 + origin
        corners3d = plane_origin + np.outer(box[:, 0], e1) + np.outer(box[:, 1], e2) + top * plane.normal
        found.append(MeasuredObject(
            length_mm=float(length), width_mm=float(width), height_mm=1000.0 * top,
            center=center, yaw_deg=float(yaw), long_axis=long_axis, pixels=int(area),
            corners_px=k.project(corners3d), bbox_px=(int(x), int(y), int(w), int(h)),
        ))
    found.sort(key=lambda o: o.pixels, reverse=True)
    return found, plane


def draw_measurements(image: np.ndarray, objects: list[MeasuredObject], color=(255, 210, 0)) -> np.ndarray:
    """A copy of `image` (RGB) with each object's footprint outlined and labelled L x W x H mm."""
    out = image.copy()
    for index, obj in enumerate(objects, start=1):
        corners = np.round(obj.corners_px).astype(np.int32)
        cv2.polylines(out, [corners], True, color, 2, cv2.LINE_AA)
        label = f"#{index} {obj.length_mm:.1f} x {obj.width_mm:.1f} x {obj.height_mm:.1f}"
        (text_w, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
        x = min(max(int(corners[:, 0].min()), 2), out.shape[1] - text_w - 2)   # keep it inside the image
        y = max(int(corners[:, 1].min()) - 6, 14)
        cv2.putText(out, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
    return out
