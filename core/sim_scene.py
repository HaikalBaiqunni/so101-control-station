"""
Builds the simulated workcell for the reBot B601-DM: the arm, a table, a few
randomly sized objects to pick, bins to put them in, and a fixed camera looking
straight down - the scene the sim-trained pick-and-measure demo runs in.

The robot model itself is the bundled MJCF, loaded unchanged and edited in memory
with MuJoCo's MjSpec. Three edits make it usable for physics rather than as a
kinematic preview:

- Finger contact pads. The finger collision meshes MuJoCo inherited from the URDF
  are convex hulls that reach across the jaw's centre line - with the gripper
  "closed" the two hulls overlap by ~30 mm, so nothing could ever be held between
  them. They are switched off and replaced by thin boxes on the inner faces. In the
  finger frame the inner faces meet at y = 0 and each finger slides 0..50 mm, so the
  pad gap is exactly 2 x the finger joint value (0..100 mm).
- Gravity compensation on the arm's links, so the position actuators hold a pose the
  way the real arm's motor control does, instead of sagging by however far gravity
  can push a generic kp=200 servo model.
- Contact settings that let a two-finger grasp hold (elliptic friction cones,
  a raised impratio, torsional friction on the pads and objects).

The result is written to an XML file (with absolute mesh paths) so the digital twin
and the simulated camera can each load exactly the same model in their own threads.

Objects are placed in geom group 4 - a group neither bundled robot model uses - so
the twin's ghost arm can leave them out (see DigitalTwin) and so a later perception
step can tell objects from the robot and the furniture.

Pure MuJoCo, no Qt.
"""
from __future__ import annotations

import math
import os
import tempfile
import time
from dataclasses import asdict, dataclass, field

import mujoco
import numpy as np

from .mjcf import strip_visuals

_HERE = os.path.dirname(os.path.abspath(__file__))
REBOT_XML = os.path.join(os.path.dirname(_HERE), "models", "rebot_b601_dm", "rebot_b601_dm.xml")

OBJECT_GROUP = 4          # geom group for pickable objects
TABLE_TOP_Z = 0.0         # the arm's base sits on the table top
FLOOR_Z = -0.75           # the room floor the bundled model's plane is moved down to

# -- gripper --------------------------------------------------------------------------
FINGER_BODIES = ("finger_left_link", "finger_right_link")
FINGER_TRAVEL_M = 0.05            # each finger's slide range in the MJCF (0..50 mm)
MAX_JAW_GAP_M = 2 * FINGER_TRAVEL_M
PAD_HALF = (0.020, 0.0015, 0.016)  # half-sizes in the finger frame: 40 mm long, 3 mm thick, 32 mm tall
PAD_CENTER_X = -0.020              # the finger tip is at x = 0, the finger runs back along -x
# The point midway between the pads, at the pads' centre - "where an object sits when held".
GRASP_SITE = "grasp_center"
PAD_FRICTION = (1.5, 0.005, 0.0001)
OBJECT_FRICTION = (1.0, 0.005, 0.0001)

# -- the overhead camera ---------------------------------------------------------------
CAMERA_NAME = "top"
CAMERA_POS = (0.25, 0.0, 0.70)
# Looking straight down, with the robot at the bottom of the image and its workspace
# above it: image right = world -y, image up = world +x (a -90 degree turn about z).
CAMERA_QUAT = (math.cos(-math.pi / 4), 0.0, 0.0, math.sin(-math.pi / 4))
CAMERA_FOVY_DEG = 50.0
CAMERA_SIZE = (640, 480)
# A camera on the wrist, looking along the approach between the fingers - what an ACT / VLA
# policy needs for the last centimetres of a grasp, which the top camera sees poorly.
# Offsets in the grasp frame (x = approach, y = jaw axis, z = across): behind the pads and
# off to the side, tilted back toward the grasp point.
WRIST_CAMERA_NAME = "wrist"
WRIST_CAMERA_OFFSET = (-0.10, 0.0, 0.09)
WRIST_CAMERA_FOVY_DEG = 70.0

# -- what to pick and where to put it ------------------------------------------------
PICK_REGION = ((0.20, 0.36), (-0.14, 0.14))   # (x range, y range) in metres, object centres
OBJECT_SPACING_M = 0.012                       # minimum gap between two objects' footprints
OBJECT_DENSITY = 400.0                         # kg/m^3 - light wood / plastic
# Footprint long side L and short side W, height H, in millimetres. W is what the
# gripper closes across, so it stays well under the jaw's 100 mm.
BOX_L_MM = (25.0, 90.0)
BOX_W_MM = (20.0, 70.0)
HEIGHT_MM = (20.0, 60.0)
CYLINDER_D_MM = (25.0, 70.0)

BIN_CENTERS = ((0.24, 0.27), (0.24, -0.27))
BIN_INNER_M = 0.12
BIN_WALL_M = 0.004
BIN_WALL_H_M = 0.04
BIN_COLORS = ((0.20, 0.45, 0.80, 1.0), (0.85, 0.45, 0.15, 1.0))

ARM_BODIES = ("link1", "link2", "link3", "link4", "link5", "link6", *FINGER_BODIES)

# Collision bitmasks. Two geoms touch when (contype1 & conaffinity2) or (contype2 & conaffinity1).
# The robot's own collision meshes are coarse convex hulls: the base hull (attached to the world
# body, whose contacts MuJoCo never filters) overlaps link1's and locked joint 1 solid, and link4's
# overlaps link6's. So the robot touches OBJECTS only - not the table, the bins or itself.
# Consequence worth knowing: in the sim the arm passes through the table and the bins, so a
# planner has to keep it clear of them itself.
CT_STATIC, CT_ROBOT = 1, 2
CONTACT_STATIC = (CT_STATIC, CT_STATIC)              # table, bins, floor: touch objects
CONTACT_ROBOT = (CT_ROBOT, 0)                        # touches what has CT_ROBOT in its conaffinity
CONTACT_OBJECT = (CT_STATIC, CT_STATIC | CT_ROBOT)   # rests on furniture, is touched by the robot


@dataclass
class SceneObject:
    """Ground truth for one object, in the units the demo reports: millimetres and degrees.

    L and W describe the footprint seen from above - the smallest rectangle around it -
    so a cylinder has L = W = its diameter."""
    name: str
    shape: str                 # "box" | "cylinder"
    length_mm: float
    width_mm: float
    height_mm: float
    x: float                   # metres, world frame, footprint centre
    y: float
    yaw_deg: float             # the long side's direction, from world +x
    rgba: tuple[float, float, float, float]


@dataclass
class SceneInfo:
    seed: int
    xml_path: str              # the full scene, with visual meshes: what the twin and the camera render
    physics_xml_path: str = ""  # the same scene without them: what physics and kinematics load
    objects: list[SceneObject] = field(default_factory=list)
    bins: list[tuple[float, float]] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {"seed": self.seed, "xml_path": self.xml_path, "physics_xml_path": self.physics_xml_path,
                "objects": [asdict(o) for o in self.objects], "bins": [list(b) for b in self.bins]}

    def describe(self) -> str:
        parts = [f"{o.length_mm:.0f}x{o.width_mm:.0f}x{o.height_mm:.0f} mm {o.shape}" for o in self.objects]
        return f"seed {self.seed}: " + ", ".join(parts)


def default_scene_dir() -> str:
    """Outside the repository: generated scenes are throwaway files."""
    return os.path.join(tempfile.gettempdir(), "so101-control-station", "sim")


# ------------------------------------------------------------------------------------- random objects
def _footprint_radius(obj: SceneObject) -> float:
    return 0.5 * math.hypot(obj.length_mm, obj.width_mm) / 1000.0


def random_objects(rng: np.random.Generator, count: int, max_tries: int = 400) -> list[SceneObject]:
    """`count` objects with random shape, size, colour and pose, placed in PICK_REGION
    without overlapping (checked with each footprint's bounding circle)."""
    objects: list[SceneObject] = []
    (x_lo, x_hi), (y_lo, y_hi) = PICK_REGION
    for index in range(count):
        for _ in range(max_tries):
            if rng.random() < 0.65:
                shape = "box"
                a = rng.uniform(*BOX_L_MM)
                b = rng.uniform(*BOX_W_MM)
                length, width = max(a, b), min(a, b)
            else:
                shape = "cylinder"
                length = width = rng.uniform(*CYLINDER_D_MM)
            height = rng.uniform(*HEIGHT_MM)
            hue = rng.random()
            rgba = (*_hsv_to_rgb(hue, rng.uniform(0.55, 0.9), rng.uniform(0.65, 0.95)), 1.0)
            candidate = SceneObject(
                name=f"object_{index}", shape=shape,
                length_mm=round(length, 1), width_mm=round(width, 1), height_mm=round(height, 1),
                x=float(rng.uniform(x_lo, x_hi)), y=float(rng.uniform(y_lo, y_hi)),
                yaw_deg=float(rng.uniform(-90.0, 90.0)) if shape == "box" else 0.0,
                rgba=rgba,
            )
            radius = _footprint_radius(candidate)
            if all(
                math.hypot(candidate.x - o.x, candidate.y - o.y) >= radius + _footprint_radius(o) + OBJECT_SPACING_M
                for o in objects
            ):
                objects.append(candidate)
                break
        else:
            raise RuntimeError(f"could not place {count} objects without overlap - lower the count")
    return objects


def _hsv_to_rgb(h: float, s: float, v: float) -> tuple[float, float, float]:
    i = int(h * 6.0) % 6
    f = h * 6.0 - int(h * 6.0)
    p, q, t = v * (1 - s), v * (1 - s * f), v * (1 - s * (1 - f))
    return [(v, t, p), (q, v, p), (p, v, t), (p, q, v), (t, p, v), (v, p, q)][i]


# ------------------------------------------------------------------------------------- scene assembly
def _yaw_quat(yaw_deg: float) -> list[float]:
    half = math.radians(yaw_deg) / 2.0
    return [math.cos(half), 0.0, 0.0, math.sin(half)]


def _set_robot_contacts(spec: mujoco.MjSpec) -> None:
    """Every collision geom the robot model brings (its link hulls, the base hull on the world
    body) gets CONTACT_ROBOT; the bundled model's floor plane counts as furniture."""
    for geom in spec.geoms:
        if not (geom.contype or geom.conaffinity):
            continue                                   # visual-only
        geom.contype, geom.conaffinity = CONTACT_STATIC if geom.name == "floor" else CONTACT_ROBOT


def _fix_gripper(spec: mujoco.MjSpec) -> None:
    for side, sign in zip(FINGER_BODIES, (1.0, -1.0), strict=True):
        body = spec.body(side)
        for geom in body.geoms:
            if geom.contype or geom.conaffinity:      # the convex-hull collision mesh
                geom.contype = 0
                geom.conaffinity = 0
        body.add_geom(
            name=f"{side}_pad", type=mujoco.mjtGeom.mjGEOM_BOX,
            size=list(PAD_HALF), pos=[PAD_CENTER_X, sign * PAD_HALF[1], 0.0],
            friction=list(PAD_FRICTION), condim=4, group=3, rgba=[0.2, 0.2, 0.2, 1.0],
            contype=CONTACT_ROBOT[0], conaffinity=CONTACT_ROBOT[1],
            density=0.0,   # the finger's inertial is already specified; the pad adds no mass
        )
    # A reference point between the pads on link6, the body both fingers ride on. Same
    # placement and orientation as the finger bodies (see the MJCF), moved back to the
    # pads' centre. Named so that core.kinematics' TCP auto-detection never picks it:
    # the twin's Tool frame must not change meaning when the sim is on.
    finger = spec.body(FINGER_BODIES[0])
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, np.array(finger.quat, dtype=float))
    offset = rot.reshape(3, 3) @ np.array([PAD_CENTER_X, 0.0, 0.0])
    spec.body("link6").add_site(
        name=GRASP_SITE, pos=list(np.array(finger.pos, dtype=float) + offset), quat=list(finger.quat),
        size=[0.004], rgba=[1, 0, 0, 0.0],
    )
    # the wrist camera: looks at the grasp point from WRIST_CAMERA_OFFSET (grasp frame), image x
    # along the jaw axis
    site_rot = rot.reshape(3, 3)
    site_pos = np.array(finger.pos, dtype=float) + offset
    cam_pos = site_pos + site_rot @ np.array(WRIST_CAMERA_OFFSET)
    forward = site_pos + site_rot @ np.array([0.03, 0.0, 0.0]) - cam_pos
    forward /= np.linalg.norm(forward)
    x_axis = site_rot[:, 1] - forward * (forward @ site_rot[:, 1])
    x_axis /= np.linalg.norm(x_axis)
    z_axis = -forward                                   # MuJoCo cameras look along their -z
    y_axis = np.cross(z_axis, x_axis)
    cam_quat = np.zeros(4)
    mujoco.mju_mat2Quat(cam_quat, np.column_stack([x_axis, y_axis, z_axis]).reshape(-1))
    spec.body("link6").add_camera(name=WRIST_CAMERA_NAME, pos=list(cam_pos), quat=list(cam_quat),
                                  fovy=WRIST_CAMERA_FOVY_DEG)


def _add_table(spec: mujoco.MjSpec) -> None:
    for geom in spec.geoms:
        if geom.name == "floor":
            geom.pos = [0.0, 0.0, FLOOR_Z]
            geom.size = [3.0, 3.0, 0.05]
    spec.worldbody.add_geom(
        name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
        size=[0.45, 0.60, 0.025], pos=[0.25, 0.0, TABLE_TOP_Z - 0.025],
        rgba=[0.58, 0.47, 0.36, 1.0], friction=[0.8, 0.005, 0.0001],
        contype=CONTACT_STATIC[0], conaffinity=CONTACT_STATIC[1],
    )


def _add_bins(spec: mujoco.MjSpec) -> None:
    half_in = BIN_INNER_M / 2.0
    half_wall = BIN_WALL_M / 2.0
    half_h = BIN_WALL_H_M / 2.0
    for index, ((cx, cy), rgba) in enumerate(zip(BIN_CENTERS, BIN_COLORS, strict=True)):
        body = spec.worldbody.add_body(name=f"bin_{index}", pos=[cx, cy, TABLE_TOP_Z])
        outer = half_in + BIN_WALL_M
        body.add_geom(name=f"bin_{index}_floor", type=mujoco.mjtGeom.mjGEOM_BOX,
                      size=[outer, outer, half_wall], pos=[0, 0, half_wall], rgba=list(rgba))
        for name, pos, size in (
            ("n", [0, half_in + half_wall, half_h], [outer, half_wall, half_h]),
            ("s", [0, -(half_in + half_wall), half_h], [outer, half_wall, half_h]),
            ("e", [half_in + half_wall, 0, half_h], [half_wall, half_in, half_h]),
            ("w", [-(half_in + half_wall), 0, half_h], [half_wall, half_in, half_h]),
        ):
            body.add_geom(name=f"bin_{index}_{name}", type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=size, pos=pos, rgba=list(rgba))


def _add_objects(spec: mujoco.MjSpec, objects: list[SceneObject]) -> None:
    for obj in objects:
        half_h = obj.height_mm / 2000.0
        body = spec.worldbody.add_body(
            name=obj.name, pos=[obj.x, obj.y, TABLE_TOP_Z + half_h + 0.0005], quat=_yaw_quat(obj.yaw_deg),
        )
        body.add_freejoint(name=f"{obj.name}_free")
        common = {"rgba": list(obj.rgba), "group": OBJECT_GROUP, "condim": 4,
                  "friction": list(OBJECT_FRICTION), "density": OBJECT_DENSITY, "name": f"{obj.name}_geom",
                  "contype": CONTACT_OBJECT[0], "conaffinity": CONTACT_OBJECT[1]}
        if obj.shape == "box":
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=[obj.length_mm / 2000.0, obj.width_mm / 2000.0, half_h], **common)
        else:
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[obj.length_mm / 2000.0, half_h], **common)


def build_spec(objects: list[SceneObject], robot_xml: str = REBOT_XML) -> mujoco.MjSpec:
    spec = mujoco.MjSpec.from_file(robot_xml)
    spec.meshdir = os.path.dirname(os.path.abspath(robot_xml))   # absolute: the XML is written elsewhere
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    for name in ARM_BODIES:
        spec.body(name).gravcomp = 1.0
    _set_robot_contacts(spec)
    _fix_gripper(spec)
    _add_table(spec)
    _add_bins(spec)
    _add_objects(spec, objects)
    spec.worldbody.add_camera(name=CAMERA_NAME, pos=list(CAMERA_POS), quat=list(CAMERA_QUAT), fovy=CAMERA_FOVY_DEG)
    # The bundled model's own lamp (diffuse 0.8) and headlight (ambient 0.4) are tuned for an
    # orbiting preview. Looking straight down, the headlight lights the table head-on as well,
    # and with an overhead lamp on top most of the top camera's image saturated to white
    # (measured: 83-89 % of pixels) - nothing left for a measurement step to find edges in.
    # These values bring it to ~5 % (the arm's polished parts), measured by a sweep.
    spec.visual.headlight.ambient = [0.15, 0.15, 0.15]
    spec.visual.headlight.diffuse = [0.15, 0.15, 0.15]
    spec.visual.headlight.specular = [0.05, 0.05, 0.05]
    # Directional, not the default spotlight: a spot leaves a bright disc in the middle of the
    # table and dims the corners, so an object's apparent brightness would depend on where it is.
    spec.worldbody.add_light(name="top_light", pos=[0.25, 0.0, 1.5], dir=[0.3, 0.2, -1.0],
                             diffuse=[0.35, 0.35, 0.35], specular=[0.05, 0.05, 0.05],
                             type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, castshadow=True)
    return spec


def reference_blocks(widths_mm=(15.0, 30.0, 50.0, 70.0), height_mm: float = 30.0) -> list[SceneObject]:
    """Grey boxes of exactly known width on a grid in the pick region: the simulator's gauge
    blocks, for calibrating the gripper gauge the way it is done with real ones."""
    spots = [(0.22, 0.08), (0.22, -0.08), (0.33, 0.08), (0.33, -0.08), (0.275, 0.0)]
    if len(widths_mm) > len(spots):
        raise ValueError(f"at most {len(spots)} reference blocks fit the pick region")
    return [
        SceneObject(name=f"block_{i}", shape="box", length_mm=max(40.0, w + 10.0), width_mm=float(w),
                    height_mm=height_mm, x=x, y=y, yaw_deg=0.0, rgba=(0.6, 0.6, 0.62, 1.0))
        for i, (w, (x, y)) in enumerate(zip(widths_mm, spots, strict=False))
    ]


def build_scene(seed: int | None = None, object_count: int = 3, out_dir: str | None = None,
                robot_xml: str = REBOT_XML, objects: list[SceneObject] | None = None
                ) -> tuple[mujoco.MjModel, SceneInfo]:
    """Randomise a scene and write it to `out_dir` (default: a temp folder) twice: in full for
    rendering, and without visuals for physics and kinematics. Returns the compiled physics
    model (the full one is never compiled here: only something that renders needs it).

    The same seed always gives the same scene. `objects`, if given, are placed instead of
    random ones (e.g. reference_blocks())."""
    if seed is None:
        seed = int(time.time_ns() % 1_000_000)
    if objects is None:
        objects = random_objects(np.random.default_rng(seed), object_count)
    spec = build_spec(objects, robot_xml)
    out_dir = out_dir or default_scene_dir()
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.join(out_dir, f"b601_scene_{seed}_{time.time_ns() % 1_000_000_000}")
    path, physics_path = stem + ".xml", stem + "_physics.xml"
    with open(path, "w", encoding="utf-8") as f:
        f.write(spec.to_xml())
    strip_visuals(spec)
    model = spec.compile()
    with open(physics_path, "w", encoding="utf-8") as f:
        f.write(spec.to_xml())
    return model, SceneInfo(seed=seed, xml_path=path, physics_xml_path=physics_path,
                            objects=objects, bins=list(BIN_CENTERS))


def prune_scene_dir(out_dir: str | None = None, keep: int = 8) -> None:
    """Delete all but the newest `keep` generated scenes (each is a full + a physics file)."""
    out_dir = out_dir or default_scene_dir()
    try:
        files = sorted(
            (os.path.join(out_dir, f) for f in os.listdir(out_dir)
             if f.startswith("b601_scene_") and not f.endswith("_physics.xml")),
            key=os.path.getmtime,
        )
    except OSError:
        return
    for path in files[:-keep] if keep else files:
        for victim in (path, path[:-4] + "_physics.xml"):
            try:
                os.remove(victim)
            except OSError:
                pass
