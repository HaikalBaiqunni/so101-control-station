"""Small MJCF helpers shared by the kinematics and the simulated workcell. Pure MuJoCo."""
from __future__ import annotations

import mujoco


def strip_visuals(spec: mujoco.MjSpec) -> None:
    """Remove what only exists to be looked at: geoms that neither collide nor carry mass, and
    the meshes nothing references any more.

    Masses, inertias, joints and sites are unchanged - a geom with density 0 and no contacts
    contributes to none of them - so forward kinematics, Jacobians and dynamics are identical.
    It matters for memory: the bundled reBot B601-DM's visual meshes are 432k vertices, and one
    compiled copy of that model is ~160 MB, none of which kinematics or physics ever touch."""
    for geom in [g for g in spec.geoms if not (g.contype or g.conaffinity) and g.density == 0]:
        spec.delete(geom)
    used = {g.meshname for g in spec.geoms}
    for mesh in [m for m in spec.meshes if m.name not in used]:
        spec.delete(mesh)


def load_without_visuals(path: str) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(path)
    strip_visuals(spec)
    return spec.compile()
