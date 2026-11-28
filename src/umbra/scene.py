"""Scene assembly for shadow validation: exported sculpture + mechanism hardware.

Body-frame meshes rotate with the turntable; fixed-frame meshes (base, platter
guard, LED arm, shutter in its open position) stay put.  When the mechanism
CAD is not available a clearly labelled stand-in (platter disc + base block)
is used so the optical checks can still run.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .config import Cfg
from .layout import Layout

Mesh = tuple[np.ndarray, np.ndarray]


@dataclass
class Scene:
    lay: Layout
    body: dict[str, Mesh]                      # rotate with yaw
    fixed: dict[str, Mesh] = field(default_factory=dict)
    fixed_source: str = "none"

    def body_meshes(self) -> list[Mesh]:
        return list(self.body.values())

    def fixed_meshes(self) -> list[Mesh]:
        return list(self.fixed.values())


def standin_fixed(platter_radius: float = 60.0, platter_thickness: float = 6.0,
                  base: float = 170.0, base_height: float = 44.0) -> dict[str, Mesh]:
    import trimesh

    platter = trimesh.creation.cylinder(radius=platter_radius, height=platter_thickness, sections=128)
    platter.apply_translation([0, 0, -platter_thickness / 2])
    block = trimesh.creation.box(extents=[base, base, base_height])
    block.apply_translation([0, 0, -platter_thickness - base_height / 2])
    return {"standin_platter": (np.asarray(platter.vertices), np.asarray(platter.faces)),
            "standin_base": (np.asarray(block.vertices), np.asarray(block.faces))}


def mechanism_fixed(cfg: Cfg, cam_deg: float = 0.0, tol: float = 0.05,
                    exclude=("sculpture",)) -> dict[str, Mesh] | None:
    """Tessellated mechanism parts in the fixed frame (None if the CAD is unavailable)."""
    try:
        from .cad import mech_assembly
        from .cad.sculpture import tessellate
    except Exception:
        return None
    shapes = mech_assembly.fixed_frame_shapes(cfg, cam_deg=cam_deg)
    out = {}
    for name, wp in shapes.items():
        if any(name.startswith(e) for e in exclude):
            continue
        shape = wp.val() if hasattr(wp, "val") else wp
        v, f = tessellate(shape, tol)
        if len(f):
            out[name] = (v, f)
    return out


def build_scene(cfg: Cfg, lay: Layout, body: dict[str, Mesh], cam_deg: float | None = None,
                use_mechanism: bool = True) -> Scene:
    fixed, src = None, "stand-in platter + base block"
    if use_mechanism:
        try:
            fixed = mechanism_fixed(cfg, 0.0 if cam_deg is None else cam_deg)
            if fixed:
                src = "mechanism CAD (umbra.cad.mech_assembly.fixed_frame_shapes)"
        except Exception as exc:  # keep optics validation alive, but say so
            fixed, src = None, f"stand-in (mechanism CAD failed: {type(exc).__name__}: {exc})"
    if not fixed:
        fixed = standin_fixed()
    return Scene(lay, {k: (v[0], v[1]) for k, v in body.items()}, fixed, src)
