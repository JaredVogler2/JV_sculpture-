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
    _cull_cache: dict = field(default_factory=dict, repr=False)

    def body_meshes(self) -> list[Mesh]:
        return list(self.body.values())

    def fixed_meshes(self, grid=None, margin: float = 20.0) -> list[Mesh]:
        """Fixed-frame meshes; with ``grid`` only the triangles that can reach that raster.

        The cull uses the nominal point source and a generous margin so that the
        perturbed / finite-emitter renders see the same triangles.
        """
        if grid is None:
            return list(self.fixed.values())
        key = (grid.u_min, grid.v_max, grid.px, grid.width, grid.height, self.lay.L2)
        if key not in self._cull_cache:
            from .optics import project

            out = []
            u0, u1 = grid.u_min - margin, grid.u_min + grid.width * grid.px + margin
            v1, v0 = grid.v_max + margin, grid.v_max - grid.height * grid.px - margin
            for v, f in self.fixed.values():
                u, w = project(v, 0.0, self.lay)
                tu, tv = u[f], w[f]
                keep = (tu.max(1) >= u0) & (tu.min(1) <= u1) & (tv.max(1) >= v0) & (tv.min(1) <= v1)
                if keep.any():
                    out.append((v, f[keep]))
            self._cull_cache[key] = out
        return self._cull_cache[key]


def standin_fixed(platter_radius: float = 60.0, platter_thickness: float = 6.0,
                  base: float = 170.0, base_height: float = 44.0) -> dict[str, Mesh]:
    import trimesh

    platter = trimesh.creation.cylinder(radius=platter_radius, height=platter_thickness, sections=128)
    platter.apply_translation([0, 0, -platter_thickness / 2])
    block = trimesh.creation.box(extents=[base, base, base_height])
    block.apply_translation([0, 0, -platter_thickness - base_height / 2])
    return {"standin_platter": (np.asarray(platter.vertices), np.asarray(platter.faces)),
            "standin_base": (np.asarray(block.vertices), np.asarray(block.faces))}


LED_HEAD_KEEPOUT = 45.0   # mm in front of the emitter: lamp head geometry is not shadow-cast here


def mechanism_fixed(cfg: Cfg, cam_deg: float = 0.0, tol: float = 0.15,
                    exclude=("sculpture",)) -> dict[str, Mesh] | None:
    """Tessellated mechanism parts in the fixed frame (None if the CAD is unavailable).

    Triangles within LED_HEAD_KEEPOUT of the emitter plane (mast head, heat sink,
    aperture holder, shutter vane) are dropped: the emitter model *is* the lamp
    head's opening, and the vane / baffle clearance from the light cone is
    verified analytically in the motion report instead.
    """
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
            near = -float(cfg.optics.source_distance) + LED_HEAD_KEEPOUT
            f = f[(v[f][:, :, 0] > near).all(axis=1)]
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
