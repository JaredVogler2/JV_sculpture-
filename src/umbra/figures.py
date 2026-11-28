"""Figure generation: orthographic views, state panels, optical layout, exploded view."""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from . import renders as R
from .build import load_exported_meshes
from .config import Cfg
from .layout import compute_layout, rz
from .optics import camera_image, default_grid, render_illumination
from .scene import build_scene

TINT = {"sculpture_cap": 150.0, "sculpture_plinth": 175.0, "sculpture_lattice": 215.0}


def _body(out_root) -> dict:
    return {k: (v[0], v[1]) for k, v in load_exported_meshes(out_root).items()}


def orthographic_views(cfg: Cfg, out_root, body=None) -> Path:
    body = body or _body(out_root)
    # the light travels along body direction (cos yaw, -sin yaw): camera azimuth = -yaw
    views = [("seen from the LED, JARED state (yaw 0)", 0, 0), ("seen from the LED, VOGLER state (yaw 90)", -90, 0),
             ("seen from the LED, QR state (yaw 45)", -45, 0), ("top (body frame, +x right)", 90, 89.9),
             ("isometric", -62, 26)]
    imgs = []
    for name, az, el in views:
        img, _ = R.shaded_view(R.posed(body, 0.0, tint=TINT), az, el, px_per_mm=4.0)
        imgs.append(R.label(img, name, 0.7))
    out = Path(out_root) / "renders" / "sculpture_orthographic.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), R.vstack([R.hstack(imgs[:3]), R.hstack(imgs[3:])]))
    return out


def state_panels(cfg: Cfg, out_root, body=None, scene=None) -> Path:
    """For each state: CAD view from the LED side | simulated shadow on the screen."""
    lay = compute_layout(cfg)
    body = body or _body(out_root)
    scene = scene or build_scene(cfg, lay, body)
    grid = default_grid(lay, 0.3)
    em = dict(cfg.optics.emitter)
    rows = []
    for state in ("jared", "vogler", "qr"):
        fixed = [(v, f, 120.0) for v, f in scene.fixed_meshes()]
        cad, _ = R.shaded_view(R.posed(body, lay.yaw[state], tint=TINT) + fixed, azimuth=12.0, elevation=14.0,
                               px_per_mm=3.0)
        ill = render_illumination(scene.body_meshes(), lay.yaw[state], lay, grid, em,
                                  static_meshes=scene.fixed_meshes())
        shadow = camera_image(ill, lay, grid, ambient=float(cfg.optics.ambient))
        shadow = cv2.resize(shadow, None, fx=0.75, fy=0.75, interpolation=cv2.INTER_AREA)
        rows.append(R.hstack([R.label(cad, f"{state.upper()} state: CAD geometry at yaw {lay.yaw[state]:.0f} deg "
                                           f"(view from the LED side)", 0.6),
                              R.label(shadow, "simulated shadow on the screen (finite emitter, forward model)", 0.6)]))
    out = Path(out_root) / "renders" / "three_states.png"
    cv2.imwrite(str(out), R.vstack(rows))
    return out


def exploded_sculpture(cfg: Cfg, out_root, body=None) -> Path:
    lay = compute_layout(cfg)
    body = body or _body(out_root)
    eh, _ = lay.qr_axes()
    shift = {"sculpture_cap": np.array([0, 0, 45.0]), "sculpture_plinth": np.zeros(3),
             "sculpture_lattice": np.array([eh[0] * 45, eh[1] * 45, 0.0])}
    meshes = [(v + shift[k], f, TINT[k]) for k, (v, f) in body.items()]
    img, (lo, hi) = R.shaded_view(meshes, azimuth=118, elevation=24, px_per_mm=4.0)
    img = R.label(img, "Sculpture, exploded: (1) cap = lid + letter cells  (2) plinth shell  (3) QR lattice plate "
                       "- 4 x M3x10 countersunk screws", 0.6)
    out = Path(out_root) / "renders" / "sculpture_exploded.png"
    cv2.imwrite(str(out), img)
    return out


def optical_layout(cfg: Cfg, out_root) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lay = compute_layout(cfg)
    fig, axes = plt.subplots(1, 3, figsize=(16, 5.2), sharey=True)
    plinth = np.array(lay.plinth.exterior.coords)
    for ax, state in zip(axes, ("jared", "vogler", "qr")):
        Rm = rz(lay.yaw[state])[:2, :2]
        p = plinth @ Rm.T
        ax.fill(p[:, 0], p[:, 1], color="0.25", alpha=0.85, label="plinth footprint")
        eh, th = lay.qr_axes()
        plate = np.array([lay.e_f * eh - lay.w_f / 2 * th, lay.e_f * eh + lay.w_f / 2 * th]) @ Rm.T
        ax.plot(plate[:, 0], plate[:, 1], color="tab:red", lw=3, label="QR lattice plate")
        ridge = np.array([-71.0 * eh, 71.0 * eh]) @ Rm.T
        ax.plot(ridge[:, 0], ridge[:, 1], color="tab:blue", lw=2, ls="--", label="letter ridge")
        ax.plot(-lay.L1, 0, "o", color="orange", ms=9, label="LED")
        ax.plot([lay.L2, lay.L2], [-170, 170], color="k", lw=3, label="screen")
        ext = np.array([[p[:, 1].min(), p[:, 1].max()]]).ravel()
        for y in ext:
            k = np.argmin(np.abs(p[:, 1] - y))
            ax.plot([-lay.L1, lay.L2], [0, p[k, 1] * (lay.L1 + lay.L2) / (lay.L1 + p[k, 0])], color="orange", lw=0.6)
        if state == "qr":
            for sgn in (-1, 1):
                ax.plot([-lay.L1, lay.L2], [0, sgn * lay.a_w * (lay.L1 + lay.L2) / (lay.L1 + lay.e_L)],
                        color="tab:red", lw=0.8)
        circ = plt.Circle((0, 0), 60, fill=False, color="0.5", lw=1)
        ax.add_patch(circ)
        ax.set_title(f"{state.upper()} state - yaw {lay.yaw[state]:.0f} deg (top view, mm)")
        ax.set_aspect("equal")
        ax.set_xlim(-lay.L1 - 25, lay.L2 + 25)
        ax.set_ylim(-175, 175)
        ax.set_xlabel("x (LED -> screen)")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("y  (image u = -y)")
    axes[0].legend(loc="lower left", fontsize=8)
    fig.suptitle(f"Optical layout: L1 = {lay.L1:.0f} mm, L2 = {lay.L2:.0f} mm, emitter height = baseline = "
                 f"{lay.h_s:.1f} mm above the platter, emitter {cfg.optics.emitter.size} mm", fontsize=11)
    fig.tight_layout()
    out = Path(out_root) / "renders" / "optical_layout_top.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130)
    plt.close(fig)
    return out


def render_all(cfg: Cfg, out_root="outputs") -> dict:
    body = _body(out_root)
    res = {"orthographic": str(orthographic_views(cfg, out_root, body)),
           "three_states": str(state_panels(cfg, out_root, body)),
           "exploded_sculpture": str(exploded_sculpture(cfg, out_root, body)),
           "optical_layout": str(optical_layout(cfg, out_root))}
    try:
        from .figures_mech import mechanism_figures

        res.update(mechanism_figures(cfg, out_root, body))
        from .drawings import dimensioned_assembly, numbered_exploded
        from .figures_mech import _mech_meshes, shadow_cycle_gif

        mech = _mech_meshes(cfg, 0.0)
        res["assembly_dimensioned"] = dimensioned_assembly(cfg, out_root, body, mech)
        res["assembly_exploded_numbered"] = numbered_exploded(cfg, out_root, body, mech)
        res["shadow_cycle_gif"] = shadow_cycle_gif(cfg, out_root, body)
    except ImportError:
        res["mechanism_figures"] = "not available"
    return res
