"""Mechanism + full-assembly figures (geometry-derived, flat shaded)."""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from . import renders as R
from .config import Cfg
from .layout import compute_layout

GREY = {"base_shell": 120.0, "deck": 150.0, "mid_plate": 135.0, "cam": 200.0, "turntable": 185.0,
        "rack_slider": 225.0, "idler_gear": 210.0, "crank_shaft": 205.0, "crank_knob": 170.0,
        "shutter_follower": 225.0, "shutter_vane": 95.0, "vane_shaft": 180.0}


def _mech_meshes(cfg: Cfg, cam_deg: float = 0.0, tol: float = 0.1) -> dict:
    from .cad import mech_assembly
    from .cad.sculpture import tessellate

    out = {}
    for name, wp in mech_assembly.fixed_frame_shapes(cfg, cam_deg=cam_deg).items():
        shape = wp.val() if hasattr(wp, "val") else wp
        v, f = tessellate(shape, tol)
        if len(f):
            out[name] = (v, f)
    return out


def _grey(name: str) -> float:
    if name.startswith("hw_"):
        return 235.0
    for k, g in GREY.items():
        if name.startswith(k):
            return g
    return 160.0


def mechanism_figures(cfg: Cfg, out_root, body: dict) -> dict:
    out = Path(out_root) / "renders"
    out.mkdir(parents=True, exist_ok=True)
    lay = compute_layout(cfg)
    mech = _mech_meshes(cfg, 0.0)
    sculpt = R.posed(body, lay.yaw["jared"], tint={"sculpture_cap": 70.0, "sculpture_plinth": 85.0,
                                                   "sculpture_lattice": 110.0})
    res = {}
    # 1. complete assembly, JARED state
    full = [(v, f, _grey(n)) for n, (v, f) in mech.items()] + sculpt
    img, _ = R.shaded_view(full, azimuth=38, elevation=24, px_per_mm=2.6)
    p = out / "assembly_overview.png"
    cv2.imwrite(str(p), R.label(img, "UMBRA MECHANICA - full assembly, JARED state (LED mast at left, screen side at right)", 0.7))
    res["assembly_overview"] = str(p)
    # 2. cutaway: deck, mid plate, shell walls and the platter disc removed, so the cam grooves,
    #    the gear train, the rack slider and the turntable pinion are visible
    def clip_below(v, f, z):
        keep = (v[f][:, :, 2] < z).all(axis=1)
        return v, f[keep]

    cut = []
    for n, (v, f) in mech.items():
        if n.startswith(("cam", "idler_gear", "crank_shaft", "crank_knob", "rack_slider", "shutter_follower",
                         "hw_follower_roller", "hw_bearing_cam", "hw_bearing_lower", "spacer")):
            cut.append((v, f, _grey(n)))
        elif n.startswith("turntable"):
            cut.append((*clip_below(v, f, -7.5), _grey(n)))            # hub + pinion without the platter
        elif n.startswith("base_shell"):
            cut.append((*clip_below(v, f, -46.0), 105.0))              # floor only
    views = []
    for az, el, txt in ((62.0, 58.0, "from above"), (-118.0, 20.0, "side view from the +Y / LED-side corner")):
        img, _ = R.shaded_view(cut, azimuth=az, elevation=el, px_per_mm=5.0)
        views.append(R.label(img, txt, 0.6))
    p = out / "mechanism_cutaway.png"
    cv2.imwrite(str(p), R.label(R.hstack(views), "Cutaway (deck, mid plate, shell walls and platter disc hidden): face cam with "
                                                 "its top groove, crank pinion z12 / idler z22 / cam gear z80, rack slider, "
                                                 "turntable pinion z16, shutter follower under the cam", 0.6))
    res["mechanism_cutaway"] = str(p)
    # 3. exploded view of the base stack (vertical offsets by part family)
    lift = {"base_shell": -40.0, "hw_bearing_cam": -18.0, "cam": 0.0, "idler_gear": 0.0, "crank_shaft": 30.0,
            "shutter_follower": -22.0, "mid_plate": 26.0, "rack_slider": 48.0, "spacer": 48.0,
            "hw_follower_roller": 40.0, "deck": 78.0, "hw_magnet_deck": 92.0, "turntable": 118.0,
            "hw_magnet_platter": 108.0, "hw_bearing_upper": 132.0, "hw_bearing_lower": 100.0,
            "hw_m8_nut": 150.0, "crank_knob": 105.0, "hw_m8_bolt": -70.0}
    parts = []
    for n, (v, f) in mech.items():
        if n.startswith(("rail", "mast", "screen", "shutter_vane", "vane_shaft", "hw_push_rod")):
            continue
        dz = next((d for k, d in lift.items() if n.startswith(k)), 0.0)
        parts.append((v + np.array([0, 0, dz]), f, _grey(n)))
    sc_up = [(v + np.array([0, 0, 175.0]), f, g) for v, f, g in sculpt]
    img, _ = R.shaded_view(parts + sc_up, azimuth=42, elevation=18, px_per_mm=2.4)
    p = out / "assembly_exploded.png"
    cv2.imwrite(str(p), R.label(img, "Exploded stack (bottom to top): base shell, cam + gears, mid plate, rack slider, "
                                     "deck + magnets, turntable, sculpture", 0.6))
    res["assembly_exploded"] = str(p)
    # 4. top view with the sculpture in the three states
    tops = []
    for state in ("jared", "vogler", "qr"):
        sc = R.posed(body, lay.yaw[state], tint={"sculpture_cap": 70.0, "sculpture_plinth": 100.0,
                                                 "sculpture_lattice": 40.0})
        img, _ = R.shaded_view([(v, f, _grey(n)) for n, (v, f) in mech.items()] + sc, azimuth=0.0, elevation=89.9,
                               px_per_mm=1.6)
        tops.append(R.label(img, f"top view, {state.upper()} (yaw {lay.yaw[state]:.0f} deg); LED at left", 0.6))
    p = out / "top_view_states.png"
    cv2.imwrite(str(p), R.vstack(tops))
    res["top_view_states"] = str(p)
    return res


def shadow_cycle_gif(cfg: Cfg, out_root, body: dict, step_deg: float = 4.0, px: float = 0.8) -> str:
    """Animated preview of one exhibition cycle: top view of the pose + simulated screen.

    The screen frame is the point-source shadow of the exported geometry at the
    cam-defined yaw, dimmed by the shutter-open fraction (closed shutter = dark screen).
    """
    import imageio.v2 as imageio

    from .mechanism import motion_program
    from .optics import default_grid, render_illumination
    from .scene import build_scene

    lay = compute_layout(cfg)
    prog = motion_program(cfg)
    scene = build_scene(cfg, lay, body)
    grid = default_grid(lay, px)
    fixed = scene.fixed_meshes(grid)
    frames = []
    for cam in np.arange(0.0, 360.0, step_deg):
        yaw = float(np.atleast_1d(prog.output_yaw_deg(np.array([cam])))[0])
        opn = float(np.atleast_1d(prog.shutter_open_fraction(np.array([cam])))[0])
        ill = render_illumination(scene.body_meshes(), yaw, lay, grid, None, static_meshes=fixed)
        img = (np.clip(0.06 + 0.94 * opn * ill, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)
        top, _ = R.shaded_view(R.posed(body, yaw, tint={"sculpture_cap": 70.0, "sculpture_plinth": 110.0,
                                                        "sculpture_lattice": 30.0}),
                               azimuth=0.0, elevation=89.9, px_per_mm=1.5,
                               bounds=(np.array([-100.0, -100.0, -1.0]), np.array([100.0, 100.0, 130.0])))
        h = max(img.shape[0], top.shape[0])
        canvas = np.full((h + 40, img.shape[1] + top.shape[1] + 30), 255, dtype=np.uint8)
        canvas[40:40 + top.shape[0], 10:10 + top.shape[1]] = top
        canvas[40:40 + img.shape[0], 20 + top.shape[1]:20 + top.shape[1] + img.shape[1]] = img
        state = "moving - shutter closed" if opn < 0.02 else ("shutter opening/closing" if opn < 0.98 else
                                                              {0.0: "JARED", 90.0: "VOGLER", 45.0: "QR"}.get(round(yaw, 1), ""))
        cv2.putText(canvas, f"cam {cam:5.1f} deg  crank turn {cam / 360 * prog.crank_to_cam_ratio:4.2f}  "
                            f"yaw {yaw:5.1f} deg  {state}", (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, 0, 1, cv2.LINE_AA)
        frames.append(canvas)
    p = Path(out_root) / "motion" / "shadow_cycle.gif"
    p.parent.mkdir(parents=True, exist_ok=True)
    imageio.mimsave(p, frames, duration=0.09, loop=0)
    return str(p)
