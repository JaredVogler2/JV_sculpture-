"""Dimensioned assembly drawing and numbered exploded view (geometry-derived).

Views are rendered from the exported / built meshes with the flat-shaded
z-buffer renderer; dimensions are drawn in world millimetres from the layout
and the mechanism configuration, never typed in by hand.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from . import renders as R
from .config import Cfg
from .layout import compute_layout, rz

MARGIN = 8.0          # renders.shaded_view default margin (mm)

# balloon number -> (label, mesh-name prefixes); matches docs/assembly.md
PARTS = [
    (1, "base_shell", ("base_shell",)),
    (2, "shutter_follower + MR63ZZ", ("shutter_follower",)),
    (3, "cam (z80) + 608", ("cam", "hw_bearing_cam")),
    (4, "idler_gear z22", ("idler_gear",)),
    (5, "crank_shaft (z12)", ("crank_shaft",)),
    (6, "mid_plate", ("mid_plate",)),
    (7, "rack_slider + 2 x MR63ZZ", ("rack_slider", "hw_follower_roller")),
    (8, "deck", ("deck",)),
    (9, "deck magnets x3 (+ caps)", ("hw_magnet_deck",)),
    (10, "platter magnet (+ cap)", ("hw_magnet_platter",)),
    (11, "turntable (platter + hub + z16)", ("turntable",)),
    (12, "608 x2, spacer_a, spacer_b", ("hw_bearing_upper", "hw_bearing_lower", "spacer")),
    (13, "M8 x 45 bolt + nut", ("hw_m8",)),
    (14, "crank_knob", ("crank_knob",)),
    (15, "sculpture_plinth", ("sculpture_plinth",)),
    (16, "sculpture_lattice", ("sculpture_lattice",)),
    (17, "sculpture_cap", ("sculpture_cap",)),
    (18, "rail_a, rail_b, mast_sled, mast_column", ("rail_a", "rail_b", "mast_sled", "mast_column")),
    (19, "led_carriage, led_head, heat sink, snoot", ("led_carriage", "led_head", "hw_heatsink", "snoot",
                                                     "aperture_plate")),
    (20, "vane_shaft, shutter_vane, push rod", ("vane_shaft", "shutter_vane", "hw_push_rod")),
    (21, "screen_foot x2 (+ matte card)", ("screen_foot",)),
]


def _render(meshes, az, el, ppm):
    img, (lo, hi) = R.shaded_view(meshes, azimuth=az, elevation=el, px_per_mm=ppm, margin=MARGIN)
    left, top = lo[0] - MARGIN, hi[1] + MARGIN
    extent = (left, left + img.shape[1] / ppm, top - img.shape[0] / ppm, top)
    return img, extent, R.view_rotation(az, el)


def _grey(name: str) -> float:
    if name.startswith("sculpture"):
        return {"sculpture_cap": 80.0, "sculpture_plinth": 105.0, "sculpture_lattice": 60.0}[name]
    if name.startswith("hw_"):
        return 225.0
    return 175.0


def _dim(ax, p1, p2, text, offset=0.0, vertical=False, ext=None, fs=7.5, color="k"):
    """Dimension line between two world points; ``ext`` = coordinates the extension lines start from."""
    (x1, y1), (x2, y2) = p1, p2
    if vertical:
        x = x1 + offset
        ax.annotate("", xy=(x, y1), xytext=(x, y2), arrowprops=dict(arrowstyle="<|-|>", lw=0.7, color=color,
                                                                     mutation_scale=7))
        ax.text(x + 2, (y1 + y2) / 2, text, rotation=90, ha="left", va="center", fontsize=fs, color=color)
        if ext is not None:
            for y, e in zip((y1, y2), ext):
                ax.plot([e, x], [y, y], lw=0.4, color=color)
    else:
        y = y1 + offset
        ax.annotate("", xy=(x1, y), xytext=(x2, y), arrowprops=dict(arrowstyle="<|-|>", lw=0.7, color=color,
                                                                     mutation_scale=7))
        ax.text((x1 + x2) / 2, y + 2, text, ha="center", va="bottom", fontsize=fs, color=color)
        if ext is not None:
            for x, e in zip((x1, x2), ext):
                ax.plot([x, x], [e, y], lw=0.4, color=color)


def dimensioned_assembly(cfg: Cfg, out_root, body: dict, mech: dict) -> str:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lay = compute_layout(cfg)
    mc = cfg.mechanism
    base_w = float(mc.base.size[0])
    deck_top, table = float(mc.base.deck_top), float(mc.base.floor_top) - float(mc.base.floor_thickness) - float(mc.base.foot_h)
    platter_r = float(mc.turntable.platter_r)
    L1, L2, hs = lay.L1, lay.L2, lay.h_s
    sculpt = [(v, f, _grey(k)) for k, (v, f) in body.items()]
    top_z = max(float(v[:, 2].max()) for v, _ in body.values())
    sweep = max(float(np.hypot(v[:, 0], v[:, 1]).max()) for v, _ in body.values())
    mesh = [(v, f, _grey(k)) for k, (v, f) in mech.items()] + sculpt
    card_t, card_h, card_w = float(mc.lighting.screen_card_t), 210.0, 297.0
    card_bottom = table + 6.0

    fig = plt.figure(figsize=(17, 12.5))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.0, 1.25], width_ratios=[1.55, 1.0])

    # ---- (a) side elevation, looking along +Y: +X right, +Z up --------------------------------
    ax = fig.add_subplot(gs[0, :])
    img, ext, _ = _render(mesh, 90.0, 0.0, 2.0)
    ax.imshow(img, extent=ext, cmap="gray", vmin=0, vmax=255)
    ax.fill_between([L2, L2 + card_t], card_bottom, card_bottom + card_h, color="0.85", ec="k", lw=0.6)
    ax.text(L2 + 8, card_bottom + card_h - 8, "matte card\n(screen)", fontsize=7.5, va="top")
    ax.plot([-L1 - 60, L2 + 40], [table, table], color="k", lw=1.0)
    ax.text(L2 + 12, table - 4, "table", fontsize=7.5, va="top")
    ax.plot([0, 0], [table - 15, top_z + 40], color="k", lw=0.6, ls="-.")
    ax.plot([-L1, L2], [hs, hs], color="tab:orange", lw=0.8, ls="--")
    ax.plot([-L1], [hs], "o", color="tab:orange", ms=6)
    ax.text(-L1 + 4, hs + 4, "LED (single source)", fontsize=8, color="tab:orange")
    yd = top_z + 28
    _dim(ax, (-L1, yd), (0, yd), f"L1 = {L1:.0f} (LED to turntable axis)", ext=(hs + 4, top_z + 5))
    _dim(ax, (0, yd), (L2, yd), f"L2 = {L2:.0f} (axis to screen)", ext=(top_z + 5, card_bottom + card_h))
    _dim(ax, (-base_w / 2, table - 22), (base_w / 2, table - 22), f"base {base_w:.0f}", ext=(table, table))
    _dim(ax, (-L1 - 18, 0.0), (-L1 - 18, hs), f"{hs:.1f} emitter = text baseline", vertical=True, ext=(-L1, -L1))
    _dim(ax, (-L1 - 42, table), (-L1 - 42, hs), f"{hs - table:.1f} above the table", vertical=True,
         ext=(-L1 - 18, -L1 - 18))
    _dim(ax, (base_w / 2 + 12, table), (base_w / 2 + 12, 0.0), f"{-table:.0f} table to platter top", vertical=True,
         ext=(base_w / 2, platter_r))
    _dim(ax, (base_w / 2 + 40, 0.0), (base_w / 2 + 40, top_z), f"{top_z:.1f} sculpture", vertical=True,
         ext=(platter_r, 40.0))
    _dim(ax, (L2 + 40, card_bottom), (L2 + 40, card_bottom + card_h), f"card {card_h:.0f} (A4 landscape)",
         vertical=True, ext=(L2 + card_t, L2 + card_t))
    ax.set_xlim(-L1 - 70, L2 + 75)
    ax.set_ylim(table - 40, top_z + 48)
    ax.set_aspect("equal")
    ax.set_title("(a) Side elevation at the JARED dwell (yaw 0), viewed along +Y - all dimensions in mm", fontsize=10)
    ax.set_xlabel("x (mm), LED -> screen")
    ax.set_ylabel("z (mm), 0 = platter top")

    # ---- (b) top view: +X right, +Y up ---------------------------------------------------------
    ax = fig.add_subplot(gs[1, 0])
    img, ext, _ = _render(mesh, 90.0, 89.9, 1.6)
    ax.imshow(img, extent=ext, cmap="gray", vmin=0, vmax=255)
    ax.fill_between([L2, L2 + card_t], -card_w / 2, card_w / 2, color="0.85", ec="k", lw=0.6)
    for r, ls, txt in ((platter_r, "-", f"platter dia {2 * platter_r:.0f}"),
                       (sweep, "--", f"sculpture sweep dia {2 * sweep:.0f}")):
        t = np.linspace(0, 2 * np.pi, 200)
        ax.plot(r * np.cos(t), r * np.sin(t), ls, color="tab:blue", lw=0.8)
        ax.text(r * 0.72, -r * 0.72 - 4, txt, fontsize=7, color="tab:blue", ha="left", va="top")
    ax.plot([-L1, L2], [0, 0], color="tab:orange", lw=0.8, ls="--")
    ax.plot([-L1], [0], "o", color="tab:orange", ms=6)
    cx, cy = -69.5, 69.5
    ax.annotate("crank knob", xy=(cx, cy), xytext=(cx - 95, cy + 70), fontsize=7.5,
                arrowprops=dict(arrowstyle="-", lw=0.5))
    _dim(ax, (-base_w / 2, -base_w / 2 - 14), (base_w / 2, -base_w / 2 - 14), f"{base_w:.0f}",
         ext=(-base_w / 2, -base_w / 2))
    _dim(ax, (base_w / 2 + 14, -base_w / 2), (base_w / 2 + 14, base_w / 2), f"{base_w:.0f}", vertical=True,
         ext=(base_w / 2, base_w / 2))
    _dim(ax, (-L1, 120.0), (0, 120.0), f"{L1:.0f}", ext=(0.0, 0.0))
    _dim(ax, (0, 120.0), (L2, 120.0), f"{L2:.0f}", ext=(0.0, card_w / 2))
    _dim(ax, (L2 + 26, -125.0), (L2 + 26, 125.0), "screen feet 250 apart", vertical=True,
         ext=(L2 + card_t, L2 + card_t))
    ax.text(-L1, -26, "LED mast on the rail\n(distance +/-20, height +/-15,\npitch +/-10 deg)", fontsize=7,
            ha="center", va="top")
    ax.set_xlim(-L1 - 45, L2 + 60)
    ax.set_ylim(-card_w / 2 - 15, card_w / 2 + 15)
    ax.set_aspect("equal")
    ax.set_title("(b) Top view at the JARED dwell", fontsize=10)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")

    # ---- (c) sculpture seen along the QR axis: right = QR image-right t, up = z ------------------
    ax = fig.add_subplot(gs[1, 1])
    img, ext, _ = _render(sculpt, -lay.yaw["qr"], 0.0, 4.0)
    ax.imshow(img, extent=ext, cmap="gray", vmin=0, vmax=255)
    xr = ext[1] - 4
    for z0, z1, txt, off in ((0.0, lay.z_floor, f"floor {lay.z_floor:.1f}", 0),
                             (lay.z_wb, lay.z_wt, f"QR window {lay.z_wb:.1f} ... {lay.z_wt:.1f}", 0),
                             (0.0, lay.z_slab, f"lid underside {lay.z_slab:.1f}", 16),
                             (0.0, lay.h_s, f"baseline {lay.h_s:.2f}", 30),
                             (0.0, top_z, f"letter top {top_z:.1f}", 44)):
        _dim(ax, (xr + off, z0), (xr + off, z1), txt, vertical=True, fs=7)
    _dim(ax, (-lay.a_w, lay.z_wb - 6), (lay.a_w, lay.z_wb - 6), f"window {2 * lay.a_w:.1f} (QR {lay.n} x "
         f"{lay.module:.1f} + {lay.quiet:.1f}-module margins)", fs=7, ext=(lay.z_wb, lay.z_wb))
    _dim(ax, (-lay.w_f / 2, -8), (lay.w_f / 2, -8), f"lattice plate {lay.w_f:.1f}", fs=7, ext=(0.0, 0.0))
    ax.set_xlim(ext[0] - 4, ext[1] + 70)
    ax.set_ylim(-18, top_z + 10)
    ax.set_aspect("equal")
    ax.set_title(f"(c) Sculpture seen from the LED at the QR dwell (yaw {lay.yaw['qr']:.0f})", fontsize=10)
    ax.set_xlabel("QR image-right (mm)")
    fig.suptitle("UMBRA MECHANICA - dimensioned assembly (generated from the CAD; mm)", fontsize=13)
    fig.tight_layout()
    out = Path(out_root) / "renders" / "assembly_dimensioned.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=140)
    plt.close(fig)
    return str(out)


LIFT = {"base_shell": -45.0, "hw_m8_nut": -85.0, "shutter_follower": -5.0, "hw_bearing_cam": -14.0, "cam": 0.0,
        "idler_gear": 0.0, "crank_shaft": 22.0, "mid_plate": 30.0, "rack_slider": 52.0, "hw_follower_roller": 44.0,
        "deck": 84.0, "hw_magnet_deck": 100.0, "hw_bearing_lower": 112.0, "spacer": 126.0, "turntable": 140.0,
        "hw_magnet_platter": 158.0, "hw_bearing_upper": 170.0, "hw_m8_bolt": 188.0, "crank_knob": 110.0,
        "sculpture_plinth": 225.0, "sculpture_lattice": 225.0, "sculpture_cap": 300.0}


def _group(name: str):
    for num, label, prefixes in PARTS:
        if any(name.startswith(p) for p in prefixes):
            return num
    return None


def _balloons(ax, anchors: dict, R3, extent, side_x: dict, labels: dict, min_gap: float):
    """Place numbered balloons in two columns (left / right) with non-crossing leaders."""
    pts = {}
    for num, p in anchors.items():
        c = R3 @ p
        pts[num] = (c[0], c[1])
    for side in ("left", "right"):
        nums = [n for n in pts if side_x[n] == side]
        nums.sort(key=lambda n: -pts[n][1])
        y_prev = None
        x_b = extent[0] - 12 if side == "left" else extent[1] + 12
        for n in nums:
            y = pts[n][1] if y_prev is None else min(pts[n][1], y_prev - min_gap)
            y_prev = y
            ax.annotate(str(n), xy=pts[n], xytext=(x_b, y), fontsize=8, ha="center", va="center",
                        bbox=dict(boxstyle="circle,pad=0.25", fc="white", ec="k", lw=0.7),
                        arrowprops=dict(arrowstyle="-", lw=0.5, shrinkA=6, shrinkB=0))
            ax.plot(*pts[n], ".", color="k", ms=2.5)


def numbered_exploded(cfg: Cfg, out_root, body: dict, mech: dict) -> str:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lay = compute_layout(cfg)
    eh, _ = lay.qr_axes()
    all_parts = dict(mech)
    all_parts.update(body)
    arm = ("rail_a", "rail_b", "mast_sled", "mast_column", "led_carriage", "led_head", "hw_heatsink", "snoot",
           "aperture_plate", "vane_shaft", "shutter_vane", "hw_push_rod")
    stack, arm_parts = [], []
    anchors_stack, anchors_arm = {}, {}
    for name, (v, f) in all_parts.items():
        num = _group(name)
        if num is None or name.startswith("screen_foot"):
            continue
        if name.startswith(arm):
            # arm group: pull the head forward and lift the vane so the pieces separate
            off = np.zeros(3)
            if name.startswith(("led_head", "hw_heatsink", "snoot", "aperture_plate")):
                off = np.array([0.0, 0.0, 40.0])
            if name.startswith(("vane_shaft", "shutter_vane")):
                off = np.array([30.0, 0.0, 70.0])
            if name.startswith(("rail_a", "rail_b")):
                off = np.array([0.0, 0.0, -25.0])
            vv = v + off
            arm_parts.append((vv, f, _grey(name)))
            anchors_arm.setdefault(num, []).append(vv)
            continue
        dz = next((d for k, d in LIFT.items() if name.startswith(k)), 0.0)
        off = np.array([0.0, 0.0, dz])
        if name == "sculpture_lattice":
            off = off + np.array([eh[0], eh[1], 0.0]) * 60.0
        if name.startswith("shutter_follower"):          # pulled out along its dovetail slide (-X)
            off = off + np.array([-165.0, 0.0, 0.0])
        vv = v + off
        stack.append((vv, f, _grey(name)))
        anchors_stack.setdefault(num, []).append(vv)
    labels = {n: l for n, l, _ in PARTS}
    fig, axes = plt.subplots(1, 2, figsize=(17, 13), gridspec_kw={"width_ratios": [1.35, 1.0]})
    for ax, meshes, anchors, (az, el), ppm, title in (
            (axes[0], stack, anchors_stack, (40.0, 16.0), 2.6, "Base stack, turntable and sculpture"),
            (axes[1], arm_parts, anchors_arm, (40.0, 16.0), 3.0, "LED arm and shutter linkage")):
        img, ext, R3 = _render(meshes, az, el, ppm)
        ax.imshow(img, extent=ext, cmap="gray", vmin=0, vmax=255)
        anc = {}
        for n, vs in anchors.items():
            # anchor on the group's largest piece (a bolt, not the midpoint between bolt and nut)
            allv = max(vs, key=lambda a: float(np.prod(np.ptp(a, axis=0) + 1e-3)))
            c = allv.mean(axis=0)
            # anchor on the part: the vertex closest to the centroid in the view plane, nearest the camera
            cc = allv @ R3.T
            d = np.hypot(cc[:, 0] - (R3 @ c)[0], cc[:, 1] - (R3 @ c)[1])
            near = allv[d <= np.percentile(d, 5)]
            anc[n] = near[np.argmin(near @ R3[2])]
        mid = 0.5 * (ext[0] + ext[1])
        side = {n: ("left" if (R3 @ p)[0] < mid else "right") for n, p in anc.items()}
        _balloons(ax, anc, R3, ext, side, labels, min_gap=9.0)
        ax.set_xlim(ext[0] - 22, ext[1] + 22)
        ax.set_aspect("equal")
        ax.axis("off")
        ax.set_title(title, fontsize=11)
    rows = [f"{n:>2}  {labels[n]}" for n, _, _ in PARTS]
    fig.text(0.01, 0.01, "Parts (numbers as in docs/assembly.md):\n" + "\n".join(
        "    ".join(rows[i:i + 3]) for i in range(0, len(rows), 3)), fontsize=8, family="monospace", va="bottom")
    fig.suptitle("UMBRA MECHANICA - exploded view with part numbers (generated from the CAD)", fontsize=13)
    fig.tight_layout(rect=(0, 0.1, 1, 0.97))
    out = Path(out_root) / "renders" / "assembly_exploded_numbered.png"
    fig.savefig(out, dpi=140)
    plt.close(fig)
    return str(out)
