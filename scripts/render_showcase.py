"""Ray-traced showcase renders of the real geometry in each dwell state (Blender Cycles).

    python scripts/render_showcase.py                     # JARED and VOGLER, 4 views each
    python scripts/render_showcase.py --states qr --samples 96 --scale 0.5

What is rendered is the exported CAD (sculpture STLs at the state's yaw, the
mechanism placed at the cam angle of that dwell, shutter open), a matte card at
the screen distance and ONE small light (3 mm across) at the LED position inside
its snoot.  Blender's path tracer casts the shadow on the card from that
geometry; nothing is drawn onto the card.  Requires Blender >= 4.0 on PATH.

Outputs: outputs/renders/showcase/<state>_<view>.png and the composites
outputs/renders/showcase_<state>.png.
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np
import trimesh

from umbra.build import load_exported_meshes
from umbra.cad.mech_assembly import fixed_frame_shapes
from umbra.cad.sculpture import tessellate
from umbra.config import REPO_ROOT, load_config
from umbra.layout import compute_layout, rz
from umbra.materials import material_of
from umbra.mechanism import motion_program

OUT = REPO_ROOT / "outputs"
CACHE = OUT / "cache" / "showcase"
STATE_TITLE = {"jared": "JARED", "vogler": "VOGLER", "qr": "QR code"}

# cameras in the fixed frame (mm): name, location, target, lens (mm, 36 mm sensor), caption
VIEWS = [
    ("hero", (-140.0, -600.0, 330.0), (-25.0, 0.0, 45.0), 24.0,
     "Overview: LED (left), sculpture, card (right)"),
    ("viewer", (-640.0, -90.0, 175.0), (250.0, 0.0, 75.0), 38.0,
     "What a viewer sees: past the LED onto the card"),
    ("card", (-30.0, -175.0, 150.0), (250.0, 0.0, 82.0), 40.0,
     "The card close up"),
    ("sculpture", (-215.0, 205.0, 185.0), (0.0, 0.0, 62.0), 45.0,
     "The sculpture lit by the LED, from the other side"),
]


def dwell_cam(cfg, yaw: float) -> float:
    prog = motion_program(cfg)
    cams = np.arange(0.0, 360.0, 0.25)
    y = np.asarray(prog.output_yaw_deg(cams))
    op = np.asarray(prog.shutter_open_fraction(cams))
    sel = cams[(np.abs(y - yaw) < 1e-6) & (op > 0.999)]
    if len(sel) and sel.max() - sel.min() > 180:            # window wraps through 0
        return 0.0
    return float(0.5 * (sel.min() + sel.max()))


def export_state(cfg, state: str, outdir: Path) -> dict:
    """Write one PLY (metres) per material group for a state; return the scene description."""
    lay = compute_layout(cfg)
    yaw = lay.yaw[state]
    cam = dwell_cam(cfg, yaw)
    groups: dict[str, list] = {"black": [], "white": [], "metal": [], "alu": [], "card": []}
    for name, wp in fixed_frame_shapes(cfg, cam_deg=cam).items():
        if name.startswith("aperture_plate"):
            continue                                   # bare 2 x 2 mm-die LED: no aperture plate
        v, f = tessellate(wp.val() if hasattr(wp, "val") else wp, 0.05)
        if not len(f):
            continue
        if name.startswith("hw_heatsink"):
            g = "alu"
        elif name.startswith("hw_"):
            g = "metal"
        else:
            g = "black" if material_of(cfg, "mech_" + name) == "black_petg" else "white"
        groups[g].append(trimesh.Trimesh(v, f, process=False))
    R = rz(yaw)
    for name, (v, f, _) in load_exported_meshes(OUT).items():
        groups["black"].append(trimesh.Trimesh(v @ R.T, f, process=False))
    mc = cfg.mechanism
    table = float(mc.base.floor_top) - float(mc.base.floor_thickness) - float(mc.base.foot_h)
    card_bottom = table + 6.0
    card = trimesh.creation.box(extents=[float(mc.lighting.screen_card_t), 297.0, 210.0])
    card.apply_translation([lay.L2 + float(mc.lighting.screen_card_t) / 2, 0.0, card_bottom + 105.0])
    groups["card"].append(card)
    outdir.mkdir(parents=True, exist_ok=True)
    files = {}
    for g, meshes in groups.items():
        if not meshes:
            continue
        m = trimesh.util.concatenate(meshes)
        m.apply_scale(0.001)
        p = outdir / f"{g}.ply"
        m.export(p)
        files[g] = str(p)
    mm = lambda p: [x * 0.001 for x in p]
    return {"state": state, "yaw_deg": yaw, "cam_deg": cam, "meshes": files,
            "led": mm(lay.source), "led_radius": 0.5e-3 * float(cfg.optics.emitter.size),
            "table_z": table * 0.001, "views": [{"name": n, "location": mm(loc), "target": mm(tgt), "lens": lens}
                                                for n, loc, tgt, lens, _ in VIEWS]}


def compose(state: str, images: dict, outpath: Path, lay) -> None:
    """2 x 2 sheet with captions."""
    from PIL import Image, ImageDraw, ImageFont

    tiles = []
    font_path = REPO_ROOT / "assets" / "fonts" / "Inter-Bold.otf"
    f_cap = ImageFont.truetype(str(font_path), 26)
    f_title = ImageFont.truetype(str(font_path), 40)
    f_note = ImageFont.truetype(str(font_path), 22)
    for name, _, _, _, caption in VIEWS:
        im = Image.open(images[name]).convert("RGB")
        d = ImageDraw.Draw(im)
        d.rectangle([0, 0, im.width, 46], fill=(0, 0, 0))
        d.text((16, 9), caption, font=f_cap, fill=(235, 235, 235))
        tiles.append(im)
    w, h = tiles[0].size
    gap, head, foot = 12, 120, 60
    sheet = Image.new("RGB", (2 * w + 3 * gap, 2 * h + 3 * gap + head + foot), (12, 12, 12))
    for k, im in enumerate(tiles):
        sheet.paste(im, (gap + (k % 2) * (w + gap), head + gap + (k // 2) * (h + gap)))
    d = ImageDraw.Draw(sheet)
    d.text((gap + 8, 22), f"UMBRA MECHANICA - {STATE_TITLE[state]} dwell (turntable yaw {lay.yaw[state]:.0f} deg)",
           font=f_title, fill=(245, 245, 245))
    d.text((gap + 8, 74), "Path-traced render (Blender Cycles) of the exported CAD. One 3 mm light at the LED "
                          "position; the shadow on the card is cast by the geometry, not drawn.",
           font=f_note, fill=(190, 190, 190))
    d.text((gap + 8, sheet.height - foot + 16), f"LED 300 mm from the turntable axis, {lay.h_s:.0f} mm above the "
                                                f"platter; card {lay.L2:.0f} mm behind the axis. Black PETG sculpture, "
                                                f"white PLA+ mechanism.", font=f_note, fill=(190, 190, 190))
    sheet.save(outpath, optimize=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--states", nargs="+", default=["jared", "vogler"], choices=["jared", "vogler", "qr"])
    ap.add_argument("--samples", type=int, default=256)
    ap.add_argument("--scale", type=float, default=1.0, help="resolution scale (1.0 = 1400 x 900 per view)")
    ap.add_argument("--views", nargs="+", default=[v[0] for v in VIEWS])
    ap.add_argument("--haze", type=float, default=0.0, help="volume density (1/m) of a haze along the beam")
    args = ap.parse_args()
    blender = shutil.which("blender")
    if blender is None:
        print("Blender not found: install Blender >= 4.0 (e.g. `apt-get install blender`).")
        return 1
    cfg = load_config()
    lay = compute_layout(cfg)
    rdir = OUT / "renders" / "showcase"
    rdir.mkdir(parents=True, exist_ok=True)
    for state in args.states:
        t0 = time.time()
        scene = export_state(cfg, state, CACHE / state)
        scene["views"] = [v for v in scene["views"] if v["name"] in args.views]
        scene.update({"samples": args.samples, "resolution": [int(1400 * args.scale), int(900 * args.scale)],
                      "outdir": str(rdir), "prefix": state, "haze": args.haze})
        sj = CACHE / state / "scene.json"
        sj.write_text(json.dumps(scene, indent=1))
        subprocess.run([blender, "-b", "--factory-startup", "-P", str(REPO_ROOT / "scripts" / "blender_showcase.py"),
                        "--", str(sj)], check=True, stdout=subprocess.DEVNULL)
        images = {}
        for v in scene["views"]:
            p = rdir / f"{state}_{v['name']}.png"
            img = cv2.imread(str(p))
            img = cv2.fastNlMeansDenoisingColored(img, None, 4, 4, 7, 21)   # light cleanup of path-tracing noise
            cv2.imwrite(str(p), img)
            images[v["name"]] = p
        if len(images) == len(VIEWS):
            compose(state, images, OUT / "renders" / f"showcase_{state}.png", lay)
        print(f"[showcase] {state}: {len(images)} views in {time.time() - t0:.0f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
