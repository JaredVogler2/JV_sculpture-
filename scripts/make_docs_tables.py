"""Generate docs/print_settings.md and docs/bill_of_materials.csv from the manifests
and the slicer report, so the documents never drift from the exported files.

    python scripts/make_docs_tables.py
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

from umbra.config import REPO_ROOT, load_config
from umbra.validate import manifest_parts

OUT = REPO_ROOT / "outputs"
DOCS = REPO_ROOT / "docs"

SCULPTURE_SETTINGS = {
    "sculpture_cap": ("0.20", "3", "15 % gyroid", "organic / tree supports from the build plate under letter "
                      "overhangs (E bars, bowls of R G D, hook of J); remove with pliers", "none"),
    "sculpture_plinth": ("0.20", "3", "20 % gyroid", "none - no bridges", "3 mm optional"),
    "sculpture_lattice": ("0.16", "2 + thin walls (Arachne)", "100 % rectilinear", "none", "none"),
}

HARDWARE = [
    # item, qty, specification, alternative, est. unit price EUR (estimate, not verified), used for
    ("Ball bearing 608 (8 x 22 x 7), 2RS or ZZ", 3, "ABEC-1 skate bearing is sufficient", "printed bushing ring (higher friction: detent dead band grows)", 0.8, "turntable hub (2), cam (1)"),
    ("Ball bearing MR63ZZ (3 x 6 x 2.5)", 3, "miniature flanged-less", "6 mm brass tube spacer on the same screw", 0.7, "cam follower rollers"),
    ("Hex bolt M8 x 45 fully threaded (ISO 4017) + M8 nut", 1, "steel, zinc plated", "M8 threaded rod + 2 nuts", 0.6, "dead shaft of turntable and cam"),
    ("Disc magnet 12.7 x 3.175 mm, axially magnetised (N35-N52)", 4, "owner's stock", "-", 0.0, "3 deck detents + 1 platter"),
    ("M3 x 40 countersunk screw + M3 nut", 6, "ISO 10642 / DIN 965", "M3 x 45 with washer", 0.15, "deck / mid plate / base stack"),
    ("M3 x 6 countersunk screw", 6, "thread-forming into PLA pilot", "M3 x 8 shortened", 0.05, "deck magnet caps"),
    ("M3 x 5 countersunk screw", 2, "or M3 x 6 shortened by 1 mm", "-", 0.05, "platter magnet cap"),
    ("M3 x 16 button head screw", 1, "ISO 7380", "M3 x 16 cap screw", 0.08, "turntable follower roller axle"),
    ("M3 x 8 button head screw", 1, "ISO 7380", "-", 0.08, "shutter follower roller axle"),
    ("M3 x 12 cap screw", 3, "ISO 4762", "-", 0.08, "knob (1), sculpture to platter (2)"),
    ("M3 nut (in addition to the nuts listed with screws above/below)", 8, "ISO 4032", "-", 0.03, "push rod (4), rail to base (2), sculpture mount under the platter (2)"),
    ("Dowel pin dia 4 x 8 mm", 2, "steel h6 or cut from 4 mm rod", "printed pin dia 3.9", 0.1, "sculpture yaw key on the platter"),
    ("M3 x 10 countersunk screw", 6, "ISO 10642", "-", 0.05, "lid to plinth bosses (4), rail to base (2)"),
    ("M3 threaded rod, 200 mm", 1, "steel or brass", "2 mm steel wire + clevis", 0.8, "shutter push rod"),
    ("M3 x 6 countersunk + nut", 2, "", "-", 0.08, "rail lap joint"),
    ("M3 x 20 screw + nut", 6, "ISO 4762", "-", 0.1, "sled clamp (2), snoot + heat sink + head (4)"),
    ("M3 x 10 screw (thread-forming)", 3, "", "-", 0.05, "column socket (2), vane hub (1)"),
    ("M4 x 25 screw + nut", 1, "", "-", 0.15, "LED carriage pinch clamp"),
    ("M3 x 50 screw + nut", 1, "", "-", 0.2, "LED head pitch hinge"),
    ("White power LED on 20 mm star MCPCB, 2 x 2 mm die class", 1, "Cree XM-L2 / XP-L or Luminus SST-40, 5000-6500 K; run at 350 mA", "any LED whose apparent source is 2.3-3.4 mm, or diffuser + 3.0 mm metal aperture", 5.0, "the single light source"),
    ("Aluminium plate 50 x 50 x 3 mm", 1, "drilled 4 x dia 3.4 on a 40 mm square", "20-30 mm star heat sink", 1.5, "LED heat sink"),
    ("Thermal pad or thermal adhesive, 20 x 20 mm", 1, "", "thermal paste + the two star screws", 0.5, "star to plate"),
    ("Power resistor 5.6 ohm, 2 W", 1, "metal oxide / wirewound", "2 x 12 ohm 1 W in parallel, or a 350 mA constant-current module", 0.5, "LED current limit from 5 V"),
    ("USB-A lead (cut) or USB-C 5 V trigger lead, inline rocker switch", 1, ">= 0.5 A source", "enclosed commercial USB power bank", 3.0, "power"),
    ("Hook-up wire 24-26 AWG silicone, red/black, 0.5 m each", 1, "", "-", 0.5, "LED wiring"),
    ("Aperture plate, 0.3-0.5 mm aluminium or brass, 24.8 x 32 mm, hole 3.0 mm", 1, "matte black; only if the LED's apparent source is outside 2.3-3.4 mm", "set of 2.0 / 2.6 / 3.0 / 3.6 mm", 0.5, "defines the source size (with diffuser)"),
    ("PTFE tape or 1 mm opal film", 1, "diffuser behind the aperture", "-", 0.2, "only with an aperture plate"),
    ("Rubber foot dia 12 x 3 mm, self-adhesive", 4, "", "-", 0.1, "base"),
    ("Matte white card / foam board A4, 5 mm", 1, "or a matte white wall", "-", 1.0, "screen"),
    ("Plastic-safe grease (PTFE / silicone)", 1, "a few drops", "-", 1.0, "cam grooves, rack, slider rib"),
    ("NFC tag NTAG213 on ferrite (anti-metal) sticker, dia 25 mm", 1, "OPTIONAL backup, never counted as a QR pass", "-", 0.5, "opens the same URL; keep >= 40 mm from the magnets"),
]


def main() -> None:
    cfg = load_config()
    recs = manifest_parts(OUT)
    sl = json.loads((OUT / "validation" / "slicing_report.json").read_text()) if (OUT / "validation" / "slicing_report.json").exists() else {"parts": {}}
    plates = json.loads((OUT / "production" / "print_plates.json").read_text()) if (OUT / "production" / "print_plates.json").exists() else {}
    lines = ["# Print settings (generated by scripts/make_docs_tables.py)", "",
             "Material: black PLA+ for every printed part (PETG recommended for `led_head` and `snoot` if the LED is",
             "driven above 350 mA). Nozzle 0.4 mm, extrusion width 0.45 mm, 210 / 60 C, part cooling 100 % after",
             "layer 3, perimeter generator Arachne, elephant-foot compensation 0.15 mm. Bed 180 x 180 x 180 mm:",
             f"every part fits in its documented orientation (largest footprint "
             f"{plates.get('largest_footprint', {}).get('part', '?')} {plates.get('largest_footprint', {}).get('mm', '?')} mm, "
             f"tallest {plates.get('tallest_part', {}).get('part', '?')} {plates.get('tallest_part', {}).get('mm', '?')} mm); "
             "no split variant is needed. A plate layout is in",
             "`outputs/renders/print_plates.png` / `outputs/production/print_plates.json`.", "",
             f"Slicer evidence: {sl.get('slicer', 'NOT SLICED')}, generic Marlin profile. Filament mass is read from the",
             "generated toolpaths; times depend on machine speed limits and are indicative only (a tuned printer is",
             "2-3 x faster).", "",
             "## Optical parts", "",
             "| File | Qty | Print size (mm) | Orientation | Layer | Perimeters | Infill | Supports | Brim | Sliced mass | Sliced time |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in recs:
        if r["group"] != "sculpture":
            continue
        s = sl["parts"].get(r["name"], {})
        lay, per, inf, sup, brim = SCULPTURE_SETTINGS[r["name"]]
        bb = r["bbox_print_mm"]
        lines.append(f"| `outputs/stl/{r['name']}.stl` | {r['quantity']} | {bb[0]:.1f} x {bb[1]:.1f} x {bb[2]:.1f} | "
                     f"{r['print'].get('orientation', '')} | {lay} | {per} | {inf} | {sup} | {brim} | "
                     f"{s.get('filament_used_g', '-')} g | {s.get('estimated_time', '-')} |")
    lines += ["",
              "Lattice plate notes: print the source-facing face on the bed (as exported); the openings widen upwards by",
              "the ray angle (<= 10 deg), so nothing overhangs. Use 0.16 mm layers, slow outer walls (<= 30 mm/s), no",
              "ironing. The 0.45 mm finder ties and 0.6 mm ties print as single / double Arachne extrusions; the slicer",
              f"check found a toolpath on every tie ({json.dumps(sl.get('tie_toolpath_check', {}).get('max_distance_tie_centre_to_toolpath_mm', {}))} "
              "mm worst distance from tie centre line to the nearest extrusion). Print `outputs/prototypes/optical_coupon.stl`",
              "first and adjust `qr.tie_width_fine` to the thinnest tie that survives.", "",
              "Post-processing: remove supports from the cap; clear strings from the lattice openings with a needle (do not",
              "sand the plate faces); no paint on optical edges. Keep grease away from all three optical parts.", "",
              "## Mechanism, LED arm and coupons", "",
              "| File | Qty | Print size (mm) | Orientation | Supports / bridges | Settings | Sliced mass | Sliced time | Slicer warning |",
              "|---|---|---|---|---|---|---|---|---|"]
    for r in recs:
        if r["group"] != "mechanism":
            continue
        s = sl["parts"].get(r["name"], {})
        bb = r["bbox_print_mm"] or [0, 0, 0]
        warn = "; ".join(w.split("|")[2].strip() for w in s.get("warnings", []) if w.count("|") >= 2) or "-"
        lines.append(f"| `outputs/stl/{r['name']}.stl` | {r['quantity']} | {bb[0]:.0f} x {bb[1]:.0f} x {bb[2]:.1f} | "
                     f"{r['print'].get('orientation') or ''} | {r['print'].get('supports') or ''} | "
                     f"{r['print'].get('notes') or ''} | {s.get('filament_used_g', '-')} g | "
                     f"{s.get('estimated_time', '-')} | {warn} |")
    tot = sl.get("production_filament_total_g")
    lines += ["",
              f"Total filament for one set of every file in `outputs/stl` (incl. coupons and both screen feet): "
              f"**{tot} g** as sliced.", "",
              "Slicer warnings are PrusaSlicer's own stability hints (short bearing-pocket and window bridges that were",
              "designed as bridges). They were left unsupported on purpose; if your printer bridges 25 mm poorly, enable",
              "\"supports on build plate only\" for the flagged parts.", "",
              "## Bench prototypes", "",
              "| File | Purpose | Sliced mass | Sliced time |", "|---|---|---|---|"]
    for name, purpose in (("optical_coupon", "tie widths, gussets, module openings, finder replica - print first"),
                          ("name_only_riser", "Gate A: carries the production cap at the design height"),
                          ("qr_coupon_stand", "Gate B: holds the production lattice plate upright")):
        s = sl["parts"].get(name, {})
        lines.append(f"| `outputs/prototypes/{name}.stl` | {purpose} | {s.get('filament_used_g', '-')} g | "
                     f"{s.get('estimated_time', '-')} |")
    (DOCS / "print_settings.md").write_text("\n".join(lines) + "\n")

    with open(DOCS / "bill_of_materials.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["category", "item", "quantity", "specification", "alternative", "est_unit_price_eur_UNVERIFIED",
                    "used_for"])
        for r in recs:
            s = sl["parts"].get(r["name"], {})
            w.writerow(["printed", f"{r['name']}.stl", r["quantity"], f"black PLA+, {s.get('filament_used_g', '?')} g each as sliced",
                        "-", "", r["group"]])
        if tot:
            w.writerow(["printed", "TOTAL filament (all files in outputs/stl)", 1, f"{tot} g as sliced; 1 kg spool is enough",
                        "-", 20.0, "price = one 1 kg spool, estimate"])
        for item, qty, spec, alt, price, use in HARDWARE:
            w.writerow(["hardware", item, qty, spec, alt, price, use])
    print("wrote", DOCS / "print_settings.md", "and", DOCS / "bill_of_materials.csv")


if __name__ == "__main__":
    main()
