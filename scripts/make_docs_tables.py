"""Generate docs/print_settings.md and docs/bill_of_materials.csv from the manifests
and the slicer report, so the documents never drift from the exported files.

    python scripts/make_docs_tables.py
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

from umbra.config import REPO_ROOT, load_config
from umbra.materials import material_of, quantity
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
    pr = cfg.printing
    fb = sl.get("filament_budget", {})
    lines = ["# Print settings (generated by scripts/make_docs_tables.py)", "",
             f"Printer: **{pr.get('printer')}**. Filament: **{pr.materials.black_petg.name}** for every",
             f"part that forms or touches the light, **{pr.materials.white_pla.name}** for the rest (scheme",
             f"`printing.scheme: {pr.scheme}` in `configs/default.yaml`; `black_exterior` also makes the visible",
             "outside parts black). Never combine the two inside one part: PLA and PETG do not bond.", "",
             "Use the printer's own slicer profiles for these two filaments (temperatures, speeds, cooling, flow) and",
             "change only what the tables below list. Every part fits the 256 mm bed in its documented orientation",
             f"(largest footprint {plates.get('largest_footprint', {}).get('part', '?')} "
             f"{plates.get('largest_footprint', {}).get('mm', '?')} mm, tallest {plates.get('tallest_part', {}).get('part', '?')} "
             f"{plates.get('tallest_part', {}).get('mm', '?')} mm; it would also fit a 180 mm bed).", "",
             "**Ready-made plates:** `outputs/3mf/plates/plate_NN_<step>_<filament>.3mf` hold the parts already placed",
             "and oriented (map: `outputs/renders/print_plates.png`). Print the `1-calibration` plates first, then",
             "`2-gates` (Gate A / Gate B tests; the cap and lattices are the final parts), then `3-production`.", ""]
    if fb:
        lines += ["| Filament | One complete build | Spool | Left over |", "|---|---|---|---|"]
        for sch in ("functional", "black_exterior"):
            for k, m in fb[sch]["materials"].items():
                lines.append(f"| {m['name']} - scheme `{sch}` | {m['grams']:.0f} g | {m['spool_g']:.0f} g | "
                             f"{m['margin_g']:.0f} g |")
        lines += ["", "A complete build includes every coupon, both bench prototypes, a spare lattice plate and both",
                  "screen feet. In the `functional` scheme the PLA+ margin covers one failed small part; a failed",
                  "base shell (about 180 g) would need either a second PLA+ spool or printing the base in black PETG.", ""]
    lines += ["General settings that matter for this project:", "",
              "* Lattice plate and optical coupon (black PETG): 0.16 mm layers, Arachne walls, slow outer walls",
              "  (about 30-50 mm/s), 100 % infill, no ironing, elephant-foot compensation 0.15-0.2 mm, the bed side",
              "  is the face that was on the bed in the export. Check the openings for strings and clear them with a",
              "  needle. If your printer's PETG profile strings, raise retraction before printing the lattice.",
              "* Gears, cam, rack and slider (white PLA+): outer walls at reduced speed for accurate teeth (a",
              "  `0.16 mm fine` profile is a good start); never ironing on gear faces.",
              "* PLA prefers an open or vented chamber; PETG is fine in a closed one.",
              "* With the multi-material unit you can set PLA+ as the *support interface* under the PETG letter",
              "  overhangs of the cap: the two materials do not bond, so the supports peel off cleanly.", "",
              f"Slicer evidence: {sl.get('slicer', 'NOT SLICED')} with a generic profile and each part's own filament.",
              "Filament mass is read from the generated toolpaths; the times use generic machine limits and are far",
              "longer than your 500 mm/s CoreXY will need - use ElegooSlicer's estimate for times.", "",
              "## Optical parts", "",
              "| File | Filament | Qty | Print size (mm) | Orientation | Layer | Perimeters | Infill | Supports | Brim | Sliced mass |",
              "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in recs:
        if r["group"] != "sculpture":
            continue
        s = sl["parts"].get(r["name"], {})
        lay, per, inf, sup, brim = SCULPTURE_SETTINGS[r["name"]]
        bb = r["bbox_print_mm"]
        mat = "black PETG" if material_of(cfg, r["name"]) == "black_petg" else "white PLA+"
        lines.append(f"| `outputs/stl/{r['name']}.stl` | {mat} | {quantity(cfg, r['name'], r['quantity'])} | "
                     f"{bb[0]:.1f} x {bb[1]:.1f} x {bb[2]:.1f} | "
                     f"{r['print'].get('orientation', '')} | {lay} | {per} | {inf} | {sup} | {brim} | "
                     f"{s.get('filament_used_g', '-')} g |")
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
              "| File | Filament | Qty | Print size (mm) | Orientation | Supports / bridges | Settings | Sliced mass | Slicer warning |",
              "|---|---|---|---|---|---|---|---|---|"]
    for r in recs:
        if r["group"] != "mechanism":
            continue
        s = sl["parts"].get(r["name"], {})
        bb = r["bbox_print_mm"] or [0, 0, 0]
        warn = "; ".join(w.split("|")[2].strip() for w in s.get("warnings", []) if w.count("|") >= 2) or "-"
        mat = "black PETG" if material_of(cfg, r["name"]) == "black_petg" else "white PLA+"
        lines.append(f"| `outputs/stl/{r['name']}.stl` | {mat} | {r['quantity']} | {bb[0]:.0f} x {bb[1]:.0f} x {bb[2]:.1f} | "
                     f"{r['print'].get('orientation') or ''} | {r['print'].get('supports') or ''} | "
                     f"{r['print'].get('notes') or ''} | {s.get('filament_used_g', '-')} g | {warn} |")
    lines += ["",
              "Slicer warnings are PrusaSlicer's own stability hints (short bearing-pocket and window bridges that were",
              "designed as bridges). They were left unsupported on purpose; if your printer bridges 25 mm poorly, enable",
              "\"supports on build plate only\" for the flagged parts.", "",
              "## Bench prototypes", "",
              "| File | Filament | Purpose | Sliced mass |", "|---|---|---|---|"]
    for name, purpose in (("optical_coupon", "tie widths, gussets, module openings, finder replica - print first"),
                          ("name_only_riser", "Gate A: carries the production cap at the design height"),
                          ("qr_coupon_stand", "Gate B: holds the production lattice plate upright")):
        s = sl["parts"].get(name, {})
        mat = "black PETG" if material_of(cfg, name) == "black_petg" else "white PLA+"
        lines.append(f"| `outputs/prototypes/{name}.stl` | {mat} | {purpose} | {s.get('filament_used_g', '-')} g |")
    (DOCS / "print_settings.md").write_text("\n".join(lines) + "\n")

    with open(DOCS / "bill_of_materials.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["category", "item", "quantity", "specification", "alternative", "est_unit_price_eur_UNVERIFIED",
                    "used_for"])
        for r in recs:
            s = sl["parts"].get(r["name"], {})
            mat = "black PETG" if material_of(cfg, r["name"]) == "black_petg" else "white PLA+"
            w.writerow(["printed", f"{r['name']}.stl", quantity(cfg, r["name"], r["quantity"]),
                        f"{mat}, {s.get('filament_used_g', '?')} g each as sliced", "-", "", r["group"]])
        if fb:
            for k, m in fb[pr.scheme]["materials"].items():
                w.writerow(["filament", m["name"], 1, f"{m['grams']:.0f} g for one complete build (scheme "
                            f"{pr.scheme}); {m['margin_g']:.0f} g left on a 1 kg spool", "-", 0.0,
                            "owner's stock"])
        for item, qty, spec, alt, price, use in HARDWARE:
            w.writerow(["hardware", item, qty, spec, alt, price, use])
    print("wrote", DOCS / "print_settings.md", "and", DOCS / "bill_of_materials.csv")
    parts_table(cfg)


def parts_table(cfg) -> None:
    """docs/parts_list.md: every manufactured part with material, size, orientation, supports,
    fasteners and mating fits (values formatted from the configuration)."""
    from umbra.cad import M3

    m, s, q = cfg.mechanism, cfg.sculpture, cfg.qr
    tt, cam, mg, sl, ls = m.turntable, m.cam, m.magnet, m.slider, cfg.sculpture.lid_screw
    pocket = tt.bearing_od + tt.bearing_fit
    mate = {
        "sculpture_cap": ("4 x M3x10 countersunk into the plinth bosses",
                          f"clearance holes {ls.clearance} / countersink {ls.head}; lid groove captures the lattice "
                          f"top tongue ({s.plate_tongue} mm) with {s.plate_clearance} mm per side"),
        "sculpture_plinth": ("2 x dowel dia 4x8 (from the platter), 2 x M3x12 from inside into nuts under the platter",
                             f"dowel sockets {m.mount.pin_diameter + 0.2:.1f} through the floor; M3 clearance {M3['clear']}; "
                             f"boss pilot holes {ls.pilot} x {ls.depth} deep for the lid screws (thread-forming); "
                             f"floor groove for the lattice tongue, {s.plate_clearance} mm per side"),
        "sculpture_lattice": ("none - captured", f"tongues {s.plate_tongue} mm into floor and lid grooves, "
                              f"{s.plate_clearance} mm per side; ties {q.tie_width_fine} / {q.tie_width} mm"),
        "mech_base_shell": ("6 x M3 nut (posts), M8 nut (floor pocket), 2 x M3 nut (rail_a)",
                            f"idler pin dia 8.0 (idler bore 8.3: 0.15 per side); crank journal pin dia 10.0 "
                            f"(crank bore 10.4: 0.2 per side); follower dovetail 0.2 per side"),
        "mech_mid_plate": ("clamped by the 6 x M3x40", f"slider rib groove {sl.rib_w} + 2 x {sl.running_clearance} "
                           "mm; carries the idler-pin and crank-shaft tips"),
        "mech_deck": ("6 x M3x40 countersunk + nuts; 3 magnet caps (2 x M3x6 each)",
                      f"magnet pockets {mg.pocket_d} x {mg.pocket_depth}; slider anti-lift pads 0.5 above the "
                      "slider; hub hole with the hard-stop relief"),
        "mech_cam": ("none (608 press-fit, rides on the M8 dead shaft)",
                     f"608 pocket {pocket:.2f} (OD 22.00, `turntable.bearing_fit`); grooves = roller {cam.roller_d} + "
                     f"{cam.groove_clearance} (+{cam.dwell_relief} per side in dwells); m{m.drive.module} z{m.drive.cam_teeth}, "
                     f"backlash {m.drive.backlash}, centre allowance {m.drive.centre_allowance}"),
        "mech_turntable": ("2 x 608, 2 x M3 nut (traps), platter magnet + cap (2 x M3x5)",
                           f"608 pockets {pocket:.2f}; hub bore {tt.hub_bore} over spacer {tt.spacer_od}; dowel holes "
                           f"{m.mount.pin_diameter + 0.1:.1f} x {m.mount.pin_hole_depth}; pinion m{m.pinion.module} "
                           f"z{m.pinion.teeth} x+{m.pinion.profile_shift}, backlash {m.pinion.backlash}; "
                           f"magnet pocket {mg.pocket_d} x {mg.pocket_depth}"),
        "mech_rack_slider": ("2 x MR63ZZ on M3x16 button head (self-tapped 7 mm)",
                             f"rib {sl.rib_w} in the mid-plate groove, {sl.running_clearance} per side; rack m1.5, "
                             f"backlash {m.pinion.backlash}"),
        "mech_spacer_a": ("on the M8 bolt", f"OD {tt.spacer_od} in the {tt.hub_bore} hub bore; clamps the 608 inner races"),
        "mech_spacer_b": ("on the M8 bolt", "between the cam 608 and the lower hub 608 inner races"),
        "mech_magnet_cap": ("2 x M3x6 (deck) / 2 x M3x5 (platter)", "flush, screw-fastened; never glue-only"),
        "mech_idler_gear": ("none", "bore 8.3 on the dia 8.0 base pin (0.15 per side); tip held by the mid plate"),
        "mech_crank_shaft": ("knob retained by M3x12", "bore 10.4 on the dia 10.0 floor pin; square drive 7 x 7"),
        "mech_crank_knob": ("M3x12 cap screw", "on the 7 x 7 square; finger pin dia 8"),
        "mech_shutter_follower": ("MR63ZZ on M3x8, captured M3 nut for the push rod", "dovetail, 0.2 per side"),
        "mech_vane_shaft": ("vane hub set screw M3x10", "torsion shaft dia 7.9 in the sled tube"),
        "mech_shutter_vane": ("M3x10 set screw on the shaft flat", "1.2 mm minimum gap to the snoot face"),
        "mech_rod_trunnion": ("2 x M3 nuts set the rod length", "in the vane-shaft crank arm"),
        "mech_rail_a": ("2 x M3x10 into the base, 2 x M3x6 lap joint", "130 mm channel, rod rests, finger guards"),
        "mech_rail_b": ("2 x M3x6 lap joint", "clamp slot for the sled, 5 mm scale"),
        "mech_mast_sled": ("2 x M3x20 clamp from below", "slides in the 40 mm channel (+/-20 mm)"),
        "mech_mast_column": ("2 x M3x10 into the sled socket", "5 mm height scale"),
        "mech_led_carriage": ("M4x25 pinch clamp", "+/-15 mm on the column"),
        "mech_led_head": ("M3x50 pitch hinge, 4 x M3x20 to the heat sink plate", "+/-10 deg pitch"),
        "mech_snoot": ("4 x M3x20 (shared with the head)", "aperture-plate slot 5 mm ahead of the die"),
        "mech_screen_foot": ("none", f"{m.lighting.screen_card_t} mm card slot"),
    }
    recs = manifest_parts(OUT, include_prototypes=True)
    lines = ["# Parts list: fasteners and mating fits (generated by scripts/make_docs_tables.py)", "",
             "Filament per part as in the table (scheme in `configs/default.yaml`). Fits are the design values; print the coupons",
             "(`outputs/stl/mech_coupon_*`, `outputs/prototypes/optical_coupon.stl`) and update the named config keys",
             "before printing the real parts. Print orientation, supports and slicer settings: `print_settings.md`.", "",
             "| No. | File | Filament | Qty | Print size (mm) | Fasteners / hardware | Mating features and fits (mm) |",
             "|---|---|---|---|---|---|---|"]
    from umbra.drawings import PARTS

    def number(name: str) -> str:
        base = name.replace("mech_", "").replace("_a", "").replace("_b", "")
        for n, _, prefixes in PARTS:
            if any(name.replace("mech_", "").startswith(p) or base.startswith(p) for p in prefixes):
                return str(n)
        return "-"

    for r in recs:
        key = r["name"]
        k2 = key if key in mate else next((k for k in mate if key.startswith(k)), None)
        bb = r.get("bbox_print_mm") or [0, 0, 0]
        fas, fit = mate.get(k2, ("-", "coupon / calibration part" if "coupon" in key else
                                 ("bench prototype" if r["group"] == "prototype" else "-")))
        mat = "black PETG" if material_of(cfg, key) == "black_petg" else "white PLA+"
        lines.append(f"| {number(key)} | `{r['stl'].relative_to(OUT.parent)}` | {mat} | "
                     f"{quantity(cfg, key, r['quantity'])} | {bb[0]:.0f} x {bb[1]:.0f} x {bb[2]:.1f} | {fas} | {fit} |")
    (DOCS / "parts_list.md").write_text("\n".join(lines) + "\n")
    print("wrote", DOCS / "parts_list.md")


if __name__ == "__main__":
    main()
