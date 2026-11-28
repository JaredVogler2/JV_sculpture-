# Engineering specification (as designed)

Units: mm, degrees. Every value below is generated from `configs/default.yaml`
+ `configs/mechanism.yaml`; manifests in `outputs/production/` and
`outputs/stl/mech_manifest.json` are the authoritative numbers.

## 1. System

| Item | Value |
|---|---|
| Function | one rigid black (PETG) sculpture on a hand-cranked turntable; a single fixed LED casts three different shadows |
| States (output yaw) | JARED 0 deg, VOGLER +90 deg, QR +45 deg (positive = counter-clockwise from above) |
| Cycle | JARED -> VOGLER -> QR -> JARED per cam revolution = 6.67 crank turns |
| Light sources | **1** white LED, stationary; effective emitter 3.0 mm (usable 2.3-3.4 mm) |
| LED position | 300 mm from the turntable axis, 92.0 mm above the platter top, aimed horizontally at the axis |
| Screen | matte white card / wall, 250 mm beyond the turntable axis (200-400 mm usable) |
| Picture at 250 mm | words 191 x 38.5 mm; QR symbol 94 mm (3.76 mm modules) in a 125 mm bright window |
| Overall | base 170 x 170 x 45 mm (+3 mm feet); LED rail to x = -300; sculpture top 115 mm above the platter |
| Power | USB 5 V, about 0.37 A; no motor, no microcontroller |
| Printer / filament | ELEGOO Centauri Carbon 2 Combo (256 mm bed); black ELEGOO Rapid PETG for the optical and light-path parts, white ELEGOO PLA+ for the mechanism (307 g / 774 g for one complete build) |

Drawings generated from the CAD: `outputs/renders/assembly_dimensioned.png`
(side elevation, top view, sculpture section with heights) and
`outputs/renders/assembly_exploded_numbered.png` (part numbers as in
`assembly.md` and `parts_list.md`).

## 2. Frames

Fixed frame: origin on the turntable axis at the platter top; +X LED -> screen;
+Z up; +Y = Z x X. LED at (-300, 0, 92.04); screen at x = +250. Image axes seen
from the LED side: u = -y, v = z. Body frame = fixed frame at yaw 0;
`p_fixed = Rz(yaw) p_body`. QR frame (body-fixed): depth e along
(cos 45, -sin 45), image-right t along (-sin 45, -cos 45).

## 3. Sculpture (three printed parts, one rigid body)

| Part | Print size | Solid mass | Role |
|---|---|---|---|
| `sculpture_cap` | 120 x 120 x 26.6 | 72 g | 4 mm lid + 8 letter cells (R-G, D-O, A-R, E-V, J-E, J-R, R-L, E-O) |
| `sculpture_plinth` | 116 x 116 x 88 | 119 g | hexagonal shell: 4 mm floor, 2.4 mm walls, entrance frame, 4 screw bosses |
| `sculpture_lattice` | 87.5 x 79.4 x 3.0 | 12 g | QR stencil plate (perspective prism), captured in floor and lid grooves |

Heights above the platter: floor top 4.0; QR window 12.0-85.0; lid underside
88.0; baseline = lid top = emitter height 92.04; letter tops 110-115.

Plinth footprint (body xy): (-61.1, 12.4), (-12.4, 61.1), (35.3, 71.3),
(44.5, 11.6), (-11.6, -44.5), (-71.3, -35.3); swept radius 79.5 mm. Entrance
aperture 62.3 wide, from z = 27.4 up to the lid underside, in the face at
e = -52.0; lattice plate at e = 20.25 ... 23.25.

Text: Inter ExtraBold (SIL OFL 1.1), cap height 21.0 and ink width 104.0 in
axis-plane mm; JARED x-scale 1.06 + 0.86 mm tracking, VOGLER x-scale 0.88.
Median stroke 4.4-4.7 mm at the axis plane; the physical letters scale with
depth from 0.87x (nearest cell, J-R, 18.3 mm tall) to 1.08x (farthest, E-V, 22.7 mm).

QR: version 2 (25 x 25), byte mode, ECC M, mask 6, payload
`https://jaredvogler.com`; module 2.2 mm at the lattice; quiet zone 4.1 modules
on all sides; 342 dark modules in 32 edge-connected components joined by 12 fine
ties (0.45 mm), 6 data ties and 8 quiet-zone ties (0.6 mm) and 50 corner gussets
(0.9 mm neck).

Fasteners: 4 x M3x10 countersunk (lid to plinth bosses, thread-forming in
2.6 mm pilot holes), 2 x dia 4 x 8 dowel pins + 2 x M3 screws/nuts to the
platter.

## 4. Mechanism (see `mechanism_notes.md` for derivations)

| Item | Value |
|---|---|
| Drive train | knob -> pinion z12 (x = +0.35) -> idler z22 -> cam gear z80, module 1.5, 20 deg; 6.667 : 1 |
| Cam | face cam disc dia 123 x 16; top groove drives the turntable rack, bottom groove drives the shutter |
| Motion law | quintic 3-4-5; cam degrees: dwell 58 / move 92 / dwell 56 / move 42 / dwell 58 / move 54 |
| Follower | translating rack slider on 2 x MR63ZZ, travel 18.85 mm = 12 mm x pi/2 |
| Turntable | pinion z16 (x = +0.2) on the hub; M8 dead shaft, two opposed 608 bearings; platter dia 120 x 6 |
| Max pressure angle | 28.5 deg (turntable groove), 29.5 deg (shutter groove); limit 30 |
| Detents | 1 magnet in the platter + 3 under the deck at 0 / 45 / 90 deg, all N up, 6 mm gap, peak 0.084 N m |
| Backlash by design | +/-1.3 deg in a dwell, so the magnets set the final angle (estimated dead band +/-0.23 deg) |
| Hard stops | hub key in a deck relief: free to -3.5 / +93.5 deg |
| Shutter | bottom-groove follower -> M3 push rod along the LED rail -> crank arm -> swinging vane in front of the LED |
| Shutter timing | closed >= 3 deg of cam (20 deg of crank) before any motion and after it ends; open windows 147 / 133 / 147 deg of crank |
| Crank effort (estimate) | peak 0.039 N m = 2.8 N at the knob rim |

## 5. Optical tolerances (simulated on exported geometry)

| Quantity | Window |
|---|---|
| Yaw at a dwell | +/-1 deg (word IoU 0.88; QR decodes to +/-2 deg) |
| LED height | +2.5 / -1.5 mm |
| LED lateral / distance | +/-2.5 mm / +/-8 mm |
| Emitter size | 2.3-3.4 mm with ties printed 0.40-0.55 mm |
| Lattice outline growth | +/-0.10 mm |

## 6. Compliance notes

* One rigid body: the three sculpture parts are screwed and keyed together and
  never move relative to each other; nothing is exchanged between states.
* No display, projector or printed label: the QR is the shadow of the lattice.
* Manual drive only; the microswitch LED gating described in `wiring.md` is an
  optional alternative and is not called an optical shutter.
* Departures from the brief are listed in `limitations.md` (stencil ties, tie
  width below 1.2 mm, block under the words, emitter size).
