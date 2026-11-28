# Test plan

Two kinds of tests exist. Automated tests run on the exported CAD files and are
already executed (results in `outputs/validation/validation.json`). Physical
tests need a printer, an LED and a phone; **none has been performed** and each
is tagged `PHYSICAL_TEST_REQUIRED` in the report.

## A. Automated (run with `pytest -q` and `python -m umbra.cli validate`)

| ID | What is checked | Where |
|---|---|---|
| unit | projection magnification, image axes, yaw sign, mirror sensitivity, finite-emitter penumbra width, camera homography | `tests/test_optics_units.py` |
| unit | canonical QR: version 2, exact payload with OpenCV + zxing-cpp + ZBar; wrong payload rejected | same |
| unit | tie plan rules: connected, mid-side quiet-zone ties only, no tie on the outline, no neck < 0.4 mm, no tie through a module centre | same |
| unit | voxel solver on known primitives; infeasible target reported | same |
| O1/O2 | JARED / VOGLER IoU >= 0.90 from exported STLs, not mirrored, block solid | `tests/test_final_projection.py`, report |
| O3-O5 | QR decodes to the exact URL from rendered pixels; 0 module errors; quiet zone lit; window fully open | same |
| O6/O7 | QR stress suites: 47 one-factor cases + 40 seeded combined cases | report, `outputs/projections/qr_stress/` |
| O8 | word IoU over the alignment envelope | report |
| O10 | words from the cap re-sliced in 0.2 mm layers with features < 0.4 / 0.6 mm removed | report, `tests/test_final_projection.py` |
| O11 | QR with the lattice at the limits of its groove play, 0.3 / 0.6 % shrinkage, 0.5x / 1.5x exposure | report, `tests/test_final_projection.py` |
| G1/G1b/G2 | all 42 STL: watertight, single body, scale, mean deviation from the BREP, no self-intersecting faces (MeshLab, with a positive control); all 42 STEP files round-trip | report, `tests/test_optics_units.py` |
| FP | module-size x emitter-size trade-off; design point on the robust plateau | `outputs/validation/feasibility_tradeoff.json` |
| FA-FC | feasibility gates A/B/C evidence incl. the failed pure candidate | `outputs/validation/feasibility_*.json` |
| M-* | cam/gear/shutter kinematics, dwell angles, guard intervals, pressure angle, clearances | `outputs/motion/motion_report.json`, `tests/test_mechanism.py`, `tests/test_gears.py` |
| S1 | real PrusaSlicer toolpaths for every part; every stencil tie has a toolpath | `outputs/validation/slicing_report.json` |

## B. Physical tests (to be done by the owner, in this order)

Record every result in a copy of `docs/physical_test_log_template.md`.

### P1. Coupons (plates `1-calibration`)
1. Print `outputs/stl/mech_coupon_*.stl` (fits) in **white PLA+** - the material
   of the parts they calibrate - and `outputs/prototypes/optical_coupon.stl` in
   **black PETG**, the lattice's material (0.16 mm layers, 100 % infill, Arachne,
   elephant-foot compensation 0.15 mm). Measure the length of the longest coupon,
   `mech_coupon_bearing` (96.0 mm as designed), with callipers to get your PLA+'s
   shrinkage (0.1 mm = 0.1 %), and the 66 mm optical coupon for the PETG; above
   0.3 % scale the three (PETG) sculpture parts up by that amount in the slicer.
   If you switch to `printing.scheme: black_exterior`, print the magnet,
   fastener and bearing coupons once more in PETG (the deck, base and turntable
   are then PETG).
2. Fit coupon: note the tightest clearance that still runs freely, the 608 bore
   that needs a firm thumb press, the magnet pocket that takes the magnet without
   play, the 8 mm shaft fit, the M3 nut trap. Put the values into
   `configs/mechanism.yaml` (keys named in `docs/mechanism_notes.md`).
3. Optical coupon: measure the six ties with callipers / a loupe. The thinnest tie
   that printed continuous and <= 0.55 mm wide is the value for
   `qr.tie_width_fine`. Check that the 0.9 mm gusset necks are intact, the 2.2 mm
   openings are open and square (measure: 2.2 +/- 0.15 mm), and the finder replica
   has a clear white ring.
4. Hold the coupon 320 mm from the LED and 230 mm from a white card: the finder
   ties should be barely visible, the 0.8 mm tie clearly visible.

Pass: clearances chosen; a tie <= 0.55 mm survives; openings within tolerance.

### P2. Name-only prototype (Gate A)
1. Print `sculpture_cap.stl` (supports under letter overhangs) and
   `outputs/prototypes/name_only_riser.stl`; screw together (4 x M3x10).
2. Bench: LED 300 mm from the riser centre, emitter 92.0 mm above the table (the
   riser's top + 4 mm lid), card 250 mm behind. Mark 0 and 90 deg on paper under
   the riser (the riser outline is in `docs/assembly.md`).
3. Photograph both shadows square-on. Check: JARED / VOGLER read left to right,
   no missing strokes, counters of A, R, D, O, G open, feet meet the block.
4. Rotate +/-1 deg: the word must stay clean.

Pass: both words legible to a person who was not told the words; photos kept.

### P3. QR-only coupon (Gate B)
1. Print `sculpture_lattice.stl` twice and `qr_coupon_stand.stl`.
2. Bench: plate upright in the stand, facing the LED squarely with the LARGER
   opening side (the face that was up on the printer) towards the screen; LED
   322 mm in front of the plate and 89.5 mm above the plate's bottom edge; card
   228 mm behind the plate.
3. Scan the shadow with at least three phones (iOS camera, Android camera /
   Google Lens, one third-party app) from 25-60 cm, 10 attempts each. Record the
   decoded string and time to decode.
4. Repeat with aperture plates 2.0 / 2.6 / 3.0 / 3.6 mm and with the room lights
   on. Photograph each case.

Pass: every phone decodes exactly `https://jaredvogler.com` in >= 9 of 10
attempts for at least one aperture; record which apertures fail.

### P4. Integrated sculpture on the mechanism (Gate C)
1. Print and assemble per `docs/assembly.md`. Align per
   `docs/optical_calibration.md`.
2. At each dwell photograph the screen. Check JARED, VOGLER as in P2 and the QR
   as in P3 (10 scans per phone per visit to the QR dwell).
3. Check the block shows no light in the name states and that the quiet-zone
   margin is unbroken apart from the eight ties.

### P5. Measurements to record
LED type and die size, aperture used, L1, L2, LED height, picture sizes (word
width, cap height, QR size), dwell angle of each state measured with the
engraved marks or a phone protractor over 10 cycles (target +/-0.5 deg, hard
limit +/-1 deg).

### P6. Wear screen
Crank 100 full cycles (about 670 crank turns). Every 25 cycles inspect: cracks at
gear roots and the rack, magnet caps tight, slider free, backlash at the crank,
roller pin. Re-measure the dwell angles after 100 cycles.

### P7. QR after cycling
Repeat the P4 QR scans after the 100 cycles: 10 attempts per phone. Record
success counts - simulated rates are not a substitute.

### P8. Shutter and thermal
With a phone filming the screen in slow motion, crank through three cycles: no
partial word or moving QR may be visible. Leave the LED on for 30 min with the
shutter closed; the vane must stay below 45 C (touch / thermocouple). If not,
add the aluminium-tape facing or reduce the current.

## C. Acceptance summary

The design is *physically validated* only when P1-P8 are recorded with photos
and counts. Until then the release status stays "simulated + print-ready
geometry".
