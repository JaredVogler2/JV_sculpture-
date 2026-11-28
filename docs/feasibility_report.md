# Optical feasibility report (Gates A, B, C)

Regenerate: `python -m umbra.cli solve --stage all` (about 4 min) and
`python -m umbra.cli validate`. Raw data: `outputs/validation/feasibility_*.json`,
`outputs/validation/validation.json`. All results are simulations of real
geometry (exact BREP / exported STL), none are physical measurements.

Solver conventions (`src/umbra/solver.py`): each screen pixel of each view is
BRIGHT (ray must stay clear), DARK (ray must hit material) or FREE. A voxel is
allowed only if it avoids every BRIGHT ray. Two bounds are reported:
**upper** (voxel-centre test, circumscribed shadow - the most any sculpture
could achieve on this grid) and **lower** (whole voxel footprint clear,
inscribed shadow - what is guaranteed). A target is infeasible when even the
upper bound leaves dark rays uncovered, feasible when the lower bound converges
to full coverage as the grid is refined.

## 1. Targets

* Font comparison at cap height 21 mm / width 104 mm (axis plane)
  [`assets/targets/metadata.json` -> `font_comparison`]:

  | Font | JARED x-scale / tracking | VOGLER x-scale / tracking | min letter gap | median stroke |
  |---|---|---|---|---|
  | **Inter ExtraBold** (chosen) | 1.06 / +0.86 | 0.88 / 0.00 | 2.05 | 4.4-4.7 |
  | Inter Black | 1.06 / +0.45 | 0.87 / 0.00 | 1.72 | 5.0-5.3 |
  | Inter Bold | 1.06 / +1.23 | 0.89 / 0.00 | 2.36 | 3.9-4.2 |
  | DejaVu Sans Bold | 1.05 / 0.00 | 0.86 / -1.55 | 0.93 | 4.4-4.9 |
  | Liberation Sans Bold | 1.02 / 0.00 | 0.86 / -1.23 | 0.95 | 3.6-3.8 |

  ExtraBold gives the heaviest strokes that still leave >= 2 mm between letters
  without negative tracking. Both words share one cap height because yaw views
  share Z rows; VOGLER (6 letters) is condensed to 88 %, JARED is tracked out.
* QR capacity: the exact 23-byte lower-case URL needs version 2 (25 x 25) at
  ECC L or M; version 1 only fits the upper-case alphanumeric string, which is
  not the required payload; version 2 Q/H and version 3 are unnecessary.
* Symbol choice: all 16 (ECC, mask) variants were tie-planned; cost 98.3 for
  M/mask 6 (32 components) is the minimum (range 98-115).
* Baseline decode of the canonical bitmap: OpenCV (both detectors), zxing-cpp
  and ZBar all return the exact URL.

## 2. Gate A - name-only body: PASS (simulation)

Hull analysis, two word views, coarse to fine:

| voxel | voxels | upper bound uncovered (J / V) | lower bound uncovered (J / V) | components | floating volume |
|---|---|---|---|---|---|
| 1.2 mm | 0.70 M | 0.00 / 0.00 % | 26.4 / 32.0 % | 43 | 2.1 % |
| 0.8 mm | 2.34 M | 0.00 / 0.08 % | 18.0 / 21.1 % | 32 | 0.004 % |
| 0.5 mm | 9.37 M | 0.00 / 0.00 % | 11.3 / 13.4 % | 36 | 0.002 % |

The upper bound covers everything; the lower bound shrinks in proportion to the
voxel size, i.e. the gap is discretisation, not geometry. The exact BREP
confirms it: 30 candidate cells (every JARED letter cone x every VOGLER letter
cone) are all single solids grounded on the lid; a set cover on their rendered
coverage needs 8 of them and leaves 1.2 % uncovered at 0.1 mm/px (raster
rounding, halves with the pixel) with **zero** bright-ray contamination.
Rendered from the exported STL with the 3 mm emitter: IoU 0.97 for both words,
tesseract reads "JARED" and "VOGLER" (see section 6). Prototype:
`outputs/stl/sculpture_cap.stl` + `outputs/prototypes/name_only_riser.stl`.

## 3. Gate C(a) - "pure" three-view body: FAIL at every yaw (kept as evidence)

The QR is placed inside the cap-height band with its bottom quiet zone on the
baseline, so the same material would have to form letters and modules.

| QR yaw | module at axis | dark modules coverable, upper bound | ... by material connected to the lid | floating fragments | their volume share | lower-bound mean coverage | words still coverable (uncovered J / V) |
|---|---|---|---|---|---|---|---|
| 15 | 0.72 mm | 342 / 342 | **0 / 342** | 304 | 52 % | 49 % | 0.6 / 0.0 % |
| 30 | 0.72 | 342 / 342 | **0 / 342** | 344 | 51 % | 51 % | 0.1 / 0.0 % |
| 45 | 0.72 | 342 / 342 | **0 / 342** | 412 | 53 % | 52 % | 0.3 / 1.6 % |
| 60 | 0.72 | 342 / 342 | **0 / 342** | 327 | 51 % | 50 % | 0.0 / 0.2 % |
| 75 | 0.72 | 342 / 342 | **0 / 342** | 285 | 56 % | 49 % | 0.0 / 3.8 % |
| 105 | 0.72 | 342 / 342 | **0 / 342** | 277 | 56 % | 49 % | 0.0 / 0.0 % |
| 120 | 0.72 | 342 / 342 | **0 / 342** | 310 | 48 % | 51 % | 0.0 / 0.0 % |
| 135 | 0.72 | 342 / 342 | **0 / 342** | 298 | 51 % | 50 % | 0.0 / 0.0 % |
| 150 | 0.72 | 342 / 342 | **0 / 342** | 328 | 54 % | 47 % | 0.0 / 0.0 % |
| 165 | 0.72 | 342 / 342 | **0 / 342** | 307 | 54 % | 48 % | 0.2 / 0.0 % |

(0.3 mm voxels in the QR ray bundle, 0.15 mm screen pixels.) Three independent
blockers: the module is 0.72 mm; the QR-forming material is hundreds of floating
fragments; none of it can reach the lid because the quiet-zone ring isolates it.
Scaling the sculpture does not change the last two. No voxel body of this kind
is a rigid sculpture, so the candidate is rejected at all yaws, 180 deg included
by the same argument.

## 4. Gate B - QR lattice coupon: PASS (simulation)

### 4.1 Tie screening against real decoders
Every candidate tie was added alone to the clean symbol and decoded under four
blur / scale conditions (355 candidates). Findings that became design rules:

| Tie class | OpenCV | zxing-cpp | ZBar |
|---|---|---|---|
| corner gusset at a diagonal contact | ok | ok | ok |
| grid-line tie in the data field / alignment pattern | ok | ok | ok |
| tie across a finder's white ring | ok | **fails while the tie binarises black** | ok |
| tie from a finder ring across the separator | **fails while black** | ok | ok |
| quiet-zone tie from a finder ring | **fails** | ok | ok |
| quiet-zone tie from a data module, mid-side | ArUco detector ok, legacy detector fails | ok | ok |
| any tie along the symbol outline | fails | ok | ok |

### 4.2 Decode window (exact lattice geometry, 6 camera conditions each)
Counts of successful scan attempts out of 6, L2 = 250 mm:

| fine tie | emitter | penumbra at lattice | tie contrast | OpenCV ArUco | zxing-cpp | ZBar | OpenCV legacy |
|---|---|---|---|---|---|---|---|
| 0.45 mm | 1.0 mm | 0.41 mm | 1.00 | 4 | 5 | 6 | 0 |
| 0.45 | 1.6 | 0.66 | 0.68 | 4 | 6 | 6 | 1 |
| 0.45 | 2.0 | 0.83 | 0.54 | 6 | 6 | 6 | 4 |
| 0.45 | 2.3 | 0.95 | 0.47 | 6 | 6 | 6 | 3 |
| 0.45 | 2.6 | 1.08 | 0.42 | 6 | 6 | 6 | 5 |
| **0.45** | **3.0** | **1.25** | **0.36** | **6** | **6** | **6** | 3 |
| 0.45 | 3.4 | 1.41 | 0.32 | 6 | 6 | 6 | 3 |
| 0.45 | 4.0 | 1.66 | 0.27 | 5 | 6 | 6 | 5 |
| 0.55 (over-extruded) | 1.0 | 0.41 | 1.00 | 0 | 0 | 6 | 0 |
| 0.55 | 1.6 | 0.66 | 0.83 | 2 | 4 | 6 | 0 |
| 0.55 | 2.0 | 0.83 | 0.66 | 4 | 6 | 6 | 1 |
| 0.55 | 2.3 | 0.95 | 0.58 | 6 | 6 | 6 | 2 |
| 0.55 | 3.0 | 1.25 | 0.44 | 6 | 6 | 6 | 3 |
| 0.55 | 3.4 | 1.41 | 0.39 | 6 | 6 | 6 | 3 |
| 0.40 | 1.6 ... 3.4 | 0.66 ... 1.41 | 0.60 ... 0.28 | 6 | 6 | 6 | 2-5 |

Window in which all three acceptance decoders succeed in every case, for ties
anywhere between 0.40 and 0.55 mm: **emitter 2.3-3.4 mm**. Design point 3.0 mm.
A pin-point LED (1 mm) fails; that is the measured reason for D7.

## 5. Gate C(b) - zoned layout and QR yaw sweep: PASS at 45 / 135 deg

Block must read solid in both name states (dark rays of the block left
uncovered, upper bound = light certainly leaks):

| QR yaw | turntable range | travel per cycle | leak, upper bound (JARED / VOGLER) | lower bound |
|---|---|---|---|---|
| 15 | 90 | 180 | 22.8 / 0.0 % | 31.5 / 4.8 % |
| 30 | 90 | 180 | 4.4 / 0.0 % | 13.8 / 4.8 % |
| **45** | **90** | **180** | **0.0 / 0.0 %** | 4.6 / 5.1 % |
| 60 | 90 | 180 | 0.0 / 4.9 % | 4.2 / 14.5 % |
| 75 | 90 | 180 | 0.0 / 22.1 % | 4.2 / 32.3 % |
| 105 | 105 | 210 | 0.0 / 21.6 % | 4.2 / 32.3 % |
| 120 | 120 | 240 | 0.0 / 1.1 % | 4.3 / 11.9 % |
| 135 | 135 | 270 | 0.0 / 0.0 % | 5.1 / 5.0 % |
| 150 | 150 | 300 | 0.3 / 0.0 % | 18.2 / 4.8 % |
| 165 | 165 | 330 | 21.3 / 0.0 % | 30.8 / 4.8 % |

(1.2 mm voxels; the ~4-5 % lower-bound residue at 45 / 135 deg is the same
discretisation effect as in Gate A.) Only the two mirror-symmetric yaws are
clean; 45 deg needs two thirds of the turntable travel of 135 deg and was
frozen. At 45 deg with 0.8 mm body voxels and 0.25 mm voxels in the lattice
slab: upper bound covers all block rays and all 342 dark modules; lower bound
hits no bright ray and covers 87 % of the dark-module area (converging); the
lattice slab has 33 separate components, matching the tie planner's 32 islands
+ frame - the solver independently confirms that ties are required.

Why not full-depth tunnels (the maximal hull)? A wall of depth d shifts its
shadow by d x tan(yaw error): 75 mm -> 1.3 mm per degree (60 % of a module),
3 mm -> 0.05 mm. The thin plate is the robust member of the solution family.

## 6. Integrated result on exported files

From `outputs/validation/validation.json` (exported STLs + the real mechanism
geometry in the scene, 3.0 mm emitter, L2 = 250 mm):

| Requirement | Result |
|---|---|
| O1 JARED, yaw 0 | IoU 0.979 (finite emitter) / 0.985 (point source); missing dark 1.7 %, contamination 0.5 %; OCR "JARED" |
| O2 VOGLER, yaw 90 | IoU 0.974 / 0.982; missing 2.2 %, contamination 0.5 %; OCR "VOGLER" |
| O1b / O2b block solid | 0 leaking pixels of about 1.04 M |
| O3 QR decode, yaw 45 | exact URL with OpenCV ArUco, zxing-cpp, ZBar (scan attempt); legacy OpenCV detector fails |
| O4 modules | 0 errors of 625; worst bright 0.934, worst dark 0.000 |
| O5 quiet zone | 4.1 modules; mean 0.961; 1.3 % below 50 % (the eight ties); 12 % below 90 % (tie + frame penumbra) |
| O6 one-factor stress (39) | ArUco 97.4 %, zxing 100 %, ZBar 100 %; all three 97.4 % (fails: emitter 4.2 mm); any 100 % |
| O7 combined stress (40) | all three 100 % (native scale only: 87.5 / 100 / 92.5 %); legacy OpenCV 45 % |
| O8 words over the envelope | registered IoU >= 0.88 (JARED) / 0.87 (VOGLER); unregistered at +/-1 deg yaw 0.879 / 0.888 |
| O9 stationary parts | 0 shadowed pixels in the word band and in the QR window |

## 7. Conclusions

* Gate A: PASS. Gate B: PASS inside a quantified emitter window. Gate C: the
  literal "one voxel body, three yaw views" reading is infeasible (documented);
  a zoned rigid body passes all three projections and the stress suites.
* Frozen optical values: yaw 0 / 90 / 45 deg, L1 300 mm, emitter height 92.04
  mm, emitter 3.0 mm, module 2.2 mm, quiet zone 4.1 modules.
* Not established by any of this: behaviour of a real print, a real LED and a
  real phone. See `test_plan.md`.
