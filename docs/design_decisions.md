# Design decisions (engineering log)

Each entry: hypothesis -> what was measured -> decision. Numbers come from the
artifacts named in brackets; regenerate them with the commands in `README.md`.

## D1. Coordinate system and optics model

* Fixed frame: origin on the turntable axis at the platter top, +X from the LED
  to the screen, +Z up, +Y = Z x X. Emitter at (-L1, 0, h_s), screen = plane
  x = +L2. Image axes for a viewer standing on the LED side: u = -y (reading
  direction), v = z. Positive yaw is counter-clockwise seen from above,
  `p_fixed = Rz(yaw) * p_body`. Yaw 0 is, by definition, the JARED pose.
* Model actually used: a bare finite-area LED (no lens, no aperture imaging), i.e.
  perspective projection from every point of the emitting area. `optics.py`
  renders a point source exactly (union of projected triangles) and a finite
  emitter by averaging N x N emitter samples. A lens/collimator was not selected:
  it adds parts and alignment and removes the penumbra this design needs (D7).
* Baseline values: L1 = 300 mm, L2 = 250 mm (magnification 1.83 at the axis),
  h_s = 92.04 mm = text baseline. The sculpture geometry depends on L1 and h_s
  only; L2 just scales the picture (see D13). Unit tests check magnification, sign
  conventions, mirror sensitivity and penumbra width against closed forms
  [`tests/test_optics_units.py`].

## D2. One connected opaque body cannot cast an exact QR shadow

Projection is a continuous map, so the shadow of a connected body is connected.
A QR symbol's dark set is not: the three finder centres and the alignment centre
are islands inside closed bright rings, the finder rings are cut off by the
separators, and the whole symbol is surrounded by the closed bright quiet-zone
ring. For the selected symbol there are 32 edge-connected dark components
[`assets/targets/metadata.json`]. Supports "below the illuminated region" cannot
help either: every path from an island to the outside world crosses bright rays
somewhere between the LED and the screen.

Consequence: an all-PLA rigid body **must** put some opaque material on bright
QR rays. The only freedom is where, how thin, and how visible. The brief's rule
"no structural bridges through critical bright QR rays" is therefore implemented
as: ties run only on module grid lines (never through a module's sampling
centre), diagonal contacts get corner gussets, finder-pattern ties are the
thinnest printable ligament, quiet-zone crossings are counted and reported.
A transparent carrier film would avoid ties altogether; it is described in
`limitations.md` as an optional non-PLA departure and is not used.

## D3. "Pure" integrated sculpture (letters themselves form the QR): rejected

Hypothesis: one voxel body inside the two letter cones also casts the QR at a
third yaw. Solver result for every candidate yaw 15..165 deg
[`outputs/validation/feasibility_integrated.json`, `pure_candidates`]:

* the QR must fit inside the cap-height band (all yaw views share Z rows), so a
  module is 0.72 mm at the axis for this text size - below FDM and penumbra
  limits before anything else is considered;
* even with the optimistic (upper-bound) hull, **0 of 342** dark modules can be
  produced by material that is connected to the slab; the QR-forming material is
  360-460 floating fragments (35-58 % of the hull volume in the QR ray bundle);
* with the conservative bound only ~54 % of the dark-module area is coverable.

This is a real geometric conflict, not a resolution artefact, and it agrees with
D2. The candidate is kept in the report as a failed design.

## D4. Adopted layout: letters above a block that opens into the QR ("lantern")

In the two name states the shadow is the word standing on a solid block; the
block is a hollow shell whose walls lie on the name-state silhouette wedges. At
the QR yaw the light passes through an entrance aperture, crosses the hollow
block and is stencilled by a thin QR lattice plate at the far face. The same
rigid body therefore shows JARED, VOGLER and the QR; nothing moves relative to
anything else and no part is exchanged. The letter band and the QR band occupy
different heights because any yaw-only design must give the QR rows in which
both name images are dark across the QR's width (D3).

Checked on the exported files [`outputs/validation/validation.json`]: the block
leaks no light in either name state (0 pixels above 2 %), and the name states
are unreadable in the QR state.

## D5. QR yaw = 45 deg

Sweep over 10 yaws with the zoned layout [`feasibility_integrated.json`,
`zoned_candidates`]. Even with the optimistic (upper-bound) hull, light leaks
through the block in one name state at every yaw except 45 and 135 deg:
21-23 % of the block's dark rays at 15/75/105/165 deg, 4 % at 30/60 deg, 1 % at
120 deg, 0.3 % at 150 deg. 45 and 135 deg are the two mirror-symmetric
directions and are completely clean. Of those two, 45 deg needs a turntable
range of 90 deg and 180 deg of travel per cycle; 135 deg needs 135 deg and
270 deg. 45 deg was frozen. The brief's starting value 135 deg works optically
but costs 50 % more cam stroke; 180 deg was never a candidate.

## D6. Source at the text baseline; equal-depth letter cells

* With the emitter at the baseline height every letter cone has a flat bottom at
  z = h_s, so all cells sit on one flat lid regardless of depth.
* A cell (JARED letter i x VOGLER letter j) carries both letters at full height
  only when it is at the same depth in both name states, i.e. on the vertical
  plane x = -y of the body - which is the QR optical axis at 45 deg. The image
  offsets (-8.76 / +8.76 mm) centre that ridge on the turntable axis.
* 5 and 6 letters do not pair up, so the set-cover on rendered coverage picks 8
  cells: R-G, D-O, A-R, E-V, J-E, J-R, R-L, E-O [`sculpture_manifest.json`].
  Contamination of bright pixels is 0; residual uncovered area is raster
  rounding (1.2 % at 0.1 mm/px, halving with the pixel size).

## D7. Emitter size is a design parameter (3.0 mm), not "as small as possible"

Decoder screening of individual ties [`docs/feasibility_report.md` section 4]:
OpenCV flood-fills each finder ring, zxing-cpp requires a closed white path
round each finder centre. Both fail on any tie that binarises black at a finder
pattern, at any tie width FDM can print, when the shadow is sharp. A tie of
width w under a penumbra of width b has contrast ~ w / b; the detectors accept
it below ~0.45. With w = 0.45 mm that needs b >= 1.0-1.2 mm at the lattice,
i.e. an emitter of >= 2.3 mm at this geometry. The Gate-B sweep shows all three
primary decoders at 6/6 from 2.3 to 3.4 mm for ties printed anywhere between
0.40 and 0.55 mm. 3.0 mm (a 2 x 2 mm-die domed LED) sits in the middle of that
window; module contrast at the screen is still 0.93 worst case.

## D8. Tie rules (decoder-informed)

1. Finder centre: two 0.45 mm ties at opposite corners of the 3 x 3 block, on the
   block's own edge lines.
2. Finder ring to data field: two 0.45 mm ties across the separator, never on
   the symbol outline.
3. Quiet zone: 8 ties (2 per side) of 0.6 mm, only from data modules on grid
   lines 8-17; never from a finder pattern.
4. Every diagonal-only contact gets a 0.9 mm-neck gusset (also inside one
   component: a zero-width pinch is neither printable nor a valid solid).
5. ECC M / mask 6 minimises the weighted tie cost over all 16 (ECC, mask)
   variants; M is preferred over L unless L is > 35 % cheaper.

## D9. Lattice is a thin plate, not full-depth tunnels

The maximal visual hull of the QR view is a block pierced by full-depth tunnels.
It is the least robust solution: a 1 deg yaw error over 75 mm of tunnel shifts a
wall shadow by 1.3 mm (60 % of a module). A 3 mm plate shifts it by 0.05 mm and
prints flat with the QR in the printer's XY plane. All plate walls lie on rays
through the emitter (perspective prism), so a point source sees exact edges.

## D10. Exact BREP instead of voxels for the optical body

Letter cells are intersections of two "cone prisms" (polygon with holes swept
between two depth planes, side faces planar and containing the emitter). OCC
builds and intersects them in milliseconds, the lattice is one sewn solid, and
STEP + STL are exported for all three optical parts. The voxel solver is used
for what it is good at: feasibility bounds and failed-candidate evidence.

## D11. Three printed optical parts, one rigid body

Cap (lid + cells, printed lid-down), plinth shell (floor-down) and lattice plate
(flat) need different print orientations. The plate sits in grooves of the floor
and the lid and is captured when four M3 screws clamp the lid to the plinth
bosses; it cannot shift once assembled. The assembled exports are re-read from
disk and re-rendered for every optical check.

## D12. Validation counts a "scan attempt" as a short image pyramid

Each decoder is run on the photographed image at 1.0 / 0.7 / 0.5 / 0.35 scale,
the still-image equivalent of a scanner working on successive preview frames.
Native-scale-only rates are reported next to the pyramid rates so the choice
hides nothing. The legacy `cv2.QRCodeDetector` needs an unbroken quiet zone and
is reported for information only; acceptance uses OpenCV's ArUco-based detector
plus zxing-cpp and ZBar.

## D13. Nominal screen distance 250 mm (was 300)

Measured on the full scene: at L2 = 300 mm the bottom of the QR's bright margin
lies at v = -57 mm, 2 mm below the table top (z = -55), and the card-stand feet
shadowed its lower corners. At 250 mm the margin ends at v = -44.8 mm, 10 mm
above the table and 4 mm above the card's lower edge; words are 191 mm wide and
the QR 94 mm, still inside the brief's ranges. The feet were moved to +/-125 mm.
Requirement O9 now checks that no stationary part shadows the active image.

## D14. Integration findings fixed by measurement

| Finding (how it was found) | Fix |
|---|---|
| Lid-screw bosses near the lattice clipped 0.2 mm of the quiet zone (window-extent measurement) | bosses aligned with the QR frame; regression test on the window edges |
| Lamp-head geometry at the emitter plane projected garbage over the whole screen (first render with the mechanism) | triangles within 45 mm of the emitter are excluded from the shadow render; vane clearance is checked analytically |
| Mount holes requested "within r = 30" fell outside the plinth floor / into the lattice groove | positions moved (config shared by platter and plinth), radii 22.6 / 29.7 mm |
| 0.5 mm x 62 mm lintel over the entrance aperture ("collapsing overhang" from the slicer) | aperture opened to the top; the lid closes it |
| Off-screen voxels were treated as don't-care in the hull solver and inflated the bounds | off-screen = bright for the name views; the yaw sweep became sharper (only 45 / 135 deg clean) |
| Text IoU dropped to 0.66 for a 3 mm LED offset | it is a pure image shift: sensitivity now reports translation-registered IoU |

## D15. Module 2.2 mm and emitter 3.0 mm confirmed by a trade-off sweep

Hypothesis: the module and the emitter size were chosen from single-point
checks; a sweep could show a better point. Measured
(`feasibility_tradeoff.json`, `renders/tradeoff.png`): inside the declared
envelope every module from 1.8 to 2.6 mm passes, so a deliberately harsh stress
set was added to rank them. 1.8 mm passes 20/24 and puts the QR below the brief's
80 mm; 2.0 mm 22/24; 2.2 mm 24/24 with a >= 8 deg yaw window; 2.4 / 2.6 mm 23/24
while adding 6 / 13 mm of height. The block footprint does not change with the
module (the text width sets it). Emitter: the QR passes 6/16 at 1.0 mm, 9/16 at
1.6 mm and 16/16 from 2.3 mm, while word IoU only falls from 0.974 to 0.969 at
3.0 mm. Decision: keep 2.2 mm and 3.0 mm.

## D16. Manufacturing realism added to the validation

The first release perturbed pose, source, camera and the lattice outline. Added:
rigid play of the lattice in its grooves (0.25 mm, 0.36 deg) and of the cap on
its screws (0.2 mm, 0.15 deg); uniform print shrinkage 0.3 / 0.6 %; camera
exposure 0.5x / 1.5x; and an "as printed" cap (0.2 mm layers, features below
0.4 / 0.6 mm removed). Results in `feasibility_report.md` section 6.1. Two
findings changed the documentation: shrinkage above 0.3 % costs letter fidelity
unless the parts are scaled in the slicer, and a 1.5x over-exposed photo can
defeat OpenCV (not zxing-cpp / ZBar).

## D17. Printability fixes from the slicer report

* `rail_a` finger guards were flat 4 mm bars bridging the 34 mm channel; the
  slicer flagged "collapsing overhang". They are now 45 deg gables (no bridge, no
  support); O9 confirms they stay out of the light.
* Brims for the parts flagged "low bed adhesion" (`deck`, `led_head`,
  `rod_trunnion`, `vane_shaft`).
* The remaining hints concern deliberate 22-26 mm bridges (bearing pockets,
  snoot field stop, sled pocket, rail clamp slot); they are listed in the
  validation report and in `limitations.md` and need the physical print test.

## D18. Mesh checks measure what matters

"Watertight" does not exclude interpenetrating shells, so every STL now also
goes through MeshLab's per-face self-intersection test (0 faces in 42 files; a
positive control in the unit tests proves the test can fail). Volume agreement
with the exact BREP is judged as a mean surface deviation (volume difference /
area, <= 3.2 um) plus a 1 % scale check, because a relative-volume threshold
wrongly penalised small curved gears (0.2 % from chord sag). All 42 STEP files
are re-imported and compared with the manifest volumes.
