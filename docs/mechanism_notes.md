# UMBRA MECHANICA - mechanism engineering notes

Status: **simulated (kinematics + CAD interference + analytical loads); nothing here is physically
validated.**  Every number below is produced by code in this repository
(`src/umbra/mechanism.py`, `src/umbra/simulate.py`, `src/umbra/cad/*`) and can be regenerated with

```bash
python scripts/build_mechanism.py            # STEP + STL + manifest + motion report (about 90 s)
python -m umbra.simulate --config configs/default.yaml
pytest -q tests/test_mechanism.py tests/test_gears.py
```

Outputs: `outputs/step/mech_*.step`, `outputs/stl/mech_*.stl`, `outputs/stl/mech_manifest.json`,
`outputs/step/mech_assembly.step`, `outputs/motion/{motion_report.json, motion_table.csv, *.png,
motion_preview.gif}`.  All parameters live in `configs/mechanism.yaml`.

## 1. Architecture (as built in CAD)

```
knurled knob + finger pin (LED-side corner, vertical shaft)
  -> crank pinion z12 (x = +0.35)  -> idler z22 -> cam gear z80        m 1.5, 20 deg, ratio 6.667 : 1
  -> face cam disc (dia 123 x 16 mm), one revolution = one exhibition cycle
       top groove    -> roller (2 x MR63ZZ) on a translating rack slider -> pinion z16 (x = +0.2) on the turntable hub
       bottom groove -> roller (1 x MR63ZZ) on a dovetail follower -> M3 push rod along the LED rail
                        -> barrel trunnion + crank arm on a vertical torsion shaft -> swinging vane at the LED
  turntable on an M8 dead shaft with two opposed 608 bearings; magnetic detents at 0 / 45 / 90 deg
```

Fixed frame: origin on the turntable axis at the **platter top (z = 0)**, +X LED -> screen, +Z up.
Output yaw is positive counter-clockwise seen from above.  States: JARED 0 deg, QR 45 deg, VOGLER 90 deg
(read from `cfg.states`; theta_q stays a parameter - see section 4 for why 45 deg is the right one).

| quantity | value |
|---|---|
| base body | 170 x 170 mm, deck top z = -7, floor bottom z = -52 (45 mm tall), 3 mm feet -> table at z = -55 |
| platter | dia 120 x 6 mm, top at z = 0, nothing on the axis above z = -0.7 (bolt head recessed) |
| crank turns per cycle | 6.667 (80 / 12) |
| follower travel | 18.850 mm = R_pitch (12 mm) x pi/2 |
| cam roller-centre radius | 32.00 mm (yaw 0) ... 50.85 mm (yaw 90) |
| max pressure angle, turntable groove | 28.5 deg (limit 30) |
| max pressure angle, shutter groove | 29.5 deg (limit 30) |
| shutter fully-open window | 22 / 20 / 22 deg of cam = 147 / 133 / 147 deg of crank (JARED / VOGLER / QR) |
| peak crank torque (estimate) | 0.039 N m -> 4.3 N on the finger pin (r = 9 mm), 2.8 N on the knob rim |
| detent | peak 0.084 N m, stiffness 0.99 N m/rad, estimated dead band +/-0.23 deg |
| printed mass (estimate) | 623 g for all 36 printed parts incl. LED arm, screen feet and coupons |

## 2. Stack levels (z, mm) - `umbra.mechanism.levels(cfg)`

| level | z | level | z |
|---|---|---|---|
| platter top / bottom | 0 / -6 | mid plate top / bottom | -24 / -26.5 |
| M8 head (5.3 mm) | -0.7 ... -6.0 | cam top / bottom | -27 / -43 |
| upper 608 | -6 ... -13 | cam centre recess floor | -33.5 |
| pinion face (10 mm) | -14.5 ... -24.5 | cam 608 | -35 ... -42 |
| lower 608 (in the hub) | -26 ... -33 | shutter follower layer | -43.8 ... -48.8 |
| deck top / bottom | -7 / -10 | floor top / bottom | -49 / -52 |
| rack slider | -15.5 ... -23.5 | M8 x 45 bolt end / nut | -51 / -45.4 ... -52 |

Dead shaft: an **M8 x 45 hex bolt inserted from the top**; its head sits recessed in the platter and
clamps, through `spacer_a` (13 mm) and `spacer_b` (2 mm), the inner races of the two hub bearings and of
the cam bearing against a boss of the base floor, into an M8 nut captured under the floor.  The two hub
pockets are opposed (upper opens upward, lower opens downward), so the turntable is retained axially in
both directions without extra parts and the single off-axis detent magnet (0.17 N m tipping moment) is
carried by rolling elements, not by a rubbing thrust ring.  A 0.5 mm safety ring under the platter only
touches if the sculpture is knocked.

## 3. Motion program (`motion_program(cfg)`)

Cam angle 0 = centre of the JARED dwell.  Law: quintic 3-4-5, `s(u) = 10u^3 - 15u^4 + 6u^5`
(zero velocity and acceleration at both ends).  Shutter: 3 deg closed guard at both ends of every dwell,
15 deg opening / closing ramps with the same law.

| segment | cam deg | crank deg | output |
|---|---|---|---|
| dwell JARED | -29 ... 29 (58) | 387 | 0 deg, shutter open for cam -11 ... 11 |
| move | 29 ... 121 (92) | 613 | 0 -> 90 deg (passes 45 deg with the shutter closed) |
| dwell VOGLER | 121 ... 177 (56) | 373 | 90 deg, open 139 ... 159 |
| move | 177 ... 219 (42) | 280 | 90 -> 45 deg |
| dwell QR | 219 ... 277 (58) | 387 | 45 deg, open 237 ... 259 |
| move | 277 ... 331 (54) | 360 | 45 -> 0 deg |

Measured on the sampled cycle (cam step 0.05 deg = 0.33 deg of crank): the cam-defined output equals
0 / 90 / 45 deg exactly (error 0) across every shutter-open window; the shutter fraction is exactly 0
whenever the output moves; the guard between any shutter opening and any output motion is 3 deg of cam
(20 deg of crank) on both sides, so **reverse cranking is equally safe** (grooves are captured and the
timing is symmetric).  Forward direction (knob counter-clockwise seen from above) is engraved as an
arrow on the deck.  At 1 crank rev/s: peak output speed 108 deg/s, peak acceleration 430 deg/s^2.

Allocation study (same cam, numbers from `CamGeometry.summary()`):

| variant | main pressure angle | shutter pressure angle | open windows (cam deg) |
|---|---|---|---|
| **chosen** 58 / 92 / 56 / 42 / 58 / 54, quintic, 15 deg ramps | 28.5 | 29.5 | 22 / 20 / 22 |
| same allocation, cycloidal law | 30.1 | 31.1 | 22 / 20 / 22 |
| brief's starting point 34 / 90 / 38 / 54 / 44 / 100, 8 deg ramps | 29.1 | **46.5** | 12 / 16 / 22 |
| chosen allocation, cam radius at yaw 0 = 28 mm (smaller cam) | 31.2 | 29.5 | - |
| chosen allocation, cam radius at yaw 0 = 24 mm | 34.3 | 29.5 | - |
| theta_q = 135 deg (0 -> 90 -> 135 -> 0) on the same cam | **51.9** | - | travel 28.3 mm |

Decisions: quintic beats cycloidal (peak velocity coefficient 1.875 vs 2.0); the dwells were lengthened
because the shutter ramps, not the turntable moves, were the binding constraint; theta_q = 45 deg needs
only 90 deg of output range (18.85 mm travel) where 135 deg would need 28.3 mm and an unbuildable cam.

## 4. Cam (`cad/cam.py`, `CamGeometry`)

* Radial translating followers, zero offset.  Pitch curves by inverse kinematics in the rotating cam
  frame: `p(phi) = Rz(-sense * phi) (s(phi) u)`; pressure angle from the pitch-curve normal
  (closed form `tan(alpha) = (ds/dphi) / s` verified in `tests/test_mechanism.py`).
* Groove walls = swept roller envelope: pitch curve +/- (roller radius 3.0 + clearance 0.15 [+ 0.05 mm
  relief inside dwells]) along the normal, built as periodic splines; top groove 7.4 mm deep,
  bottom groove 5.0 mm deep, 3.6 mm web between them.
* Radius of curvature of the pitch curves: turntable groove min 16.8 mm (convex) / 34.3 mm (concave);
  shutter groove min 7.5 / 9.1 mm; roller radius 3 mm -> no undercut, no cusps.
* Walls: top groove to centre recess 12.3 mm, to gear root 4.1 mm; bottom groove to gear root 2.6 mm.
* Gear rim m 1.5 z80 on the lower 8 mm; the upper 7 mm is a smooth band with recessed marks read through
  a window in the -X wall: a shallow recess spans each shutter-open window and 1 / 2 / 3 slots identify
  JARED / VOGLER / QR ("stop cranking while the recess is in the window").
* Face cam vs barrel cam: a barrel cam needs radius >= 38 mm for 30 deg (v_max = 22.0 mm/rad), i.e. a
  dia 76 mm drum with a horizontal axis - it does not fit the 35-60 mm base height and its groove
  cannot be printed without support.  The face cam is 16 mm thick and prints flat.
* Rack slider vs oscillating lever + sector: a lever (sector radius 48 mm, swing 22.5 deg, roller arm
  48 mm) removes the sliding guide but adds a sector gear and a pivot, and its arc motion makes the
  pressure angle position dependent.  The slider's guide friction costs 19 % follower force at worst
  (`guide_jam_margin_min` 0.81, jams only below 0), so the brief's preferred rack was kept.

## 5. Gears (`cad/gears.py`) - real involute flanks, verified meshes

| gear | m | z | x | pitch r | tip r | root r | note |
|---|---|---|---|---|---|---|---|
| cam gear | 1.5 | 80 | 0 | 60.0 | 61.5 | 58.125 | rim of the cam disc |
| idler | 1.5 | 22 | 0 | 16.5 | 18.0 | 14.625 | on a printed 8 mm pin, tip also held by the mid plate |
| crank pinion | 1.5 | 12 | +0.35 | 9.0 | 11.03 | 7.65 | undercut-free needs z >= 11.1 at this shift; tip land 0.51 mm |
| turntable pinion | 1.5 | 16 | +0.20 | 12.0 | 13.8 | 10.425 | undercut-free needs z >= 13.7 |
| rack | 1.5 | 9 teeth | - | pitch line 12.3 mm from the axis | | | standard rack, 8 mm thick |

Centre distances: cam-idler 76.6 mm, idler-crank 26.09 mm (working distance of the shifted pair,
`inv(alpha_w) = inv(alpha) + 2 tan(alpha) (x1 + x2) / (z1 + z2)`, plus 0.10 mm allowance per mesh).
Crank axis (-69.5, 69.5), idler axis (-44.39, 62.43).  Tooth thinning 0.075 mm per gear.
2-D mesh scans (shapely, `simulate.gear_checks`): zero interference and minimum flank gap 0.105 mm for
cam/idler/crank over three tooth pitches, 0.070 mm for rack/pinion over the full 0-90 deg; rack contact
ratio 1.66; 2.5 tooth pitches of rack remain beyond the mesh point at both ends of travel.
CAD solids use spline flanks through the same vertices as the checked outlines.

Why 12 teeth and an idler: the optics needs the knob outside r = 84 mm (sculpture sweep), i.e. in the
corner.  A 20-tooth pinion there (first attempt, 4 : 1) intersected the base wall by 880 mm^3 in the
boolean check; the 12-tooth shifted pinion clears the wall by 1.5 mm, keeps the knob rim at r = 84.3 mm
and makes the drive lighter (6.67 turns per cycle).

## 6. Turntable, mount interface and hard stops (`cad/turntable.py`)

* Platter dia 120 x 6, hub boss dia 30, pinion face 10 mm, lower boss dia 28.
* **Sculpture interface (body frame, platter top):** dowel holes dia 4.1 x 4 deep at (19.09, 12.02)
  and (-26.87, 12.73) for two loose dia 4 x 8 pins (radii 22.6 and 29.7 mm: only one yaw fits); M3
  clearance holes with nut traps underneath at (-12.02, -19.09) and (-12.73, 26.87).  These positions
  were moved during integration so that all four lie inside the plinth floor, clear of the lattice
  groove, the entrance wall and the lid-screw bosses; the sculpture floor has matching dia 4.2 through
  holes and two M3 clearance holes; nothing protrudes above z = 0.  Config: `mechanism.mount.*`
  (read by both the platter and the plinth builder).
* Pointer notch on the platter rim at body azimuth 180 deg; deck engraving J / QR / V at 180 / 225 /
  270 deg plus 15 deg ticks.
* Hard stops: a 4 mm key on the hub runs in an arc relief of the deck hole; boolean check: free at
  -3.5 / 93.5 deg, contact from about -4.2 / 94.2 deg.

## 7. Magnetic detents

Owner's 12.7 x 3.175 mm discs: **1 in the platter** (r = 47 mm, body azimuth 180 deg, dropped in from
the top, 0.8 mm printed floor below it, screw-fastened cap above) and **3 in bosses under the deck** at
180 / 225 / 270 deg (+0.05 / 0 / -0.05 deg compensation for the pull of the neighbouring magnet),
inserted from below, magnet top 4.2 mm under the deck surface, screw-fastened caps below.
**Polarity: every magnet N pole up** (they attract through the gap).  Pockets dia 13.0 x 3.4
(coupon-tunable: `magnet.pocket_d`).

Model (stated assumption, not a measurement): Coulombian surface-charge model, each pole face carries
+/- Br / mu0, pairwise Coulomb sum over the four face pairs (360 points per face, converged to < 1 %),
Br = 1.25 T (N38-N42 range), ideal rigid magnetisation, no steel nearby.

| air gap between magnets | axial attraction | peak detent torque (r = 47) | stiffness |
|---|---|---|---|
| 2.6 mm | 9.4 N | 0.206 N m | 3.3 N m/rad |
| 4.0 mm | 6.2 N | 0.140 N m | 1.9 N m/rad |
| **6.0 mm (chosen)** | **3.6 N** | **0.084 N m** | **0.99 N m/rad** |

6.0 mm was chosen so that crossing the QR detent in the middle of the fast 0 -> 90 move costs
0.039 N m at the crank (the first iteration - 2.6 mm gap, 4 : 1 ratio - needed 0.15 N m) while the stiffness still gives a friction dead
band of 0.004 N m / 0.99 N m/rad = +/-0.23 deg (two 608, 0.002 N m each - assumption).  Pocket position
tolerance adds 0.12 deg per 0.1 mm.  Rack peak tooth force 8.1 N vs 45 N allowable (Lewis, PLA 50 MPa,
safety 4): the detent cannot skip or stall the drive.  If a detent proves too weak or too strong, change
`magnet.deck_cover` (shim the deck magnets) - no other part changes.

Backlash budget at the output (`backlash_budget`): free play +/-1.07 deg while moving, +/-1.31 deg in a
dwell (0.30 mm groove clearance + 0.05 mm dwell relief + 0.15 mm rack backlash, divided by 12 mm); this
is deliberate so that the magnets, not the cam, set the final angle for cam radius errors up to
+/-0.275 mm (0.48 deg per 0.1 mm).  Without magnets the dwell angle would only be guaranteed to
+/-1.31 deg, i.e. outside the +/-1 deg optical window - the detents are functional parts, not optional.

## 8. Rack slider / follower (`rack_slider`)

L-shaped slider, 8 mm thick: rack bar (pitch line 12.3 mm from the axis, back face at 20.6 mm) plus a
foot carrying the roller on the follower line (+Y).  Guidance: a 3 x 1.6 mm rib under the bar runs in a
blind groove of the mid plate (0.2 mm per side, coupon-tunable `slider.running_clearance`); anti-lift:
two pads under the deck 0.5 mm above the slider; the mid plate separates it from the rotating cam.
Roller: **2 x MR63ZZ (3 x 6 x 2.5) on an M3 x 16 button-head screw**, self-tapped 7 mm into the foot
(chosen over a plain pin: rolling contact on printed groove walls, 1 EUR of standard hardware,
replaceable; a 6 mm brass spacer on the same screw is the fallback).  Rack offset from the roller line
gives a 12.3 mm couple, reacted over the 68 mm slider length.

## 9. Mechanical light shutter (`cad/shutter.py`)

Chain: bottom cam groove (roller-centre radius 52.4 mm open / 48.4 mm closed, travel 4.0 mm) ->
dovetail follower under the cam, translating along -X (45 deg dovetail rails printed into the base
floor, anti-lift without touching the cam) -> **M3 threaded rod** screwed into a nut captured in the
follower, leaving the base through the -X wall at z = -45.6 and running in the open channel of the LED
rail -> barrel trunnion (two M3 nuts set the length) on a 7.7 mm crank arm of a vertical printed
torsion shaft (dia 7.9, in a tube that is part of the mast sled) -> vane.

Vane: 26 x 66 x 1.6 mm plate (z = 56 ... 122) on a 45 mm arm, swing 30.1 deg, closed centre on the
optical axis 14.2 mm ahead of the aperture, open centre 23.2 mm to the side; the vane shaft axis is at
(-236.2, 6.0), i.e. on the same sled as the LED mast, so LED distance adjustment moves both together
(re-set the two trunnion nuts afterwards).  Nearest approach of the vane to the snoot face 1.2 mm; it
never touches the LED (>= 15 mm from the die).

Ray check (`simulate.shutter_optics`: 25 points on the 3.0 mm source x 441 points on the snoot field
stop, LED height -15 / 0 / +15 mm):

| state | result |
|---|---|
| closed | 100 % of direct rays blocked; overlap beyond the outermost ray 2.8 mm lateral, 7.9 mm vertical |
| open | 0 % obstructed; clearance between the light cone and the vane 5.5 mm |
| linkage play at the vane | +/-1.46 mm (0.3 mm groove clearance + 0.2 mm joints, x 45 / 7.7) < both margins |
| vane hub / post | top at z = 62, 8 mm below the lower edge of the illuminated field at that x |

Stray light: the snoot is a closed box; the only other opening is the top slot around the aperture
plate tab (points upward, away from scene and screen).  No direct ray gets past the closed vane; what
remains is light diffusely reflected by the matte-black vane and snoot face and escaping sideways
through the 1.2-5.8 mm gap between them - second order, not quantified here (dark-room leak test is
PHYSICAL_TEST_REQUIRED).  Heat: only light that has already passed the aperture reaches the vane
(estimate <= 0.05 W, irradiance about 160 W/m^2 -> < 10 K rise); aluminium tape on the LED-facing side
is an optional, labelled extra.

Alternative documented but **not built as the primary solution**: a cam-actuated microswitch (roller
lever switch riding the same bottom groove or the indicator band) in the low-voltage LED lead.  It
gates the light with identical timing but it is **not a physical optical shutter** and must not be
described as one.

## 10. Base, guards, indicators (`cad/base.py`)

* `base_shell` (floor + 3 mm walls + six dia 10 posts + dead-shaft boss + idler pin + crank journal pin +
  dovetail rails), `mid_plate` (2.5 mm), `deck` (3 mm, with hanging posts, slider pads, three magnet
  bosses).  Six M3 x 40 countersunk screws from the deck top clamp deck, mid plate and base into nuts
  seated 8 mm up inside the posts from below.
* No finger-accessible pinch points: all gears are under the deck; the only openings are 3 mm slots
  (inspection grille over the idler mesh in deck + mid plate, grille in the -Y wall showing the cam
  rim), the 24 x 9 mm indicator window in the -X wall (cam rim is 23 mm behind it), the crank shaft
  bore and the 4.2 mm rod hole.
* Deck engraving (0.6 mm deep, Inter Bold): UMBRA, JV, J / QR / V state marks with 15 deg ticks, a
  forward-crank arrow around the knob.
* Optical keep-outs handed over by the optics workstream, measured on the CAD
  (`simulate.keepout_checks`): platter radius 60.0; highest base point for x > 0, |y| < 60 is the deck
  at z = -7 (limit -4); nothing but the crank is above z = 0 within r < 100; crank top z = +20.5
  (limit +25), all of it at x < -55.5; closest crank point to the axis 84.3 mm (limit 84).
  **Deviation:** the request "|y| > 70" is not met - the 28 mm knob spans |y| = 55.5 ... 83.5 because a
  meshing pinion needs 12.5 mm to the wall.  At the nominal screen distance (250 mm) its point-source
  shadow lands >= 131.5 mm from the screen centre line and below z = -71 mm on the screen, i.e. outside
  the plinth shadow (+/-116.9 mm) and below the platter shadow line (-48.6 mm); the limits are computed
  from the optical layout, and the full shadow-scene render (validation requirement O9) confirms that no
  fixed part shadows the active image.  The cranking hand is further out still.

## 11. LED arm (`cad/lighting.py`)

* `rail_a` (bolted under the base floor with 2 x M3, 130 mm channel + rod rests + two finger-guard
  arches), `rail_b` (160 mm, half-lap + 2 x M3, clamp slot, 5 mm distance scale), table-level U channel
  40 mm wide.  `mast_sled` slides in the channel (LED distance +/-20 mm, two M3 x 20 clamp screws from
  below through the slot) and carries the column socket and the vane-shaft tube.  `mast_column`
  (14 x 20 x 154 mm, 5 mm height scale), `led_carriage` (pinch clamp with one M4 x 25: LED height
  +/-15 mm), `led_head` (pitch hinge on an M3 x 50, +/-10 deg), `snoot`, four `aperture_plate_*`,
  two `screen_foot` (5.2 mm slot, card face on x = `optics.screen_distance` = +250, feet at
  y = +/-125 under the ends of an A4-landscape card, outside the QR window).
* LED position: die at (-300, 0, +92).  Heat-sink front face at x = -303.1, aperture / diffuser slot
  at x = -295 (5 mm ahead of the die), field stop at x = -285 sized for +/-20 deg horizontal and
  +10 / -22 deg vertical field for the 3.0 mm nominal source, vane 1.2 mm ahead of that.
* LED: 2 x 2 mm-die class white power LED on a 20 mm star MCPCB (Cree XP-L / XM-L2, Luminus SST-40
  class), 350 mA.  The star is screwed (or thermally bonded) to a **bought 50 x 50 x 3 mm aluminium
  plate** (drill 4 x dia 3.4 on a 40 mm square; four M3 x 20 + nuts clamp snoot, plate and head
  bracket).  Estimate: about 0.7 W of heat, 50 cm^2 of plate, h = 8 W/m^2K -> +19 K over ambient
  (44 degC at 25 degC); the printed head touches the plate only along two 7 mm ribs.  PLA is
  acceptable at 350 mA; PETG is recommended for `led_head` and `snoot` above that.
* Aperture plates: the effective source is a diffuser disc (PTFE tape or 1 mm opal film) directly
  behind an aperture of 2.0 / 2.6 / **3.0** / 3.6 mm (the optics decode window is 2.3-3.4 mm; a
  bare 2 x 2 mm-die domed LED needs no aperture at all).  Irradiance on the plate 5 mm from a 1 W LED is of
  order 4 mW/mm^2, enough to soften PLA locally, so **operate with plates cut from 0.3-0.5 mm
  aluminium or brass (same 24.8 x 32 mm outline, painted matte black)**; the printed plates are drilling
  templates / low-current (<= 100 mA) alignment aids and are labelled as such in the manifest.
* Electrical facts for `docs/wiring.md`: USB 5 V (>= 0.5 A) -> inline switch -> series resistor ->
  LED+ ; LED- -> USB GND.  Vf about 2.95 V at 350 mA -> R = (5 - 2.95) / 0.35 = 5.9 ohm: use 5.6 ohm
  (0.37 A, 0.75 W dissipated - a 2 W part) or 2 x 12 ohm 1 W in parallel (0.34 A).  An AMC7135-type
  350 mA regulator also works but burns the same 0.7 W in a SOT-89.  26-24 AWG silicone wire; strain
  relief by a cable tie through the 4 x 2.2 mm slot in the mast column at z = +54 ... +56 (below the
  carriage travel); no bare lithium cells; a commercial USB power bank is the battery option.

## 12. Load estimate (`mechanism.load_estimate`) - analytical, with these assumptions

Total yaw inertia 6.0e-4 kg m^2 (4.5e-4 sculpture, computed from the exported meshes at their sliced
mass of 168 g + screws, + turntable estimate), crank at
1 rev/s, detent torque from section 7, bearing drag 0.002 N m per bearing pair, PLA-on-PLA guide
friction mu = 0.25 with geometry factor 1 + 2 x 12.3 / 60, 92 % efficiency per printed mesh, 0.5 N
lumped shutter follower force.  Results: peak inertial torque 0.004 N m (negligible), peak detent load
0.084 N m, peak rack force 8.1 N, peak follower force 9.3 N, peak cam torque 0.21 N m, **peak crank
torque 0.039 N m** (at cam 78.9 deg, leaving the QR detent mid-move), mean 0.008 N m.  Measured torque
is PHYSICAL_TEST_REQUIRED.

## 13. Simulation report (`outputs/motion/motion_report.json`)

40 checks PASS, 0 FAIL, 4 INFO / DEVIATION (knob lateral offset, motion-law comparison, shutter
geometry, yaw window without detents).  Besides the items above it contains: 3-D boolean interference
of 30 moving and 17 static part pairs at nine cam angles (worst overlap 0.005 mm^3, threshold 0.5), an
all-pairs sweep was clean at cam 0 during development, every printed part is a single valid solid whose
print-oriented bounding box fits 180 x 180 x 180 mm, STL files are watertight single bodies and STEP
round-trip volumes match (manifest, `--roundtrip`).

## 14. Printed parts

Material: white PLA+ for the mechanism, black PETG for the light-path parts (`led_head`, `snoot`, `shutter_vane`) - see `print_settings.md`; 0.4 mm nozzle, 0.2 mm layers unless noted.  Mass in this table = volume x
1.24 g/cm^3 x an assumed solid fraction per part; the masses and times actually produced by the slicer
are in `docs/print_settings.md` (generated from `outputs/validation/slicing_report.json`).

| part | qty | print bbox (mm) | est. mass (g) | print orientation | supports / bridges | settings |
|---|---|---|---|---|---|---|
| `base_shell` | 1 | 170 x 170 x 42 | 76 | floor on the bed | none; 24 mm window bridge | 3 perimeters, 15 % |
| `mid_plate` | 1 | 163 x 163 x 2.5 | 77 | flat, groove up | none | solid |
| `deck` | 1 | 170 x 170 x 17 | 63 | top face on the bed | none | 4 perimeters, 20 % |
| `cam` | 1 | 123 x 123 x 16 | 88 | bottom face on the bed | 22 mm bearing-pocket bridge | 5 perimeters, 25 % |
| `turntable` | 1 | 120 x 120 x 33 | 41 | platter top on the bed | 22 mm pocket-shoulder bridge | 4 perimeters, 30 % |
| `rack_slider` | 1 | 26 x 69 x 11.7 | 8 | top face on the bed | none | solid |
| `spacer_a`, `spacer_b` | 1 + 1 | dia 11.5 x 13 / 2 | 1 | axis vertical | none | solid |
| `magnet_cap` | 4 | 13 x 26 x 2 | 0.7 | countersinks on the bed | none | solid |
| `idler_gear` | 1 | 36 x 36 x 16.2 | 6 | gear face on the bed | none | 5 perimeters, 40 % |
| `crank_shaft` | 1 | 22 x 22 x 45 | 6 | pinion on the bed | none | solid |
| `crank_knob` | 1 | 28 x 28 x 26 | 5 | socket face on the bed | none | 3 perimeters, 20 % |
| `shutter_follower` | 1 | 36 x 16 x 7.5 | 4 | flat | none | solid |
| `vane_shaft` | 1 | 112 x 16 x 7.3 | 7 | on its flat | none | solid |
| `shutter_vane` | 1 | 70 x 26 x 57.8 | 4 | plate on the bed | none | 3 perimeters |
| `rod_trunnion` | 1 | 9 x 9 x 10.5 | 0.6 | head on the bed | none | solid |
| `rail_a` / `rail_b` | 1 + 1 | 173 x 60 x 16.5 / 160 x 40 x 11 | 22 / 19 | floor on the bed | 32 mm arches | 3 perimeters, 20 % |
| `mast_sled` | 1 | 128 x 31 x 102 | 41 | underside on the bed | 25 mm pocket roof | 4 perimeters, 25 % |
| `mast_column` | 1 | 154 x 20 x 14 | 32 | lying | none | 4 perimeters, 30 % |
| `led_carriage` | 1 | 46 x 32 x 24 | 14 | as modelled | none | 4 perimeters, 30 % |
| `led_head` | 1 | 17 x 47 x 46 | 7 | -Y edge on the bed | none | 4 perimeters (PETG > 350 mA) |
| `snoot` | 1 | 50 x 50 x 18 | 7 | flange on the bed | 26 mm field-stop bridge | 3 perimeters (PETG > 350 mA) |
| `aperture_plate_2p0/2p6/3p0/3p6` | 4 | 32 x 25 x 1 | 1 | flat | none | templates - see section 11 |
| `screen_foot` | 2 | 42 x 70 x 22 | 22 | flat | none | 2 perimeters, 10 % |
| 8 coupons | 1 each | <= 96 x 42 x 16 | 46 total | flat | none | as the parts they stand for |

Largest part 170 x 170 mm: fits the 180 mm bed with 5 mm margin.  If a printer cannot use the full
bed, the three 170 mm parts (`base_shell`, `deck`, `mid_plate`) have to be split along x = 0 and joined
with two straps on the posts - that split variant is **not modelled yet**.

## 15. Hardware (bought)

| item | qty | used for |
|---|---|---|
| 608 bearing 8 x 22 x 7 (2RS / ZZ) | 3 | 2 in the turntable hub, 1 in the cam |
| MR63ZZ bearing 3 x 6 x 2.5 | 3 | 2 turntable roller, 1 shutter roller |
| M8 x 45 hex bolt (ISO 4017) + M8 nut | 1 + 1 | dead shaft |
| N-grade disc magnet 12.7 x 3.175 mm | 4 | detents (owner's stock) |
| M3 x 40 countersunk + M3 nut | 6 + 6 | deck / mid plate / base |
| M3 x 6 countersunk (self-tapping into PLA) | 6 | three magnet caps under the deck |
| M3 x 5 countersunk (or M3 x 6 shortened by 1 mm) | 2 | platter magnet cap (3.1 mm of thread depth under the cap) |
| M3 x 16 button head / M3 x 8 button head | 1 / 1 | turntable roller / shutter roller |
| M3 x 12 cap screw | 1 | knob |
| M3 nut + M3 x 10...12 screw, dia 4 x 8 dowel pin | 2 + 2, 2 | sculpture on the platter |
| M3 threaded rod, about 200 mm, + 4 M3 nuts | 1 | shutter push rod (1 captured, 1 jam, 2 trunnion) |
| M3 x 10 countersunk + nut / M3 x 6 countersunk + nut | 2 + 2 / 2 + 2 | rail to base / rail lap joint |
| M3 x 20 + nut (+ washer) | 2 + 2 | sled clamp |
| M3 x 10 (self-tapping) | 3 | column socket (2), vane hub set screw (1) |
| M4 x 25 + nut, M3 x 50 + nut | 1 + 1, 1 + 1 | carriage pinch clamp, pitch hinge |
| M3 x 20 + nut | 4 + 4 | snoot + heat-sink plate + head |
| aluminium plate 50 x 50 x 3, LED on 20 mm star, thermal pad, 5.6 ohm 2 W, switch, USB lead | 1 each | light source |
| metal aperture plate(s), PTFE tape / opal film, 4 rubber feet dia 12 x 3, plastic-safe grease, matte card | - | optics / base |

## 16. Assembly order (teardown is the reverse)

1. Base: press the M8 nut into the floor pocket; seat six M3 nuts in the posts and two in the rail
   bosses.
2. Shutter follower: fit the MR63ZZ with the M3 x 8, slide the follower into the dovetail from the
   centre, screw the M3 rod through the wall hole into the captured nut, lock with the jam nut.
3. Press a 608 into the cam; set the follower to r = 52.4 (open) and lower the cam, home dot towards +Y,
   so the roller enters the bottom groove.  Idler gear on its pin, crank shaft on its journal pin.
4. Mid plate over posts, idler pin and crank shaft.
5. Rack slider with its roller stack: roller through the mid-plate slot into the top groove, rib into
   the guide groove.  Grease groove walls, rib and teeth sparingly (keep grease off optical parts).
6. Deck: three magnets **N up** into the bosses, caps on; lower the deck, six M3 x 40.
7. Turntable: lower 608 from below, `spacer_a`, upper 608 from the top; two M3 nuts into the traps under
   the platter; magnet **N up** + cap.  Put `spacer_b` on the cam bearing through the deck hole.  With
   the cam at home (one slot visible in the window, JARED) lower the turntable with its rim notch on the
   **J** mark; insert the M8 bolt from the top and tighten until the hub turns freely without play.
8. Knob on the square, M3 x 12.  Turn one full cycle by hand: the notch must stop on J, V, QR with the
   recess in the window.
9. Rails, sled, column, carriage, head, heat sink, snoot; vane shaft from below into the sled tube,
   trunnion in the crank arm, rod through the trunnion; vane hub on the shaft flat.  With the cam in a
   dwell (shutter open) set the trunnion nuts so the vane stands 23 mm aside; check that it covers the
   field stop symmetrically when the indicator shows a move.

## 17. Calibration coupons (`cad/calibration.py`) -> config keys

`coupon_clearance_plate` + `plug` (0.15 ... 0.35 mm per side: `slider.running_clearance`, bushing
fits), `coupon_bearing` (22.0 / 22.1 / 22.2 pockets: `turntable.bearing_fit`; 8.2 / 8.3 / 8.4 shaft
holes), `coupon_magnet` (12.9 / 13.0 / 13.1: `magnet.pocket_d`, 0.8 mm skin, cap seat),
`coupon_fasteners` (M3 clearance, pilots, nut traps, M8 nut), `coupon_rack_bed` + `rack` + `pinion`
(tooth engagement and backlash of the real m 1.5 profile: `pinion.backlash`).  The optical strut and QR
module coupons belong to the optics workstream.

## 18. Engineering log

| hypothesis | measured | decision |
|---|---|---|
| 4 : 1 crank ratio with a z20 pinion in the corner | boolean interference with the base wall 880 mm^3 | z12 (x = +0.35) pinion + z22 idler, 6.67 : 1 |
| brief's cam allocation with 8 deg shutter ramps | shutter pressure angle 46.5 deg | longer dwells, 15 deg ramps -> 29.5 deg |
| magnets 2.6 mm apart | 0.21 N m detent, 0.15 N m at the crank when crossing the QR detent | 6 mm gap: 0.084 N m, 0.039 N m at the crank |
| single 608 + thrust ring | friction 0.03 N m would give a +/-1.9 deg dead band at 1 N m/rad | two opposed 608 in the hub (rolling support of the tipping moment) |
| vane on a 31 mm arm, perpendicular when closed | open vane cut 150 mm^3 into the snoot | 45 mm arm, plate perpendicular to the arm, pushed forward until 1.2 mm clear over the whole swing |
| 24 mm wide vane | closed overlap 2.5 mm vs +/-1.5 mm linkage play | 26 mm vane: 3.3 mm (2.8 mm with the final 3.0 mm source) |
| dwell relief 0.15 mm | free play +/-1.79 deg | 0.05 mm: +/-1.31 deg, still absorbs +/-0.275 mm cam error |
| neighbouring deck magnet biases the detent | +/-0.048 deg at JARED / VOGLER | pockets shifted +/-0.05 deg -> 0.002 deg |

## 19. Open risks / PHYSICAL_TEST_REQUIRED

* Magnet grade unknown (Br assumed 1.25 T): detent torque scales with Br^2; tune with deck shims.
* Detent accuracy (+/-0.23 deg estimate) depends on real bearing drag and slider freedom; measure the
  dwell repeatability with a pointer or with the optical test.
* Printed m 1.5 teeth, 0.51 mm tip land on the crank pinion, 22 mm pocket bridges: print the coupons first.
* Push-rod linkage needs one adjustment after any LED distance change; its play (+/-1.5 mm at the vane)
  is inside the margins only if the groove clearance prints near 0.3 mm.
* PLA parts near the LED are limited to 350 mA; metal aperture plates are required for operation.
* No split variant of the 170 mm parts; no slicer run was done for the mechanism parts in this workstream.
* 100-cycle wear screen, measured crank torque, dark-room shutter leak test and magnet retention check
  have not been performed.
