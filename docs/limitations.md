# Limitations, open risks and honest caveats

## Status

Release level: **simulated + print-ready geometry**. No part has been printed,
no shadow has been photographed, no phone has scanned anything. Every optical
and kinematic figure in this repository is a forward simulation of the exported
CAD files. See `test_plan.md` for the physical tests that remain.

## Things the brief asked for that are only partly met, and why

1. **"No structural bridges through critical bright QR rays" / fully clear quiet
   zone.** Impossible for any connected opaque body (design decision D2). The
   lattice uses 12 fine ties (0.45 mm) at the finder patterns, 6 ties (0.6 mm) in
   the data field, 50 corner gussets (0.9 mm neck) and 8 ties (0.6 mm) across the
   quiet zone.
   They obscure 1.9 % of the quiet-zone area and at most 25 % of any single
   bright module, never its centre. This is reported, not hidden.
2. **Optical ligaments >= 1.2 mm unless coupon-proven.** The ties are 0.45 and
   0.6 mm - thinner than the starting rule - because a 1.2 mm tie would cover
   half a 2.2 mm module. They are single / double extrusion walls; the slicer
   check confirms a toolpath on every tie, but only the optical coupon
   (`outputs/prototypes/optical_coupon.stl`) can prove they survive on the
   owner's printer. Flagged PHYSICAL_TEST_REQUIRED.
3. **The shadow in the name states is the word on a large dark block**, not the
   word alone: the QR needs a 73 mm-square area where both name images are dark,
   and no yaw-only layout can get that from the letters themselves (D3).
4. **The two words are not centred on the same screen position**: JARED sits
   16 mm left and VOGLER 16 mm right of the LED axis at the nominal 250 mm screen
   distance (each is centred on its own block shadow).
5. **Legacy `cv2.QRCodeDetector` is not an acceptance decoder.** It flood-fills
   through any quiet-zone tie; it decodes about 45 % of the stress cases. OpenCV's
   ArUco-based detector, zxing-cpp and ZBar are used for acceptance.
6. **The LED is deliberately not a point source** (3.0 mm). Letter edges are
   therefore soft (penumbra about 1.3-3.3 mm on the screen at 250 mm). Simulated IoU is
   still 0.974-0.979 because the 50 % contour stays on the geometric edge.

7. **Material: black PETG instead of black PLA+.** The owner's filaments are
   white PLA+ and black PETG. White PLA is translucent in thin sections, so every
   part that forms or touches the light is black PETG; the mechanism is white
   PLA+. PETG strings more and bridges less cleanly than PLA (check the lattice
   openings for strings; the 22-26 mm bridges stay in PLA+ in the default
   scheme), is tougher (good for the 0.45 mm ties) and keeps its shape at higher
   temperature (good near the LED). Black PETG is glossy: reflections at grazing
   incidence on the lattice walls only brighten the edges of bright modules.

## Model limitations

* Black PLA is treated as perfectly absorbing. Light scattered by the inside of
  the plinth, the lattice edges or the room is not ray-traced; ambient light is
  a uniform additive term (4 % nominal, tested to 40 %).
* The emitter is a uniform square. A real domed LED has a non-uniform, angle
  dependent apparent source; the aperture-plate option makes the source
  well-defined at the cost of brightness.
* Camera model: gamma 2.2, Gaussian blur, shot + read noise, pin-hole
  perspective. Phone ISP sharpening, moire and rolling shutter are not modelled.
  Phone-native decoders (Apple Vision, Google ML Kit) are not available here;
  the three open decoders are stand-ins.
* Print defects modelled: uniform +/-0.05 / 0.10 mm growth of the lattice
  outline, 0.3 / 0.6 % uniform shrinkage, part play within the designed
  clearances, and the cap's 0.2 mm layer staircase with features below 0.4 /
  0.6 mm removed. Stringing, elephant foot, warping and layer shift are not.
* Print shrinkage above about 0.3 % lowers the word IoU below 0.93 even with
  the LED re-aligned (0.89 at 0.6 %); scale the three sculpture parts in the
  slicer if your coupon measures more.
* FDM minimum-feature check of the letter cells is by slicing only; thin
  slivers where two curved strokes graze each other may print as fuzz.
* The mechanism simulation is kinematic with analytical load bounds; friction
  coefficients and magnet forces are stated assumptions, not measurements.

## Known risks, in order of concern

1. 0.45 mm finder ties breaking during handling (plate is captured, but exposed
   through the window). Mitigation: print two plates; the plate is replaceable
   without disturbing the rest.
2. Real LED apparent size outside 2.3-3.4 mm. Mitigation: metal aperture plates
   2.0 / 2.6 / 3.0 / 3.6 mm with a diffuser, and a movable screen.
3. Inter-reflections inside the hollow plinth lowering QR contrast. Mitigation:
   entrance aperture clears the ray bundle by only 3 mm; matte spray or flock
   paper inside the shell if contrast is low.
4. LED height error clipping letter feet (tolerance +2.5 / -1.5 mm).
5. PrusaSlicer prints stability hints (bridging) for 6 mechanism parts that are
   deliberately printed without supports: 22-26 mm bridges over bearing pockets
   (`cam`, `turntable`), the snoot field stop, the sled pocket, the rail clamp
   slot and the deck. Untested on a real printer; enable build-plate supports for
   a part whose bridge sags.
6. PLA creep of the 0.6 mm quiet-zone ties under the lattice's own 12 g: stress
   is negligible, but heat (car, window sill) will warp a 3 mm plate.

## Geometry constraints worth knowing

* Screen distance: at 250 mm the whole QR quiet zone lands on a card standing on
  the same table (its lower edge is 10 mm above the table). Beyond about 300 mm
  the lowest part of the margin falls on the table top; project onto a wall from
  the table edge or raise the device.
* The sculpture is 115 mm tall and sweeps a 159 mm circle: larger than the
  100 mm starting envelope because the QR needs 2.2 mm modules (73 mm window)
  and the block must hide it from both name directions.
* The three 170 mm base parts need a 180 mm bed (5 mm margin each side); no
  split variant is modelled.
* One exhibition cycle takes 6.67 crank turns (not one): the knob had to sit in
  the base corner outside the sculpture's sweep, which forced a 12-tooth pinion
  and an idler. Each dwell is about 1 turn wide, the shutter-open window about
  0.4 turn.

## Optional departure, not used

A clear carrier (0.2-0.5 mm PET / acetate film bonded behind the lattice) would
hold every island without any tie and makes the QR indifferent to emitter size.
It is a non-PLA optical element and is therefore documented only as an upgrade;
the `qr.tie_width*` parameters can be set so the ties are snipped after bonding.
