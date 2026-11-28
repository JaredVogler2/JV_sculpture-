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
   17.5 mm left and VOGLER 17.5 mm right of the LED axis (each is centred on its
   own block shadow).
5. **Legacy `cv2.QRCodeDetector` is not an acceptance decoder.** It flood-fills
   through any quiet-zone tie; it decodes 46-75 % of the stress cases. OpenCV's
   ArUco-based detector, zxing-cpp and ZBar are used for acceptance.
6. **The LED is deliberately not a point source** (3.0 mm). Letter edges are
   therefore soft (penumbra 1.5-4 mm on the screen). Measured IoU is still
   0.975 because the 50 % contour stays on the geometric edge.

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
  outline. Stringing, elephant foot, warping and layer shift are not.
* FDM minimum-feature check of the letter cells is by slicing only; thin
  slivers where two curved strokes graze each other may print as fuzz.
* The mechanism simulation is kinematic with analytical load bounds; friction
  coefficients and magnet forces are stated assumptions, not measurements.

## Known risks, in order of concern

1. 0.45 mm finder ties breaking during handling (plate is captured, but exposed
   through the window). Mitigation: print two plates; the plate is replaceable
   without disturbing the rest.
2. Real LED apparent size outside 2.3-4.0 mm. Mitigation: aperture plates
   2.0 / 2.6 / 3.0 / 3.6 mm and a movable screen.
3. Inter-reflections inside the hollow plinth lowering QR contrast. Mitigation:
   entrance aperture clears the ray bundle by only 3 mm; matte spray or flock
   paper inside the shell if contrast is low.
4. LED height error clipping letter feet (tolerance +2.5 / -1.5 mm).
5. PLA creep of the 0.6 mm quiet-zone ties under the lattice's own 12 g: stress
   is negligible, but heat (car, window sill) will warp a 3 mm plate.

## Optional departure, not used

A clear carrier (0.2-0.5 mm PET / acetate film bonded behind the lattice) would
hold every island without any tie and makes the QR indifferent to emitter size.
It is a non-PLA optical element and is therefore documented only as an upgrade;
the `qr.tie_width*` parameters can be set so the ties are snipped after bonding.
