# Assembly, teardown and maintenance

Figures: `outputs/renders/assembly_exploded_numbered.png` (numbered parts, stack order),
`outputs/renders/assembly_dimensioned.png` (dimensioned side / top / sculpture views),
`outputs/renders/mechanism_cutaway.png` (cam / gears / rack),
`outputs/renders/sculpture_exploded.png`, `outputs/renders/assembly_overview.png`,
`outputs/motion/timing_chart.png`. Parts and hardware: `print_settings.md`,
`bill_of_materials.csv`. Print and check the coupons first (`test_plan.md`, P1).

Tools: 2 / 2.5 mm hex keys, small cross-head driver, 13 mm spanner, needle,
flush cutters, a compass or a marked reference magnet.

## Numbered parts (as in `assembly_exploded_numbered.png`, bottom to top)

| No. | Part | No. | Part |
|---|---|---|---|
| 1 | `base_shell` (floor, walls, posts, dovetail rails) | 11 | `turntable` (platter + hub + pinion z16) |
| 2 | `shutter_follower` + MR63ZZ | 12 | 608 bearings x2, `spacer_a`, `spacer_b` |
| 3 | `cam` (disc dia 123, gear z80) + 608 | 13 | M8 x 45 bolt + nut (dead shaft) |
| 4 | `idler_gear` z22 | 14 | `crank_knob` |
| 5 | `crank_shaft` (pinion z12) | 15 | `sculpture_plinth` |
| 6 | `mid_plate` | 16 | `sculpture_lattice` |
| 7 | `rack_slider` + 2 x MR63ZZ | 17 | `sculpture_cap` |
| 8 | `deck` | 18 | `rail_a`, `rail_b`, `mast_sled`, `mast_column` |
| 9 | magnets x3 (deck) + `magnet_cap` x3 | 19 | `led_carriage`, `led_head`, heat-sink plate, `snoot` |
| 10 | magnet (platter) + `magnet_cap` | 20 | `vane_shaft`, `shutter_vane`, `rod_trunnion`, M3 push rod |
|  |  | 21 | `screen_foot` x2 + matte card |

## A. Magnet polarity (do this before anything else)

All four magnets are installed **north pole up**. Because the platter magnet
sits above a deck magnet with both north poles up, the facing poles are
south (platter magnet underside) over north (deck magnet top): they attract.

```
 side view at a detent              top view of the deck (fixed frame)

   platter   [ N ]  top                              +Y
             [ S ]  faces down                        |
   ~~~~~~ 6 mm gap ~~~~~~              LED            |
   deck      [ N ]  faces up        <------ J o ------+---------> +X (screen)
             [ S ]                        (180)       |
                                             QR o     |
                                            (225)     |
                                                      o V (270)
                                                     -Y

   J, QR, V = the three deck magnets, r = 47 mm, at azimuth 180 / 225 / 270 deg.
   The platter magnet is at body azimuth 180 deg: it sits over J at yaw 0,
   over QR at yaw 45 and over V at yaw 90.
```

1. Mark the north face of one magnet (compass: the face that attracts the
   compass needle's south end; or use the stack: all magnets in a stack point
   the same way - mark the top of each).
2. Deck magnets (3): press each into its boss under the deck with the marked
   face towards the deck's top surface; screw on a `magnet_cap` (2 x M3 x 6).
3. Platter magnet (1): drop into the pocket from the top, marked face up; cap
   with 2 x M3 x 5. The cap is flush - the sculpture floor sits on it.
4. Check: the platter magnet must be pulled down towards each deck magnet. If
   it is pushed away, one magnet is upside down.

## B. Base and drive

1. Press the M8 nut into the pocket under the base floor; seat six M3 nuts in
   the posts and two in the rail bosses.
2. Fit an MR63ZZ on the shutter follower (M3 x 8), slide the follower into the
   dovetail from the centre, screw the M3 rod through the wall hole into the
   captured nut and lock it with the jam nut.
3. Press a 608 into the cam. Set the follower outwards (roller radius 52.4,
   shutter open) and lower the cam with its home dot towards +Y so the roller
   enters the bottom groove. Put the idler gear on its pin and the crank shaft
   on its journal.
4. Fit the mid plate over posts, idler pin and crank shaft.
5. Rack slider: two MR63ZZ on the M3 x 16; roller through the mid-plate slot
   into the top groove, guide rib into its groove. Grease the groove walls, rib
   and gear teeth sparingly.
6. Lower the deck (magnets already fitted) and fasten 6 x M3 x 40.
7. Turntable: lower 608 from below, `spacer_a`, upper 608 from the top; two M3
   nuts into the traps under the platter. Put `spacer_b` on the cam bearing
   through the deck hole. With the cam at home (one slot in the indicator
   window = JARED) lower the turntable with its rim notch on the **J** mark,
   insert the M8 bolt from the top and tighten until the hub turns freely
   without play.
8. Knob on the crank square, M3 x 12. Turn one full cycle (6.67 turns,
   counter-clockwise seen from above): the rim notch must stop on J, V, QR, J
   while the indicator recess is in the window.

## C. Sculpture (one rigid body from three prints)

1. Push the two dia 4 x 8 dowel pins into the platter holes (they sit at
   different radii, 22.6 and 29.7 mm: the plinth fits in one yaw only).
2. Lower `sculpture_plinth` onto the pins. From inside the shell drive 2 x
   M3 x 12 through the floor into the nuts under the platter.
3. Slide `sculpture_lattice` into the floor groove at the open end of the
   shell: the face that was on the print bed (smaller openings) faces the
   inside of the shell; the three finder squares are top-left, top-right and
   bottom-left when you look at the plate from inside the shell towards the
   outside. Handle the plate by its rails - the 0.45 mm ties are fragile.
4. Put `sculpture_cap` on top: its groove captures the top of the plate. Fasten
   4 x M3 x 10 countersunk into the bosses until snug (thread-forming in PLA:
   do not overtighten).
5. Check by eye from the JARED direction (along the base from the LED side):
   the block must look closed; from the 45 deg direction you must see straight
   through the lattice.

## D. LED arm, shutter linkage, screen

1. Bolt `rail_a` under the base (2 x M3 x 10 + nuts), join `rail_b`
   (2 x M3 x 6 + nuts). Slide in `mast_sled` (2 x M3 x 20 clamp), fit
   `mast_column` (2 x M3 x 10), `led_carriage` (M4 x 25), `led_head` (M3 x 50).
2. LED: star on the 50 x 50 x 3 aluminium plate with thermal pad; clamp snoot,
   plate and head with 4 x M3 x 20. Wire per `wiring.md`.
3. Vane shaft from below into the sled tube; trunnion in its crank arm; push
   rod through the trunnion; vane hub on the shaft flat (M3 x 10 set screw).
   With the cam in a dwell (shutter open) set the two trunnion nuts so the vane
   stands 23 mm aside of the beam; crank into a move and check the vane covers
   the snoot opening symmetrically.
4. Set LED distance 300 mm and height 92 mm, then align per
   `optical_calibration.md`. Screen: card in the two `screen_foot` parts 250 mm
   beyond the turntable axis, feet under the card's ends.

## E. Teardown

Reverse order. To remove only the sculpture: 4 lid screws, lift the cap, lift
out the lattice, 2 floor screws, lift the plinth. To replace the lattice plate
only: 4 lid screws.

## F. Maintenance

* Every ~200 cycles: one drop of plastic-safe grease on the cam grooves and the
  rack; wipe off excess. Never grease the turntable top or the sculpture.
* Check the magnet caps and the six deck screws for looseness.
* If a dwell angle drifts: check the roller screws and the M8 preload (hub must
  spin freely); a weak detent can be strengthened by shimming the deck magnets
  upwards (`magnet.deck_cover`).
* Dust in the lattice openings shows up in the QR: blow it out, do not brush
  across the ties.
* Keep the whole device below 45 C (PLA creep): no car dashboards, no sunny
  window sills.
