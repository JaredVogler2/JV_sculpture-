# Optical set-up, alignment and QR troubleshooting

All numbers are design values from `configs/default.yaml` /
`outputs/production/sculpture_manifest.json`. Nothing in this file has been
verified on hardware yet (see `test_plan.md`).

## 1. Geometry to reproduce

| Quantity | Value | How to set it |
|---|---|---|
| Light sources | **1**, stationary | - |
| LED to turntable axis (L1) | 300 mm | mast sled on the rail, scale mark "300" |
| LED emitter height | 92.0 mm above the platter top = top face of the lid the letters stand on | mast height slide; see step 3 |
| LED aim | horizontal, at the turntable axis | pitch lock at 0 |
| Effective emitter size | 3.0 mm (usable 2.3-4.0 mm) | bare 2 x 2 mm-die domed LED, or diffuser + 3.0 mm aperture plate |
| Screen | flat matte white, perpendicular to the LED-axis line | wall or card stand |
| Turntable axis to screen (L2) | 300 mm nominal; 250-400 mm verified in simulation | move the device / card |
| Room | dim; ambient on the screen below ~25 % of the LED illuminance | - |

Expected picture at L2 = 300 mm: words 208 mm wide and 42 mm tall; QR symbol
103 mm square (4.1 mm modules) inside a 137 mm bright window; block shadow about
220 mm wide. JARED appears 17.5 mm left of the LED axis, VOGLER 17.5 mm right
(by design: this centres the letter ridge on the turntable).

## 2. Why the LED must not be a pin-point

The QR lattice is held by 0.45 mm ties across the finder patterns. With a sharp
shadow OpenCV and zxing-cpp reject those patterns; with a penumbra of 1.0-1.9 mm
at the lattice the ties fall below the binarisation threshold while the 2.2 mm
modules stay fully resolved. Penumbra at the lattice = emitter size x 0.46 at
L2 = 300 mm (x 0.56 at L2 = 400 mm). If scans fail with a small LED, make the
source *larger* (bigger aperture plate / diffuser) or move the screen away.

## 3. Alignment procedure

1. Level the base; put the device so the LED-turntable line is square to the wall.
2. Turn the crank to the JARED dwell (state pointer on JARED, shutter open).
3. Height: raise the LED from clearly too low. While it is low the lid's near
   edge clips the bottoms of the letters; stop when the letter feet just meet the
   block with no clipped strip, then go 1 mm higher. Tolerance: +2.5 / -1.5 mm
   (simulated registered IoU >= 0.88 inside that band, 0.82 at -3 mm).
4. Lateral: slide the mast/screen until the word is centred on the block's
   shadow (3 mm margins both sides). +/-2.5 mm of LED offset only translates the
   picture (registered IoU 0.93).
5. Distance: check the "300" mark; +/-8 mm keeps IoU >= 0.86.
6. Crank to VOGLER and QR; the three pictures need no individual adjustment.
7. QR state: the bright window must show an unbroken light margin around the
   symbol except for the eight hair-line ties (two per side).

## 4. Tolerances found in simulation (exported geometry)

| Perturbation | JARED / VOGLER IoU | QR scan attempt |
|---|---|---|
| nominal | 0.964 / 0.962 (0.25 mm px) | all primary decoders |
| yaw +/-0.5 deg | 0.93 | decodes |
| yaw +/-1 deg | 0.88 | decodes |
| yaw +/-2 deg | 0.79 | decodes |
| LED lateral +/-2.5 mm | 0.93 registered (picture shifts 2.7 mm) | decodes |
| LED height +2.5 / -1.5 mm | 0.88 / 0.90 registered | decodes at +/-3 mm |
| LED distance +/-8 mm | 0.86-0.88 | decodes at +/-10 mm |
| tilt 0.4 deg | 0.94-0.95 registered | decodes at 0.5 deg |

The turntable detents therefore only need about +/-1 deg; the design intent of
the magnetic detents is +/-0.3 deg.

## 5. QR scan troubleshooting

| Symptom | Likely cause | Remedy |
|---|---|---|
| Phone hunts but never locks | shadow too sharp: ties visible at the finder squares | larger emitter (3.2 / 3.6 mm aperture) or screen farther away |
| Modules look grey / merged | shadow too soft or room too bright | smaller aperture (2.6 mm), darker room, screen closer |
| One finder square looks broken | a 0.45 mm tie printed thick, or stringing in the white ring | clean with a needle; reprint the lattice with elephant-foot compensation 0.2 mm; check the optical coupon |
| Margin around the code is not uniformly lit | entrance aperture or lid edge clipping: LED too low / too close | redo steps 3-5 |
| Code decodes only close up | camera resolves the ties | step back until the symbol fills about a third of the frame |
| Nothing decodes, pattern looks right | mirrored set-up (screen viewed from behind) | view from the LED side; a rear-projection screen mirrors the code |

The NFC tag option in `wiring.md` is a backup that opens the same URL; it is
never counted as a QR pass.
