# Electrical design and wiring

One low-voltage circuit, no microcontroller, no motor. Nothing here has been
built or measured; values are design calculations.

## 1. Light source

| Item | Value |
|---|---|
| LED | one white power LED, 2 x 2 mm die class on a 20 mm star MCPCB (Cree XM-L2 / XP-L, Luminus SST-40), 5000-6500 K |
| Why this class | its apparent emitting area (about 3 mm through the dome) is inside the 2.3-3.4 mm window the QR ties need (`feasibility_report.md`, 4.2) |
| Drive current | 350 mA nominal (about 1.0 W, about 0.7 W of heat) |
| Forward voltage | about 2.95 V at 350 mA (check the datasheet of the LED bought) |
| Supply | USB 5 V, any port / charger rated >= 0.5 A, or an enclosed commercial USB power bank |
| Current limit | series resistor R = (5.0 - 2.95) / 0.35 = 5.9 ohm -> **5.6 ohm, 2 W** (0.37 A, 0.75 W in the resistor) |
| Alternative | 2 x 12 ohm 1 W in parallel (0.34 A), or a 350 mA constant-current module (AMC7135 type; it dissipates the same 0.7 W) |
| Heat sink | star screwed / bonded to a 50 x 50 x 3 mm aluminium plate; estimate +19 K over ambient at 0.7 W. The star never touches PLA; the printed head touches the plate on two 7 mm ribs only |
| Limit for PLA parts | 350 mA. Above that print `led_head` and `snoot` in PETG and re-check temperatures |

If the LED you buy has a smaller die (1 x 1 mm, e.g. XP-E2) the shadow is too
sharp for the stencil ties: add the diffuser (PTFE tape) and a **metal**
aperture plate with a 3.0 mm hole in the snoot slot. Printed aperture plates are
drilling templates only - PLA 5 mm in front of a 1 W die softens.

## 2. Schematic

```
 USB 5 V (+) ---[ inline rocker switch ]---[ R 5.6 ohm 2 W ]---->|---+
                                                       LED anode   |  LED cathode
 USB GND (-) ----------------------------------------------------------+
```

* Polarity: star pad marked "+" to the resistor, "-" to USB ground. A reversed
  LED simply stays dark at 5 V (reverse rating of these LEDs is about 5 V - do
  not leave it reversed).
* Optional 500 mA resettable fuse (PTC) in the + lead if the supply is a
  high-current charger.

## 3. Wire, routing, strain relief

* 24-26 AWG stranded silicone wire, red / black, about 0.5 m: 0.37 A is far below
  its rating; voltage drop < 0.05 V.
* Resistor: mount it on the back of the aluminium plate (it shares the heat
  sink) or in free air on the mast - not against printed parts (0.75 W).
* Route both wires down the back of `mast_column`; cable tie through the
  4 x 2.2 mm slot at z = +54...+56 (below the carriage travel) as strain relief;
  leave a 30 mm service loop so the height and pitch adjustments are free.
* Run the lead along the outside of the LED rail, away from the push rod
  channel, and off the table side opposite the crank.
* Solder joints sleeved with heat-shrink; a 2-pin JST-XH or DC barrel connector
  between head and lead is optional.
* Keep wires out of the beam: nothing may rise above the snoot within the
  field of view (+/-20 deg horizontally, +10 / -22 deg vertically).

## 4. Safety

* 5 V only. No mains parts, no bare lithium cells, no home-made charging.
* Do not stare into the bare LED at close range; a 1 W white LED is uncomfortably
  bright. No photobiological classification has been done for this build.
* Shutter vane: receives only the light that passed the snoot (estimate
  <= 0.05 W); temperature check is test P8.

## 5. Options (none is needed for the manual mechanism)

| Option | What it does | Status |
|---|---|---|
| Cam-actuated microswitch in the + lead | a roller-lever microswitch riding the cam's indicator band switches the LED off during moves | alternative to the vane; **electrical gating, not a physical optical shutter** |
| NFC tag (NTAG213 on ferrite, dia 25 mm) | stuck on the base wall >= 40 mm from the magnets, programmed with `https://jaredvogler.com`; test with a phone | backup only - never counted as a QR pass |
| Hall sensor + stepper upgrade | sensor in a deck magnet boss detects the detents; a geared stepper could replace the knob | not designed; would be a separate, clearly optional module |
