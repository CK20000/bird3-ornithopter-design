# Active v4 prototype: B4 • HOLD

Use [the B4 board](bird3_fc-routed.kicad_pcb), [B4 rules](bird3_fc-routed.kicad_pro) and the shared [0.1 schematic](bird3_fc.kicad_sch). [Updated board and power checks](docs/circuit_checks.md). B4 SHA-256 `e9ba5e1cc65daf671836ee08adf0c5a164c667fe2414e891829bfd41b127e29e`. No transfer of PCBx, B pricing, or release status. All original B instructions and statistics below are archival. J4.1 is a LIVE unwired spare. Use only the updated harness.

> **A3 v4 override • HOLD** — [connection schedule and stop conditions](../ornithopter-v3/docs/wiring.md). J4.1 is live battery copper: leave insulated and unwired. J4.2 ground, J4.3 regulated 5 V servo supply only; JP1 open. Prior cut lengths below are study values.

# bird3 • F405 flight controller   |   B engineering prototype

**Layout B · pin map frozen · original circuit. The schematic sheet was re-arranged into framed blocks (drawing only).**

**Native design:** `pcb\bird3_fc.kicad_pro` in KiCad 9. The editable electrical sources are `pcb\bird3_fc.kicad_sch` and `pcb\bird3_fc.kicad_pcb`. Keep the project directory together. Do not regenerate from the early layout scripts in the tools folder: they describe intermediate revisions and would not preserve IDs, routing or the final GPS numbering. The arrangement of the sheet is recorded in `pcb\tools\sch_reorganize.py`.

Design inputs: bird3 specification v0.1, JSON board table and drawing. The H743 project was consulted as a reference, not substituted. This is the 64-pin STM32F405RGT6 pin assignment, not an H743 build. Use a matching firmware target.

![Assembled board as rendered in KiCad](docs/bird3_fc_assembly.png)

## What is verified

- 107 footprints, 85 fitted bodies, 94 net names including intentional no-connects. 336 logical footprint-pin assignments checked against the exported schematic netlist. Zero mismatches. The apparent USB label-only pairs are intentional: each channel runs through two pads of U9 on the same data net.
- **0 unconnected, 0 DRC violations or warnings, 0 schematic parity findings and 0 ERC findings** in KiCad 9.0.6. No waiver was used to hide open nets. Six copper zones filled. There are four inner regions including the ground plane; each is one piece. The extra outer ground pours are fill, not substitutes for the plane. Seven rule areas include the MEMS restrictions and rear placement strip. KiCad's rules checks are not engineering qualification.
- Schematic sheet re-arranged on 2026-12-13 into twelve titled frames (supply and buck, log flash, sensors, servo rail, 3.3 V regulators, USB, MCU, pads, mounting holes, connectors, LEDs and buzzer, I2C1 pull-ups). Only positions, frames and titles changed: the exported netlist (107 parts, 94 nets, 336 pins) and every symbol, wire and label UUID are identical to the sheet before, and ERC, DRC and parity were run again on the saved files with 0 findings. The board file was not touched.
- Four layers: F signals / In1 ground / In2 power regions with local crossovers / B signals. All three inner power regions are contiguous. In1 is a continuous ground reference with **no routes on it**. No classed fast trace is on B.Cu. The local In2.Cu crossings are the IMU1 and IMU2 clocks (2.21 mm each) and chip-selects (8.60 and 6.42 mm). They face In1. The DRC geometry helper reports 173/165/48 projected overlaps with F/B/In2 pours, none in the dedicated ground plane. Do not interpret outer fill as the reference plane.
- 1,072 trace segments, 175 through vias, minimum width 0.15 mm, minimum copper clearance 0.20 mm and minimum via drill 0.30 mm. PCB layout B uses **exactly the original circuit and all 336 original pad-to-net assignments**. Harness and mounting locations unchanged. U5 now mounts on the top face, with new placement data in `pcb\tools\board\placement.json`. The controller and sensor positions have changed. Use the updated coordinates below.

### PCBx follow-up • A to B

Same PCBx classification, rating inputs, and checker as release A. No checker source, thresholds, pin assignments, net names, or current limits changed. The assessment covers the saved board after refilling all zones.

| Item | A failures | B result |
|---|---:|---|
| E1 – ground coverage | 4 | 14/14 pass |
| E2 – fast nets and reference layers | 6 | 14/14 pass |
| E5 – oscillator | 1 | 6/6 pass; the upstream R23 escape no longer enters the crystal clearance area |
| E10 – current and width | 2 | 14/14 pass; +5V minimum ratio 1.033 and GND minimum ratio 1.000 |
| E14 – return at reference changes | 7 | 0 reference changes, so 0 items scored. All four fast-signal vias retain In1 as the reference; independent distances to GND vias: 0.9925, 0.8006, 0.7963, 0.8000 mm. |

Release A remains in `pcb\pcbx\release-a\check.json`. The new report is `pcb\pcbx\release-b\check.json`. The earlier field review describes A only. Revision B is an electrical-layout revision, not a sign-off for manufacturing or flight.

## Installation and axes

Top view, board centre = KiCad (100, 100) mm. Board coordinates in mm: \(x=X_{KiCad}-100\), \(y=100-Y_{KiCad}\). Nose is +x, aircraft left is +y. The board is 36 × 36 mm, corner radius 3 mm, nominal thickness 1.6 mm. Four Ø4 mm unplated holes on a 30.5 mm square for M3 silicone grommets. Distinguish connector **body centres and faces** from the footprint anchors and tails.

| Part | Board x, y | Layout-frame x, y if centre is at (128, 0) | Farthest case corner from board centre | Case clearance to inductor | Case clearance to nearest Ø8 exclusion |
|---|---|---|---:|---:|---:|
| U2 ICM-42688-P, SPI1 | −4.65, +3.50 | 123.35, +3.50 | 7.77 | 10.56 | 9.89 |
| U3 BMI270, SPI2 | +2.85, −1.60 | 130.85, −1.60 | 5.20 | 10.20 | 12.51 |

The board-centre layout datum is z = −8.2 mm, **not** an IMU proof-mass z coordinate. For a controller using displacement from the CG, subtract the measured aircraft CG from each mounted sensor position. Both packages are on the front at 0° in their board footprints, pad 1 at the −x/+y corner. Neither has tracks or vias within its package footprint outside the lands. The marked arrows are board axes, not a validated sensor transformation. Check identity, signs, gravity and rotation on all three axes on a stationary and hand-tilted prototype before enabling actuator outputs.

U4 is on the front at (−8, +9.5) mm. A marked 6 × 6 mm square is reserved for open-cell foam. Keep the pressure port clear; flight filtering must reject the wingbeat band. No underside parts in the rear 3 mm. Nominal 2.5 mm back and 4 mm front height limits were used; solder fillets, tails and the populated **9 g mass** still need physical verification. The servo reach in the generic header body drawing is roughly 5.72 mm, vs 6 nominal in the aircraft model: check mating depth and trimmed tails. Copper of the fixed battery pads and some USB anchor copper comes slightly into the nominal 8 mm circles; the fixed pad rows have no component bodies. Do not put a raised solder joint into a grommet. Fit actual Ø7 grommets and check strain relief.

## Wiring • component side

- Rear left J1 and rear right J2: count **out from y = 0**. Signal, external servo 5 V, ground. PC6/PC7 drive the signal pins through 100 Ω. JP1 is **open**. Do not connect the two sources together. The external BEC supplies the servos.
- Right J3, rear to nose: battery in, ground, ESC through 100 Ω from PB0. Left J4, rear to nose: battery out, ground, 5 V from BEC. These pads carry the accessory supply only, never motor phase current. The battery trunk is not fused or reverse protected. D2 isolates the converter feed; it does not protect the external BEC rail.
- Front J6 RX, centre out: +5 V, ground, board RX PB7, board TX PB6. Front J7 GPS, centre out: +5 V, ground, board TX PA2, board RX PA3, SDA PB9, SCL PB8. **J7 uses logical bird3 numbering 1–6; the mating JST contacts are 6–1.** J6 uses normal JST order. Refuse an unverified cable: continuity and voltage first. Both SDA and SCL have 2.2 kΩ pull-ups to logic 3.3 V. Confirm a compass does not introduce 5 V pull-ups.
- Right J5 is a USB-C device. SW1 selects BOOT0 with PB2 low. Check enumeration and DFU before relying on them. USB-only power includes the receiver and GPS but not the servo rail. Budget USB current and inrush; R25 is damping, not a current limiter or fuse.
- Back: TP1/TP2 UART3 TX/RX; TP3/TP4 UART4 TX/RX; TP5 PB1; TP6 PA8; TP7 external current sense PC1; TP8 spare ADC PC2. TP9–TP13 (D/C/V/G/R) SWDIO, SWCLK, 3.3 V reference, ground, reset. TP14/TP15 are buzzer +5 V and switched negative. External signals and ADC inputs must be compatible with the relevant 3.3 V pins. There is no on-board current sensor. LEDs are active low on PB5/PB4. Check SWD-only debug configuration before using PB3/PB4 as GPIO.

## Copper and electrical review

- Resistive estimates at 35 µm outer copper: VBAT runs from J3 to J4 at 1.15 mm minimum on B.Cu, approximately 14.1 mΩ, so \(1.5\,\mathrm{A}\times14.1\,\mathrm{m\Omega}\approx21\,\mathrm{mV}\). Servo feed J4–J2 uses 1.46 mm on F.Cu, about 9.1 mΩ or 23 mV at 2.5 A. J4–J1 is about 3.8 mΩ. Return, connector, contact, solder and loom losses are **not** included. The specified 1.2 A ESC tap and external BEC constrain simultaneous use; do not treat all rail maxima as concurrent continuous loads.
- USB FS, no data vias. Physical A-contact paths D−/D+ 14.18/14.43 mm; B paths 11.25/13.28 mm. Worst orientation mismatch 2.03 mm, about 12 ps on FR-4 compared with the 83 ns bit period. PCBx's own bus metric is 13.13 mm against its 12 mm target. No promised impedance control; agree the fabrication stack and check signal integrity.
- U1 supply pins 1,19,32,48,64 to C17,C13,C14,C15,C16 respectively by copper: 1.69, 1.45, 1.80, 5.07, 1.09 mm. VDDA to C20 1.13 mm; U2 pins 5/8 1.06/1.98 mm; U3 0.89/1.53 mm, U4 3.14/3.21 mm. U5 to C34 1.59 mm, U6 to C2 1.91 mm. U7 input/output to C9/C10 2.36/7.45 mm; U8 to C11/C12 5.09/2.24 mm. HSE_IN 4.48 mm; HSE_OUT 3.78 mm to R23 then 1.21 mm to Y1. These are in-plane copper path estimates, not package-edge distances or field-solver results. Verify drive and oscillator startup on hardware.
- **Outstanding engineering review:** PCBx scores 303/331 on B. The 28 nonpassing items are E4 (10), E6 (1), E11 (4), E13 (2), E15 (1), E16 (8) and E20 (2); E21 was not evaluated. Review bypass distance including the long U7 output-to-C10 path, USB copper 0.30 mm from U3 vs the tool's preferred 3 mm (the housing remains much farther away), via capacity, ground stitching, narrow tracks and via/length budgets. E10 checks conductors, not via counts or regulator thermal capability. No assertion of continuous full load.
- Routing tradeoff: the F405-to-GPS TX path from U1.16 to J7.3 is 77.25 mm vs 22.84 mm straight, with four vias. RX from U1.17 to J7.4 is 55.20 mm vs 23.30 mm with two vias. These slower nets take the perimeter around the fast escapes and fixed port corridor. A local outer-layer re-search did not shorten them. A different pin escape plan or connector-side placement could improve them. Verify serial operation and susceptibility during motor activity.

## Model repair and release gates

The project-local J5/J6/J7 footprint variants use `${KIPRJMOD}/3dmodels/…` with the matching files below. All 85 fitted package models resolve in this setup; the other 22 footprints are non-purchased copper features or holes. Remaining stock models depend on a normal KiCad 9 library installation. The KiCad board and the project footprints use the same three repaired paths.

- `pcb\3dmodels\HRO_TYPE-C-31-M-12.step` — [KiCad OpenAir MAX demo asset](https://github.com/KiCad/kicad-source-mirror/blob/master/demos/openair-max/Libraries/HRO_TYPE-C-31-M-12.step), original STEP bytes; footprint offset (−4.475, −3.65, 0) mm. Check model permissions before redistribution. This is a visual reference, not supplier tooling data.
- `pcb\3dmodels\JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal.step` and `pcb\3dmodels\JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal.step` — matching KiCad assets from the supplied H743 reference, unmodified, original KiCad CC-BY-SA 4.0 notices and exceptions preserved. Model y offsets −0.10 mm for the flush mouth. The J6/J7 solder tabs on this PCB have **shortened 1.30 mm lands** vs 1.80 mm library lands to stay inside the edge. Get assembly/retention approval before ordering, including the effective tab overlap.

**Parts and stock are provisional.** The sourcing checks relied on reported datasheet values and library pinouts, not a full independent reading and mechanical qualification for every order code. In particular, confirm TDK C3225X5R1V226M250AC, Samsung CL21A226MAQNNNE (including actual voltage, thickness and effective capacitance) and the 8 MHz Abracon order code ABM8-8.000MHZ-10-1-U-T. Do not order on an assumed SKU. Confirm top markings and pin 1 for U2, U3 and U4, case outlines, land pattern, paste, power components and orientation against release drawings. Perform current-limited first power with motor and servos disconnected; then validate voltage/current, rail ripple, ADC scaling, flash write/read, both gyro interrupts, barometer address 0x76, GPS/compass, radio and outputs on the bench. Check actuator transients separately and weigh the populated board.

## Evidence and reusable notes

- `pcb\bird3_fc-drc.json` — KiCad DRC and schematic parity; `pcb\bird3_fc-erc.json` — ERC.
- `pcb\docs\netlist_check.json` — parts, fields and netlist. `pcb\docs\circuit_checks.md` — screening models and calculations, not test data.
- `pcb\pcbx\release-b\check.json` — current PCBx findings.
