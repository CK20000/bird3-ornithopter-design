# B4 • v4 power, installation and electrical review

**HOLD — no manufacture or power authorization.** This page takes precedence over the historical calculations below. Active schematic 0.1 and prototype B4 have identical logical pin assignments. The archived PCBx score applies to neither this layout nor its power topology. Board SHA-256: `e9ba5e1cc65daf671836ee08adf0c5a164c667fe2414e891829bfd41b127e29e`. KiCad 9 reports no errors or warnings in schematic ERC or refilled board DRC and zero unconnected items. Six filled copper zones; 175 vias. Compare the saved netlist and the live project before any subsequent revision.

- R19 pad envelope now clears H3 by 4.284 mm radially, versus the required 4.00 mm. A 0.20 mm assumed solder extension leaves only 0.084 mm. Recheck all four mounting areas on both sides with real grommets and lead fillets, especially H1/J4.1, H2/J3.1, H4/J5.
- J4 marked B+!, G, SV+5; B+ is **live, no wire**. JB/JP1 remains open. Retain only the board load for J3, 0.35 A estimate; do not route BEC input through J4. See [continuity schedule](../../ornithopter-v3/docs/wiring.md).
- U2 and U3 exclude front pours over the full cases with separate core track exclusions. The U2 supply jog clears the package and In1 remains solid. Pin 1 and quarter-turn checks use board.h and actual pad coordinates, not a bottom-view renumbering. **Land pattern release withheld:** confirm BMI270 §8.3 (review calls for 0.475 by 0.250 mm instead of 0.675 by 0.250), ICM-42688-P DS-000347 and AN-000393 independently with the assembler. Do not infer a land from a component terminal. Confirm stencil, mask, reflow stress, bias before/after mounting and axis response.
- At 35 µm and a 10 K rise, the IPC-2221 outer-layer screen asks about 1.06 mm for 2.5 A, vs 1.46 mm installed. J4.3 to J2.2 is 9.1 mΩ nominal, 22.8 mV at 2.5 A. The VBAT trunk is 1.15 mm and 14.1 mΩ. Neither number includes the ground return, solder, connectors or source impedance.
- D+ and D− from U1 to the respective J5 A pins measure 14.43 and 14.18 mm by path, 0.25 mm mismatch, not an impedance qualification. No In1 track cuts detected. Some surface returns remain segmented. GPS TX U1.16–J7.3 is still 77.25 mm vs 22.84 mm straight with four vias around the packed control, power and connector regions. Relocate the fan-out in the next power revision and verify noise coupling. Individual unaffected routes were not independently redrawn or all checked against device drawings.
- Nearest identified small bypass paths: U1 logic 1.09 mm, VDDA 1.13, U2 1.06, U3 0.89, U4 3.14, U5 1.59, U6 input 1.91, U7 input 1.24, U8 input 1.93. U6 output, U7 output and U8 output have bulk/local stability requirements; the small-cap paths of 47.34, 7.60 and 6.83 mm are **not** local bypass evidence. Verify derated effective capacitance, ESR, loop stability, return and hot duty. U9 is a protection device.

## Load and clearance calculations

Historical drive cases only; illustrative 11.1 V bus, 90% ESC, 85% converters, 0.30 A logic load and listed servo currents. Not synchronized peaks. The current screen is \(I=P_{drive}/(0.9V)+5(0.30+I_s)/(0.85V)\). Drops use 30 mΩ pack plus 7.66 mΩ lead resistance, excluding contacts.

| Case | Drive W | Servos A | Pack A | Drop V |
|---|---:|---:|---:|---:|
| Level | 14.93 | 0.30 | 1.81 | 0.068 |
| Climb average | 35.59 | 0.30 | 3.88 | 0.146 |
| Peak screen | 79.64 | 1.60 | 8.98 | 0.338 |

A 1.60 A pair would exceed the provisional 1.50 A continuous BEC. A 2.50 A transient allowance for 5 s per minute is not a steady rating. Assuming 20 °C copper, shared output loop 17.2 mΩ, 9.1 mΩ board and a branch at 0.80 A on 107.8 mΩ cable, the far actuator could see **4.872 V** even before connector, regulation and return drops. The board ADC does not establish this voltage. The 4.8 V software threshold is not a safety guarantee. At 9 A a 37.66 mΩ pack and wire model loses 0.339 V. Phase RMS, pack current and motor estimates are different. Never interpret transmitted zero current/charge as measurements.

The measured-in-CAD gap 3.126 mm was sampled at 72 angles using a 2.2 mm trunk. A 2.66 mm rotating envelope at the same centreline gives \(3.126-(2.66-2.20)/2=2.896\,\mathrm{mm}\), already below the 3 mm requirement. Reroute and repeat with actual termination, deflection, twist and pack stops. **Old clearance PASS withdrawn.**

## Qualification matrix • all rows blocked pending measured evidence

| Owner / condition | Required evidence | Stop or redesign if |
|---|---|---|
| Electrical / branch short, polarity | Segregated supported split, coordinated branch protection and prospective fault vs wire/contact limits. D2 is not trunk protection. | Any unprotected thin wire or common-loss path |
| Power / ESC transients | Installed ESC capacitance, ripple, return inductance and worst step/regen bus overshoot vs all device limits. | Unknown limits, back-feed, excessive ripple or temperature |
| Controls / reset and unpowered peripherals | Verify actuator-side inactive bias and a fail-off output gate independently of firmware. Scope reset, boot, watchdog, rail sequence and disconnect. | Spurious edges, floating input, injection or unknown stopped response |
| Power / USB | Separate source selection with reverse blocking and qualified inrush/current limits. USB reaches the 44 µF converter rail and external connectors. No unqualified simultaneous sources. | More than allowed before enumeration, uncontrolled backdrive or buck reverse bias |
| Power / both servos | Isolated dummy load first. Record both horn-end voltages, J3 ground bounce, alternate return via ESC and bulk capacitor response vs actual pulses. | Droop below actuator spec, resets or overheating |
| Sensors / mixed signals | Bound shared I²C pull-up, cable capacitance, data ready, supply sequence, VDDA error, ADC minima, DShot/USB noise, flash and timing contention. | Missing data, rail sequencing outside specification, bias, receiver errors or corrupted logs |
| Energy / pack | Cell-level loaded minima and capacity vs temperature, age and state of charge; independent upstream current integration, warnings and landing reserve. | Any cell near its limit, no reserve or no reliable indication |
| Reliability / endurance | Solder and cable strain, vibration, reflow, antenna shadowing, oscillator margin and regulator temperature at actual duty. | Unverified lock, fretting, clock loss, poor link quality or thermal violation |

---

# Historical layout B calculations — superseded, not B4 ratings

# bird3 flight controller: checks of the circuit

Schematic `pcb\bird3_fc.kicad_sch`, 107 parts, 94 nets; KiCad's electrical rules check: 0 findings.
Pre-layout screening only, not device qualification. Nothing here was measured: these are calculations and simulations (KiCad's ngspice) with the values of the
schematic.  Figures marked "as reported" come from a web search of the part's document, not from reading it.

## Calculations

| What | Formula | Result | Against |
|---|---|---|---|
| battery voltage at PC0 | V / 11 (10 k / 1 k) | 1.15 V at 12.6 V, 1.53 V at 16.8 V; full scale 36.3 V | 3.3 V range; 2.5 V at the 27.8 V of the worst plug-in below |
| servo rail at PC3 | V / 2 (10 k / 10 k) | 2.50 V at 5.0 V; full scale 6.6 V | HS-55: 4.8 - 6 V |
| VBUS at PA9 | V x 2.2 / 3.2 (1 k / 2.2 k) | 3.03 V at 4.4 V, 3.61 V at 5.25 V; reads high above 3.36 V | PA9 is 5 V tolerant; low while D3 leaks less than 0.45 mA |
| LEDs | (3.3 - 2.0) / 1 k | 1.3 mA each | pin sinks 8 mA |
| U7 (3.3 V, 0.5 A) | (5 - 3.3) x 0.13 A | 0.22 W, about 22 K rise at an assumed 100 K/W | on USB the rail is 3.9 V or more: still above 3.3 V + dropout |
| buck inductor ripple | (Vin - 5) x (5 / Vin) / (L f), 6.8 uH, 1.1 MHz | 0.40 A at 12.6 V, 0.47 A at 16.8 V | peak 2.24 A at 2 A load; XAL4030-682 saturates at 3.6 A |
| buck output ripple | dI / (8 f C), C = 20 uF under bias | 2.3 mV | |
| series diode D2 | I x Vf at 0.30 A load | 0.14 A, 46 mW | PMEG4020ER 2 A |
| crystal gain margin | gm / (4 ESR (2 pi f)^2 (C0 + CL)^2) | gm_crit 0.68 mA/V, margin 7.3 | 5 or more (ST AN2867); gm 5 mA/V, ESR 400 ohm, C0 3 pF, CL 10 pF as reported |
| crystal load | C24 C25 / (C24 + C25) + stray | 6 pF + 4 pF assumed = 10 pF | CL 10 pF |
| crystal drive level | ESR (2 pi f Vrms Ctot)^2 | 32 uW at 1 V peak-peak, 350 uW at 3.3 V | 100 uW max as reported: **measure on the first board**; R23 (0 ohm) is the place for a series resistor |
| I2C rise time | 0.85 R C, 2.2 k, 70 pF assumed | 130 ns, 1.5 mA sink | 300 ns and 3 mA (400 kHz) |
| R25 (0.47 ohm) | I^2 R | 37 mW at 0.28 A, 118 mW at 0.5 A | 125 mW |

The converter's thermal limit: neither the 2 A converter rating nor the nominal 90 K/W thermal estimate establishes continuous performance;
the board's own load is 0.30 A. This is an estimate; dissipation, airflow, layout, battery voltage and efficiency must be measured. No continuous-current rating has been demonstrated.

## Simulations

1. **USB hot plug** (cable 0.3 - 2 uH, 0.15 - 0.56 ohm; 15 - 60 uF on the 5 V rail; source 5.25 V).  Without a
   series resistor the 5 V rail reaches 5.13 V with usual cables and 5.96 V with a long low-loss cable and 15 uF
   (the two regulators and the converter's FB pin have a 6 V limit).  With R25 = 0.47 ohm in front of D3 the rail
   stays below 4.9 V and VBUS below 5.25 V in every case.  R25 was added for this.
2. **Sensor rail filter** (bead FB1 with C11).  Alone the bead and the capacitor peak by 11 - 13 dB at 120 - 160 kHz
   and a 5 V step in 5 us rings C11 to 5.8 - 6.5 V (limit of U8: 6 V).  With R24 = 4.7 ohm in series: no peak, no
   overshoot, -34 dB at 1.1 MHz before the regulator.  R24 was added for this; it drops 24 mV at 5 mA.
3. **Battery plug-in** (battery leads 0.5 - 1 uH, the ESC's capacitor, third wire 0.2 uH, TVS D1, D2, C1 at 9 uF
   under bias).  With an ordinary ESC capacitor (330 uF, 60 mohm) nothing overshoots.  With only 22 uF of ceramic
   at the ESC the input of the converter reaches 21.5 V on 3S and 27.3 V on 4S: below the 32 V of the AP63205, the
   35 V of C1 and the 40 V of D2.

Diodes were simulated with a model fitted to two points of the PMEG4020ER (0.30 V at 0.1 A, 0.47 V at 2 A) and the
TVS with 21 V breakdown and 0.6 ohm; the converter itself and the regulators were not simulated (no models).

## Changes to the circuit that came out of the checks

* D2 (Schottky in series with the converter input): USB cannot feed the battery net, the ESC and the BEC back
  through the converter.  Not in the specification.
* R18 = 4.7 ohm instead of a bead in front of VDDA (no resonance with its capacitors).
* R21, R22: 10 k pull-ups on /WP and /HOLD of the flash instead of ties to 3V3.
* R23, R24, R25 as above.
* VBUS divider 1 k / 2.2 k (low impedance): the low-state bound assumes leakage below 0.45 mA; confirm at high temperature and check unpowered injection. The USB source model did not enforce current limits or enumeration.

## Not checked

* Stock and exact order codes (see the project README).  Pin-outs and land patterns come from KiCad's library and from
  searches, not from reading the data sheets.
* The inductor value for the AP63205 comes from the ripple formula, not from the data sheet's table.
* The directions of the IMU axes relative to the board: verify in firmware.
