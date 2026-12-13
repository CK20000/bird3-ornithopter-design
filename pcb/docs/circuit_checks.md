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
