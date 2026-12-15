> **V4 / HOLD**: 2.2 mm bundle clearance and 17 N load margins are superseded screens. At Ø2.66 mm, estimated harness clearance is only 2.896 mm vs 3 mm required. No manufacture, power or motion release.

# Clearance of the harness and of the bought parts to the moving parts, through the flap cycle

Written by `tools/freecad/harness_clearance.py`.  43 parts of the harness, 8 bought parts, 52 moving parts at 72 crank angles (the rotor of the motor as a body of revolution); exact point-to-triangle distances, sample spacing 0.5 mm.  Required for a cable: 3.0 mm.  Only what comes within 15 mm is measured.

## Moving part to the harness

| moving part | least distance [mm] | at crank [deg] | nearest | at (x, y, z) |
|---|---:|---:|---|---|
| Stage1Gear | 3.13 | 125 | Wire_LeadEscSignal | [79.05, -2.48, -8.96] |
| MotorRotor | 8.70 | 0 | Wire_PlugServoR | [101.6, -2.08, 3.77] |
| PinionShaft | 9.11 | 155 | Wire_LeadMotorA | [82.0, -2.78, 0.49] |
| CrankR | 11.53 | 270 | Wire_LeadServoR | [43.8, -8.67, 1.16] |
| PushrodR | 11.65 | 275 | Wire_LeadServoR | [46.1, -9.34, 0.19] |
| HwCrankPinR | 13.41 | 270 | Wire_LeadServoR | [43.8, -8.61, 3.16] |
| HwPushrodBushCrankR | 13.60 | 275 | Wire_LeadServoR | [46.1, -9.22, 2.44] |
| PushrodL | 13.89 | 335 | Wire_TieServoRailL2 | [54.7, 18.73, 6.61] |
| CrankL | 14.82 | 335 | Wire_TieServoRailL2 | [52.4, 17.79, 6.97] |

43 moving parts never come within 15 mm.

## Moving part to the bought parts

| moving part | least distance [mm] | at crank [deg] | nearest | at (x, y, z) |
|---|---:|---:|---|---|
| HwShaftJournalL | 6.32 | 0 | ServoL | [38.5, 8.5, 9.5] |
| HwShaftJournalR | 6.32 | 0 | ServoR | [38.5, -8.5, 9.5] |
| CrankR | 7.30 | 225 | ServoR | [43.8, -5.07, 3.46] |
| HwCrankPinR | 7.30 | 255 | ServoR | [43.8, -7.05, 3.43] |
| Stage1Gear | 7.57 | 160 | ESC | [79.5, -3.0, -8.98] |
| HwPushrodBushCrankR | 9.60 | 240 | ServoR | [46.1, -4.22, 3.5] |
| PushrodR | 9.60 | 215 | ServoR | [46.1, -4.64, 3.43] |
| SparSocketL | 12.11 | 350 | GPS | [105.0, 18.82, 40.69] |
| SparSocketR | 12.11 | 350 | GPS | [105.0, -18.82, 40.69] |
| MotorRotor | 12.34 | 0 | FlightController | [101.6, -2.08, 3.77] |
| PinionShaft | 12.89 | 150 | ESC | [82.0, -3.0, 0.47] |
| RockerL | 13.52 | 140 | GPS | [105.0, 19.88, 39.63] |
| RockerR | 13.52 | 140 | GPS | [105.0, -19.88, 39.63] |
| HwShaftOutputR | 14.23 | 0 | ServoR | [49.4, -8.5, 9.5] |
| PushrodL | 14.27 | 275 | BEC | [57.7, 9.56, 0.21] |

37 moving parts never come within 15 mm.

Least distance of a moving part to the harness: **3.13 mm** (Stage1Gear to Wire_LeadEscSignal).
