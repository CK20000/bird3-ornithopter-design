# Clearance through the flap cycle: outer shell (bird3, concept A iteration 3)

Crank angle swept 0..355 deg in 5 deg steps (wing angle -15.97 .. 23.99 deg); exact point-to-triangle distances, sample spacing 0.5 mm, shell tessellation deviation 0.1 mm.  Required clearance to moving parts: 3.0 mm.

| moving part | min clearance to shell [mm] | at crank [deg] | wing [deg] | nearest shell part | min to battery/keel/electronics [mm] | nearest |
|---|---:|---:|---:|---|---:|---|
| CrankL | 13.16 | 0 | 12.1 | ShellFrontLeft | 3.80 | ServoL |
| CrankR | 11.59 | 0 | 12.1 | JoinerRing40 | 3.80 | ServoR |
| MotorPinion | 15.00 | 0 | 12.1 | None | 15.00 | None |
| OutputGearL | 14.73 | 160 | -5.1 | ShellFrontLeft | 11.58 | ESC |
| OutputGearR | 14.73 | 110 | -15.8 | ShellFrontRight | 11.58 | ESC |
| PinionShaft | 15.00 | 0 | 12.1 | None | 4.58 | ESC |
| PushrodL | 6.59 | 100 | -16.0 | ShellCanopy | 13.89 | Keel |
| PushrodR | 5.87 | 105 | -16.0 | MagnetPadCanopy1 | 9.60 | ServoR |
| RockerL | 2.70 **below requirement** | 15 | 7.4 | ShellFrontLeft | 15.00 | None |
| RockerR | 2.69 **below requirement** | 335 | 18.4 | ShellFrontRight | 8.87 | Keel |
| SparSocketL | 3.00 | 0 | 12.1 | ShellFrontLeft | 15.00 | None |
| SparSocketR | 3.00 | 0 | 12.1 | ShellFrontRight | 15.00 | None |
| Stage1Gear | 15.00 | 0 | 12.1 | None | 3.50 | ESC |
| WingRootRibL | 1.66 **below requirement** | 100 | -16.0 | ShellFrontLeft | 15.00 | None |
| WingRootRibR | 1.65 **below requirement** | 100 | -16.0 | ShellFrontRight | 15.00 | None |

| static part | min distance to shell [mm] | nearest shell part |
|---|---:|---|
| BarAnchor | 2.38 | ShellRearLeft |
| Battery | 0.01 | MagnetPadHatch7 |
| BulkheadFront | 2.75 | ShellFrontRight |
| BulkheadMid | 6.00 | None |
| BulkheadRear | 0.12 | MagnetPadCanopy1 |
| ESC | 6.00 | None |
| FlightController | 0.85 | ShellFrontLeft |
| GPS | 0.00 | ShellFrontRight |
| Keel | 0.00 | ShellRearRight |
| Motor | 6.00 | None |
| MotorShaft | 6.00 | None |
| OutputShaftL | 6.00 | None |
| OutputShaftR | 6.00 | None |
| Receiver | 6.14 | JoinerRing160 |
| ServoL | 6.00 | None |
| ServoR | 6.00 | None |
| StandoffMidFrontL | 6.00 | None |
| StandoffMidFrontR | 6.00 | None |
| StandoffRearMidL | 6.00 | None |
| StandoffRearMidR | 6.00 | None |
| TorsionBarL | 4.03 | ShellFrontLeft |
| TorsionBarR | 4.03 | ShellFrontRight |

Smallest clearance of a moving part: **1.65 mm** (WingRootRibR).
