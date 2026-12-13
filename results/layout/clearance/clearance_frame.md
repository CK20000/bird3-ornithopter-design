# Clearance through the flap cycle: generative wireframe frame (mechanism iteration 4) (bird3, concept A iteration 3)

Crank angle swept 0..355 deg in 5 deg steps (wing angle -15.97 .. 23.99 deg); exact point-to-triangle distances, sample spacing 0.5 mm, shell tessellation deviation 0.1 mm.  Required clearance to moving parts: 3.0 mm.

| moving part | min clearance to shell [mm] | at crank [deg] | wing [deg] | nearest shell part | min to battery/keel/electronics [mm] | nearest |
|---|---:|---:|---:|---|---:|---|
| CrankL | 6.76 | 255 | 22.3 | WireframeFrame | 7.17 | Keel |
| CrankR | 3.16 | 280 | 24.0 | WireframeFrame | 6.50 | Keel |
| MotorPinion | 15.00 | 0 | 12.1 | None | 15.00 | None |
| OutputGearL | 7.62 | 65 | -10.2 | WireframeFrame | 11.58 | ESC |
| OutputGearR | 7.62 | 15 | 7.4 | WireframeFrame | 11.58 | ESC |
| PinionShaft | 3.47 | 105 | -16.0 | WireframeFrame | 4.58 | ESC |
| PushrodL | 7.14 | 255 | 22.3 | WireframeFrame | 13.89 | Keel |
| PushrodR | 4.80 | 40 | -1.7 | WireframeFrame | 8.74 | Keel |
| RockerL | 5.12 | 170 | -1.7 | WireframeFrame | 15.00 | None |
| RockerR | 3.00 | 35 | 0.2 | WireframeFrame | 7.87 | Keel |
| SparSocketL | 12.60 | 100 | -16.0 | WireframeFrame | 15.00 | None |
| SparSocketR | 12.60 | 100 | -16.0 | WireframeFrame | 15.00 | None |
| Stage1Gear | 2.50 **below requirement** | 0 | 12.1 | WireframeFrame | 3.50 | ESC |
| WingRootRibL | 4.73 | 100 | -16.0 | WireframeFrame | 15.00 | None |
| WingRootRibR | 4.53 | 100 | -16.0 | WireframeFrame | 15.00 | None |

| static part | min distance to shell [mm] | nearest shell part |
|---|---:|---|
| BarAnchor | 0.00 | WireframeFrame |
| Battery | 0.60 | WireframeFrame |
| BulkheadFront | 0.00 | WireframeFrame |
| BulkheadMid | 0.00 | WireframeFrame |
| BulkheadRear | 0.00 | WireframeFrame |
| ESC | 4.50 | WireframeFrame |
| FlightController | 0.02 | WireframeFrame |
| GPS | 0.35 | WireframeFrame |
| Keel | 0.00 | WireframeFrame |
| Motor | 5.54 | WireframeFrame |
| MotorShaft | 6.00 | None |
| OutputShaftL | 6.00 | None |
| OutputShaftR | 6.00 | None |
| Receiver | 0.82 | WireframeFrame |
| ServoL | 0.00 | WireframeFrame |
| ServoR | 0.00 | WireframeFrame |
| StandoffMidFrontL | 1.50 | WireframeFrame |
| StandoffMidFrontR | 1.50 | WireframeFrame |
| StandoffRearMidL | 1.50 | WireframeFrame |
| StandoffRearMidR | 1.50 | WireframeFrame |
| TorsionBarL | 1.73 | WireframeFrame |
| TorsionBarR | 1.68 | WireframeFrame |

Smallest clearance of a moving part: **2.50 mm** (Stage1Gear).
