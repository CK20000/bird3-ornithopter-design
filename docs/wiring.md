# A3 electrical interfaces • v4 / HOLD

**Not a cutting or energization release.** The following schedule supersedes the old BOM, not physical measurements. Power removed includes USB. Isolate the motor physically; restrain stored energy independently. Unload the surfaces before separately approved electrical checks. A locked controller emits pulses. Never plug or unplug a live loom.

## Board edges

J3 aft to forward: **1 VBAT in · 2 ground · 3 ESC signal**. J4 aft to forward: **1 LIVE VBAT — leave unwired and insulated · 2 ground · 3 regulated 5 V servo input**. Never bridge J4.1 to J4.3. Do not run the BEC input through J4. JP1 remains OPEN. The BEC input branches at the ESC supply, not the FC. A supported junction, selectivity/fuse assessment for both thin branches, strain relief, fault return analysis, insulation and polarity confirmation are required before releasing this arrangement. Do not stack unsupported wires on ESC pads. No 6 V selection or unverified BEC module.

### Mating face, not wire exit

Viewed into the front of the unpowered board, component side up. Index from the centre of the board **outward** on each side. Left in this view is aircraft right (negative body y). Register each housing by its key and its contact-1 mark, not a wire colour. Logical J7.1 is at y −3.5 mm; J7.6 at −8.5 mm. Looking at the opposing plug reverses the visual order. The contact numbers below, not apparent left/right, govern continuity.

```
J7  outer                         centre                        outer  J6
pad    6    5    4    3    2    1   |   1    2    3    4
JST    1    2    3    4    5    6   |   1    2    3    4
net   SCL  SDA   RX   TX  GND  +5   |  +5   GND   RX   TX   (from FC)
```

| FC pad | JST | Board net | Required remote function, not an assumed module pin |
|---|---:|---|---|
| J6.1 | 1 | +5 V | receiver supply, verify rating |
| J6.2 | 2 | GND | receiver return |
| J6.3 | 3 | PB7 RX | receiver TX → FC |
| J6.4 | 4 | PB6 TX | FC → receiver RX |
| J7.1 | 6 | +5 V | module supply, verify rating |
| J7.2 | 5 | GND | module return |
| J7.3 | 4 | PA2 TX | FC → GPS RX |
| J7.4 | 3 | PA3 RX | GPS TX → FC |
| J7.5 | 2 | PB9 SDA | bidirectional SDA, 3.3 V only |
| J7.6 | 1 | PB8 SCL | shared SCL, 3.3 V only |

**Remote cavities not released.** Require the exact receiver and GNSS/compass revision, keyed drawing and a signed pad-to-cavity readback on both ends. Check every net for continuity, adjacent shorts and supply isolation with all sources removed. Confirm 3.3 V logic, combined pull-ups, bus capacitance, rise time, address and compass axes. Unknown pull-ups or module type block connection. A GPS short can remove the shared barometer. Keep optional GPS trim disabled.

## Harness ledger (mm)

Route is model centreline at the reference pack position. Nominal is a rounded design allowance, **not** blank length. Measure terminations, bend radii and service loops, actual twisted envelope and insulation; verify at pack x 88, 92.2 and 106 mm and loaded motion extremes. Gear clearance from the old assumed diameter is not valid evidence. Secure to independent structure, not a moving joint; inspect after abrasion and vibration tests. Do not shorten factory leads based on a drawn length. Servo lead, trimmed horn and retaining hardware need a weighed, non-overlapping mass allocation.

| ID | Model route | Nominal or retain | Stock |
|---|---:|---:|---|
| Wire_LeadBecInPlus | 23.9 | 24 | silicone wire 26 AWG |
| Wire_LeadBecInMinus | 49.7 | 50 | silicone wire 26 AWG |
| Wire_LeadBecOut | 65.0 | 65 | silicone wire 26 AWG, twisted |
| Wire_LeadBalance | 10.3 | retain | balance lead of the battery pack |
| Wire_LeadBatteryMinus | 120.0 | retain | discharge lead of the battery pack |
| Wire_LeadBatteryPlus | 120.0 | retain | discharge lead of the battery pack |
| Wire_LeadEscMinus | 80.5 | 85 | lead of the ESC (100 mm supplied) |
| Wire_LeadEscPlus | 80.1 | 86 | lead of the ESC (100 mm supplied) |
| Wire_LeadGps | 71.6 | 72 | 6-pin SH lead |
| Wire_LeadEscSignal | 77.0 | 77 | silicone wire 2 x 28 AWG + 1 x 26 AWG, twisted |
| Wire_LeadMotorA | 30.2 | 30 | lead of the motor |
| Wire_LeadMotorB | 27.7 | 28 | lead of the motor |
| Wire_LeadMotorC | 30.2 | 30 | lead of the motor |
| Wire_AntennaCoax | 62.3 | retain | part of the T antenna |
| Wire_JumperReceiver | 17.9 | 18 | 4-pin SH lead |
| Wire_LeadServoL | 250.0 | retain | lead of the Hitec HS-55, not cut |
| Wire_LeadServoR | 250.0 | retain | lead of the Hitec HS-55, not cut |

## Failed installed-envelope checks

At least 2.66 mm rotating diameter, not the historical 2.2. The old-centreline clearance screen fails. An alternate 2.70 mm sweep cleared the stage-1 tip cylinder by 3.236 mm but its full circular section overlapped the ESC clip, ESC negative, BEC negative, motor B lead and both edge ties. This trial is rejected. Require revised termination breakouts, return grouping, clearance on real cable, restraint/tie geometry, both slide endpoints and a rerun. No harness cuts authorized.
