> **A3 v4 override • HOLD** — [connection schedule and stop conditions](../../../docs/wiring.md). J4.1 is live battery copper: leave insulated and unwired. J4.2 ground, J4.3 regulated 5 V servo supply only; JP1 open. Prior cut lengths below are study values.

# bird3 wiring harness: leads, plugs and ties

Written by `tools/harness_table.py` from `results/generative/frame_kit/harness.json` (`tools/freecad/build_wiring.py`).  Lengths are the centrelines of the modelled cables; "cut" is the length to cut where it differs (the two ESC leads have to reach over the whole slide of the battery).  Leads that belong to a bought part carry no mass here.

## Leads

| Lead | Wire | Length [mm] | Cut [mm] | Tightest bend [mm] | Added mass [g] | Route |
|---|---|---:|---:|---:|---:|---|
| Battery lead plus 14 AWG (part of the pack) | discharge lead of the battery pack | 120 |  | 5.6 | 0.00 | leaves the front of the pack, turns back and runs aft along its left side under both straps |
| Battery lead minus 14 AWG (part of the pack) | discharge lead of the battery pack | 120 |  | 5.6 | 0.00 | leaves the front of the pack, turns back and runs aft along its left side under both straps |
| ESC lead plus 20 AWG | lead of the ESC (100 mm supplied), cut to length | 80 | 86 | 3.6 | 0.00 | XT60 behind the pack - tie on the tray - battery pad of the ESC; cut to 86 mm: enough wherever the pack sits on its slide (x 88 - 106), drawn with the pack at x 92.2; mass in the 7 g of the ESC |
| ESC lead minus 20 AWG | lead of the ESC (100 mm supplied), cut to length | 80 | 85 | 5.0 | 0.00 | XT60 behind the pack - tie on the tray - battery pad of the ESC; cut to 85 mm: enough wherever the pack sits on its slide (x 88 - 106), drawn with the pack at x 92.2; mass in the 7 g of the ESC |
| Lead flight controller - ESC, 3 wires: motor signal, ground, battery + | silicone wire 2 x 28 AWG + 1 x 26 AWG, twisted | 77 |  | 2.5 | 0.51 | from the pad row on the right edge of the flight controller down to the tray, aft along its right edge (two ties), across over the rear strap and forward between the two ESC leads onto the pads at the rear of the ESC; the third wire brings the battery voltage to the flight controller |
| BEC input + 26 AWG: battery + from the ESC pad | silicone wire 26 AWG | 24 |  | 1.8 | 0.06 | from the pad 6-30V IN of the BEC forward over the rear strap to the battery + pad at the rear of the ESC, soldered onto the joint of the ESC lead |
| BEC input - 26 AWG: battery - from the ESC pad | silicone wire 26 AWG | 50 |  | 1.8 | 0.13 | from the pad GND (input side) of the BEC forward over the rear strap to the battery - pad at the rear of the ESC, soldered onto the joint of the ESC lead; it runs beside the minus lead of the ESC and crosses to the BEC behind the rear strap, over the two ESC leads |
| BEC output pair 2 x 26 AWG: 5 V and ground to the servo rail | silicone wire 26 AWG, twisted | 65 |  | 2.6 | 0.34 | from the pads 5V OUT and GND of the BEC over the rear strap, along the left edge of the tray (two ties) and up onto the ground pad and the servo-rail pad on the left edge of the flight controller |
| Motor lead A 22 AWG | lead of the motor, cut to length | 30 |  | 1.8 | 0.00 | from the end of the motor's cable sleeve over the ESC and down onto its tab; mass in the 20 g of the motor |
| Motor lead B 22 AWG | lead of the motor, cut to length | 28 |  | 1.8 | 0.00 | from the end of the motor's cable sleeve over the ESC and down onto its tab; mass in the 20 g of the motor |
| Motor lead C 22 AWG | lead of the motor, cut to length | 30 |  | 1.8 | 0.00 | from the end of the motor's cable sleeve over the ESC and down onto its tab; mass in the 20 g of the motor |
| Servo L lead 3 x 28 AWG as supplied (flat ribbon, drawn round) | lead of the Hitec HS-55, not cut | 250 |  | 1.4 | 0.00 | three runs along the side rail and one hairpin under the servo tray take up the spare length |
| Servo R lead 3 x 28 AWG as supplied (flat ribbon, drawn round) | lead of the Hitec HS-55, not cut | 250 |  | 1.4 | 0.00 | three runs along the side rail and one hairpin under the servo tray take up the spare length |
| Receiver jumper 4 x 30 AWG: 5 V, ground, TX, RX | 4-pin SH lead, cut | 18 |  | 1.8 | 0.07 |  |
| Receiver antenna coax 1.13 mm (65 mm as supplied) | part of the T antenna | 62 |  | 4.5 | 0.00 | U.FL plug on the receiver; the run across the front of the tray takes up the spare length; no bend under 4.5 mm |
| GPS lead 6 x 30 AWG: 5 V, ground, TX, RX, SDA, SCL | 6-pin SH lead | 72 |  | 3.0 | 0.43 | from the module forward and down to the inboard side of the right front pillar (two ties), then into the front connector of the flight controller |
| Balance lead of the battery 4 x 26 AWG (part of the pack) | balance lead of the battery pack | 10 |  | 2.0 | 0.00 | folded up in front of the pack and taped |

## Plugs and parts

| Part | Stock | Added mass [g] | Notes |
|---|---|---:|---|
| XT60 of the battery pack (female) | XT60 female on the battery leads | 0.00 | mass in the 108 g of the pack; plus at the square end (upper contact), minus at the chamfered end |
| XT60 on the ESC leads (male) | Amass XT60 male | 3.50 | soldered to the two ESC leads, heat shrink over the cups; plus at the square end (upper contact), minus at the chamfered end; its shroud takes the nose of the female 7.5 mm deep |
| Servo L plug (3-pin) on its header | part of the servo | 0.00 |  |
| Servo R plug (3-pin) on its header | part of the servo | 0.00 |  |
| Receiver plug (4-pin, 1 mm pitch) on the flight controller | 4-pin SH lead | 0.10 |  |
| Antenna mount (clip on the right front pillar) | print | 0.22 | snaps on the rod of the right front pillar under its knee socket, arm outboard, and is bonded there (CA); the T element is tied to its pad, 11 mm outboard of the carbon rod |
| Receiver antenna: T element 54 mm (2.4 GHz dipole) | T antenna of the receiver (65 mm coax) | 0.00 | upright, outboard of the right front pillar: vertical polarisation; mass in the 2.2 g of the receiver |
| U.FL plug of the antenna on the receiver | part of the T antenna | 0.00 | the cable leaves sideways through the gap in the right wall of the receiver clip |
| GPS plug (6-pin, 1 mm pitch) on the module | 6-pin SH lead | 0.15 |  |
| GPS plug (6-pin, 1 mm pitch) on the flight controller | 6-pin SH lead | 0.15 |  |
| Balance plug JST-XH 4-pin (part of the pack) | part of the battery pack | 0.00 | taped to the front face of the pack |

## Cable ties

15 ties 2.5 x 100 mm, 3.75 g:

* 1 x Cable tie: the two battery leads behind the pack
* 1 x Cable tie through the tray: the two ESC leads
* 2 x Cable tie round the edge of the tray: lead flight controller - ESC
* 2 x Cable tie round the edge of the tray: output pair of the BEC
* 3 x Cable tie: servo lead on the side rail L
* 3 x Cable tie: servo lead on the side rail R
* 1 x Cable tie: T element on the pad of its mount
* 2 x Cable tie: GPS lead and antenna coax on the right front pillar

Mass added by the harness (wires that are not part of a bought component, plugs, ties, antenna mount): **9.41 g**.
