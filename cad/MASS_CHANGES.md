# Mass and centre-of-gravity changes of the CAD (for chat 2, simulator)

Written by the CAD chat whenever the CAD changes the mass or the centre of gravity.  Values are those of
`python tools/make_bird3_airframes.py --dry-run` on the exports of `cad/bird3_airframe.FCStd`
(`results/generative/frame_kit/kit_parts.json`, `components.json`, `ports.json`, `harness.json`,
`results/generative/wings_tail/mass_properties.json`).  Layout frame, x forward, mm.

| Date, time | Change in the CAD | bird3 all-up mass | bird3 centre of gravity x | Battery x (CAD = solved) | bird3b all-up mass | Harness |
|---|---|---:|---:|---:|---:|---:|
| 13 Dec 20:55 | head, struts, front-yoke band, tail tubes and fin keel (state before the wiring fixes) | 420.2 g | 57.51 mm | 92.0 mm | 411.5 g | 8.5 g |
| 13 Dec 21:50 | BEC moved from x 97 to the rear left of the tray (x 60.5, y 13); its own input wires and output pair, two more ties | 421.0 g | 57.51 mm | 92.2 mm | 412.3 g | 9.4 g |
| 13 Dec 23:25 | cables only: BEC minus wire rerouted away from the first-stage gear (50 mm instead of 36 mm); nothing else moved | 421.1 g | 57.51 mm | 92.2 mm | 412.3 g | 9.41 g |

The last row is the current CAD (saved 23:22).  The 0.1 g of the last step needs no action.

Notes for the simulator:
* The airframe files `airframes/bird3`, `airframes/bird3b` were still the 364 g version at 22:30.
* Battery slide 88.0 - 106.0 mm; a camera on the knee ears moves the solved battery position aft by 0.91 mm per gram.
* Body drag area used by the mass model: 38 cm2 (build-up estimate with struts, head rods and head).
