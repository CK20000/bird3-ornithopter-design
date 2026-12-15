# bird3 · a buildable flapping-wing robot

Complete design files for **bird3**, an ornithopter designed against the
[flapping-wing robot simulator v3](https://github.com/CK20000/Gazebo-simulation-of-a-flapping-wing-robot):
the mechanism and airframe in FreeCAD, the flight-controller PCB in KiCad, its firmware, the structural checks,
and an illustrated manufacturing and assembly guide.

![bird3 in FreeCAD](docs/images/bird3_v3_iso.png)

> **Pre-hardware design. Nothing here has been built or flown.** Masses, fits, bond strengths and the membrane's
> camber are model values. The firmware has only run in simulation; the supplied image cannot arm.

## The aircraft

| | |
|---|---|
| Span | 1.14 m |
| Predicted mass | 421 g (CG x = 57.5 mm, battery at x = 92.2 mm) |
| Drive | Hacker A10-9L, two-stage reduction 20.1:1, dual crank-rocker, titanium torsion-bar hinge springs |
| Frame | carbon rods and tubes with printed PA12 connectors, longerons on the wing hinge lines |
| Wings and tail | battened membrane wings (4 % camber, two-point root), Bowden-steered elevons, dorsal fin |
| Avionics | own STM32F405 flight controller (this repository), ExpressLRS receiver, M10 GPS, 3S 1300 mAh |
| Simulated level flight | 9.5 m/s at 5.9 Hz on 14.9 W, 20.5 % less drive power than the earlier bird2 |

![Gearbox cutaway](docs/images/gearbox_hardware_cutaway.png)

## Start here

- **[Manufacturing and assembly guide (PDF)](docs/bird3_build_guide.pdf)** · [web edition](docs/bird3_build_guide.html):
  shop methods for every part, buying list, illustrated assembly sequence and acceptance checks, with two cost
  estimates for Sri Lanka (aerospace-grade one-off build and hobbyist build).
- [Cost workbook](docs/bird3_cost_LK.xlsx): quantities, prices, sources and dates behind the estimates.
- [Design record](docs/mechanism_v3.md): why the mechanism looks the way it does, every part, what was checked.
- [Structure report](docs/structure_report.md): connector FEA, frame load paths and vibration modes.
- [Engineering report (PDF)](docs/bird3_engineering_report.pdf) · [web edition](docs/bird3_engineering_report.html): the full design review, including the fixes made after the 17-part expert review.
- [Wiring](docs/wiring.md): harness routes and connections.
- [Flight-controller specification](docs/flight_controller_spec.md) · [PCB](pcb/README.md) · [firmware](firmware/README.md).

## What was checked (in software)

- **Mates:** 368 solids, no loose part, no unintended overlap.
- **Clearance:** every moving part against the frame and the wiring at 72 positions through the flap cycle; the
  nearest cable is 3.13 mm from a moving part.
- **Structure:** finite-element analysis of all 22 printed connectors under flight loads; every margin ≥ 1.00, the
  lowest 1.04 at the rear yoke. First elastic mode 16.87 Hz, none inside the 4–10.5 Hz flapping range.
- **Flight controller (layout B):** 0 DRC, 0 ERC, 0 schematic–layout mismatches in KiCad 9; every fast signal over
  a solid ground reference.
- **Firmware:** tested in closed loop against the simulator's physics with sensor-like data only (noisy gyros,
  pressure ripple). 30 s height hold at 9.5 m/s: 0.025 m RMS offset. Every build compares the pin map, sensor
  positions and orientations with the KiCad files and stops if they disagree.

![Frame load paths and connector margins](docs/images/structure/frame_map.png)

## Layout

| folder | content |
|---|---|
| `cad/` | FreeCAD models (`bird3_airframe.FCStd`, `bird3_flapping_mechanism.FCStd`, `bird3b_inplane_mechanism.FCStd`), STEP exports, print meshes (`cad/print/`), CNC profiles (`cad/cnc/`), board outline (`cad/pcb/`), renders |
| `docs/` | build guide, cost workbook, design record, structure report, flight-controller specification, patent pre-screen |
| `results/` | bill of materials and cut list (`results/generative/frame_kit/`), mass budget and clearance (`results/layout/`), mate report, linkage loads, FEA results |
| `tools/` | FreeCAD macros (`tools/freecad/`) and the design scripts that generate the frame, BOM, checks and analyses |
| `pcb/` | KiCad 9 project of the flight controller (layout B), footprints, 3D models, checks |
| `firmware/` | bare-metal C firmware for the board, host tests and PCB comparison |

**FreeCAD macros** set `ROOT` near the top of each script; change it to the path of your clone before running.
**Firmware tests** need the simulator: clone it next to this repository or set `ORNITHOPTER_SIM` to its path
(see [firmware/README.md](firmware/README.md)).

## Known open points

- The rear yoke has the smallest strength margin (1.04); test it before any powered trial.
- Check the motor pinion against the real cyclic gear load before ordering (guide, drive procurement note).
- The optional 9 g camera moves the CG to 58.5 mm at the battery's rearmost position.
- Nothing has been manufactured; component, assembly and flight qualification are still to do.

## License

Hardware, CAD and documentation: CERN-OHL-S-2.0 (`LICENSE`). Firmware: Apache-2.0 (`firmware/LICENSE`); the
bundled `firmware/vendor.zip` keeps the licenses of its upstream projects. See `NOTICE`.
