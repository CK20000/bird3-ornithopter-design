> **Historical study only.** Do not fabricate, procure or commission from this document. See the [v4 project and acceptance record](../../README.md), the [current purchasing holds](bird3_cost_LK.xlsx) and [loom corrections](wiring.md).

# bird3: the v3 flapping mechanism, airframe and build

This is the design record of the v3 ornithopter **bird3** (and its sister **bird3b**): why the mechanism looks the
way it does, what every part is, how it is built, what was checked and what was not.  The numbers come from the
FreeCAD models and the tools named in each section; regenerate them with the commands at the end.

| file | content |
|---|---|
| `cad/bird3_flapping_mechanism.FCStd` | concept A, iteration 4: gearbox, crank-rocker per wing, torsion-bar springs, hardware (bearings, shafts, clips, pins) - parametric (spreadsheets `Params`, `Kin`) |
| `cad/bird3_airframe.FCStd` | the whole aircraft: mechanism (linked), frame kit, wings, tail with steering, battery and electronics |
| `cad/bird3b_inplane_mechanism.FCStd` | concept B, iteration 2: central crank, gears parallel to the body (the bird3b airframe) |
| `cad/bird3_frame_kit.step`, `cad/print/kit/*.stl`, `cad/cnc/*` | manufacturing exports (STEP of every kit part, printable STLs, DXF/STEP of the CNC plates) |
| `results/generative/frame_kit/bom.md` | bill of materials and cut list of the frame kit |
| `cad/bird3_mechanism_masses.json` | mechanism mass budget from the CAD volumes (with the hardware) |
| `results/layout/mass_budget.md` | the whole aircraft: masses, positions, centre of gravity |
| `results/layout/clearance/clearance_kit.md` | clearance of every moving part to the frame through the flap cycle |
| `results/linkage/bird3_a3/report.md` | pushrod loads, jerk, strength and fatigue of the crank-rocker parts |
| `results/v3_comparison/summary.md` | v2 against v3 in free flight |

![bird3 gearbox: flanged bearings in the bulkheads, E-clips on the crank journals, spacers on the rocker shafts](images/gearbox_hardware_rear.png)

## 1. Why the v2 crank-rocker was replaced

v2's bird2 drives both wings from one crank through a quick-return four-bar (time ratio 0.92) with long pushrods and
no springs.  The mechanism study (`tools/mechanism_study.py`, `results/mechanism/summary.md`) flew hundreds of
variants in the simulator and found four things that matter much more than the exact link lengths:

1. **A centric crank-rocker** (equal down- and upstroke time) beats the quick return: the wing spends the same time
   in both half-strokes, the pushrod force no longer has one violent half.
2. **Hinge springs tuned to the wing inertia** ($k \approx I\,(2\pi f)^2$) carry the wing's inertial load at the
   stroke ends, so the motor and the pushrods only see the aerodynamic part: pushrod peaks halve and the motor current
   drops by a third.
3. **Gear ratio ~26** puts the motor near its best efficiency at the cruise frequency.
4. **Spring rest angle -16 deg** (the bottom of the stroke) gives a wing that rests low when the motor stops.

At bird2's own mass and drag (equal mass, both retrimmed at 9.5 m/s, `results/v3_comparison/summary.md`), the v3
mechanism alone takes the electrical power from 18.8 W to 16.4 W (-13 %), the rms motor current from 4.25 A to 2.90 A
(-32 %), the pushrod force peak from 88 N to 44 N (-50 %), and the climb at the frequency limit from 1.5 m/s to
1.8 m/s.  The whole v3 aircraft (bird3: lighter, cambered wing, open frame) flies level at 9.5 m/s on 11.9 W
(-37 % against bird2 at the same speed), 2.72 A rms, 53 N pushrod peak, and glides with the motor off at 0.89 m/s
sink (bird2 1.56 m/s).

## 2. Concept A (bird3): dual crank, transverse gearbox

```
 motor (24 x 20 outrunner, along the body axis, at the front)
   -> pinion m0.3 z9 -> stage-1 gear z68 on the pinion shaft
   -> pinion shaft m0.5 z10 -> two meshing output gears z34 (one per side, under each wing hinge)
   -> crank per side (6.84 mm) -> pushrod (22.47 mm) -> rocker lever (20 mm) on the wing hinge shaft
   -> wing spar socket; Ti torsion bar inside the hinge line (2.06 N m/rad, relaxed at -16 deg)
```

* Total reduction $\frac{68}{9}\cdot\frac{34}{10} = 25.69$.  Stroke -16 .. +24 deg, equal half-stroke times,
  transmission angle 63.5 .. 116.5 deg (branch -1).  The CAD kinematics equal the simulator's
  (`airframes/bird3/airframe.json` "four_bar") to 5e-5 deg.
* The two output gears mesh with each other, so the two wings are synchronised mechanically; each has its own crank
  in the plane of its wing hinge, so no cross shaft or long pushrod is needed.  The wing hinges (rocker shafts) are at
  y = +-22 mm, 26 mm above the crank axes: a bird-like shoulder width.
* Gearbox: three CFRP bulkheads (rear, mid, front, 1.5 mm, outlines from a SIMP topology optimisation,
  `results/generative/plate_A3_*`), joined by aluminium standoffs.  No enclosure: the frame kit carries the gearbox.

### 2.1 Hardware: nothing floats

Every rotating part runs in a bought bearing or bush and is located axially by a shoulder, spacer or retaining ring
(`tools/freecad/build_mechanism_hardware.py`, group "Hardware" in the mechanism file, 51 parts):

| joint | parts |
|---|---|
| rocker shafts (6 mm Ti tube, the wing hinge) | MF106ZZ flanged bearings (6 x 10 x 3) in the rear and front bulkheads, flanges outside, **clamped by the frame's rear and front yokes** (0.6 mm counterbores); the rocker's clevis hub is held between the two inner rings by POM spacer tubes (6 x 7.5) |
| crankshafts | **built-up crank** per side: rear journal (4 mm silver steel, MF104ZZ flanged bearing in the rear bulkhead, DIN 6799-3.2 E-clip in a groove outside, spacer/shim inside) + two identical 7075 webs (D-holes) + 3 mm hardened crank pin pressed through both webs + front output shaft (4 mm, MR104 floating bearing in the mid bulkhead, output gear on a D-flat, E-clip in front of the gear).  Both shafts end flush with the inner faces of their webs: the pushrod big end swings through the space between the webs. |
| pushrod eyes | DU 0303 PTFE-lined bushes (3 x 4.5 x 3) on the crank pin and the lever pin, PTFE thrust washers 0.3 mm each side |
| lever pin | 3 mm h6 dowel pressed through both cheeks of the Ti clevis |
| pinion shaft | MF63ZZ in the mid bulkhead + E-clip DIN 6799-2.3; flanged sintered bronze bush in the front bulkhead |
| motor | 4 countersunk M2 x 4 from inside the gearbox, heads flush (16 mm bolt circle) |
| torsion bars | Ti-6Al-4V dog-bone (3 mm active over 170 mm, 4 mm ends), cross-pinned with 1.2 mm hardened pins: front through the spar socket ring, the rocker tube and the bar; rear through the anchor block |
| standoffs | M2 studs join the rear-mid and mid-front standoffs through the mid bulkhead |

Checks in the mechanism file: every hardware part against every mechanism part, and every moving part against
everything, at 12 crank angles over the full revolution - no interference except the intended ones (threads of the
studs and motor screws in their tapped parts; the torsion bar's front pin, because the bar twists elastically and a
rigid CAD solid cannot).  The 9 mm spar-socket ring (1.5 mm wall on the rocker tube) and the rocker tube end flush
with the bearing flange (0.9 mm axial running gap to the yoke) came out of these checks.

![the same with transparent bulkheads: bearing seats, spacers, built-up cranks, gears and clips](images/gearbox_hardware_cutaway.png)

### 2.2 Loads and strength of the crank-rocker (the part that breaks)

`tools/linkage_loads.py` takes the pushrod force, wing acceleration and jerk from the simulator for cruise, the climb
at the frequency limit (10.5 Hz) and a pull-up, and checks every part for static strength, Goodman fatigue, buckling
and bearing PV (`results/linkage/bird3_a3/report.md`, final bird3 airframe):

* The pushrod force **reverses twice per wingbeat** in cruise (compression on the downstroke, tension at the top):
  +53 / -20 N, 1.6 N/ms force rate, wing jerk $3.5\cdot10^4$ rad/s^3.  That is why every pin is in double shear,
  every eye has a bush and nothing relies on a press fit alone.
* **The climb at the frequency limit is the governing case**: +145 / -284 N, with a drive oscillation on top of the
  wingbeat (8-9 force reversals per beat, 55-65 N/ms, wing jerk $5.6\cdot10^6$ rad/s^3) - exactly the "high jerks"
  the owner warned about.  Without the wake model the same climb gives +123 / -96 N with 6 reversals, and one run at
  a slightly different flight condition gave +200 / -100 N with 2 reversals, so the oscillation is real in the model
  but its size depends on the condition; it needs a closer look (drive compliance, pushrod stiffness).
* Factors in that case (strength / stress, targets 1.5 static, 1.3 fatigue): **rocker bearings 1.02 static**
  (MF106ZZ, 213 N on one bearing), **crank bearings 1.11** (MR104ZZ/MF104ZZ, 170 N), torsion bar 1.90 / **1.27**,
  rocker shaft 3.4 / 1.9, Ti clevis cheeks 5.4 / 2.7, crank webs 9.6 / 1.85, crank and lever pins 10.4 / 3.9,
  pushrod 24 / 5.8 (buckling 87), DU bushes 4.7 (PV factor 2.8), wing spar root 3.3 / 2.0 (the 5/3 mm tube of the
  CAD wing: about 2.9 / 1.8).
* **Recommended before flying hard climbs**: 6 x 12 x 4 flanged rocker bearings (MF126ZZ class, about twice the
  static rating; bulkhead bores 12 mm, yoke counterbores 6.9 mm) and 4 x 12 x 4 crank bearings, and a polished
  torsion bar with generous fillets.  In cruise every part has large margins.
* The flapping-frequency limit is 10.5 Hz (v2: 11.5 Hz); above it (full-power climbs reach 13-15 Hz) the pushrod
  peaks reach ~300 N.

### 2.3 Concept B (bird3b)

Central crank with both pushrods on one pin, gears parallel to the body (m0.4 z9/z64 + m0.6 z10/z36, 25.6:1), lateral
motor, plane crank with RSSR pushrods, hinges at y = +-25 mm (`cad/bird3b_inplane_mechanism.FCStd`, iteration 2).
It flies as well as A in the simulator and is 10 g lighter, but its hardware (bearings, retaining rings) is not
detailed in CAD and the frame kit was designed around concept A.  bird3 (A) is the build recommendation.

## 3. Frame kit (revision 2: hinge-line frame)

The owner's layout (`tools/hinge_frame.py`, `results/generative/frame_kit/report.md`): two carbon tubes (6 x 4 mm)
run **on the wing hinge lines** from the rear yoke to the torsion-bar anchor, with the torsion bars running free inside
them; X bracing between them; a front arch with X bracing over the nose; 35 carbon rods (2 mm) in printed PA12
connectors, all members sized with stock sections.

* First natural frequency 209 Hz (target >= 35 Hz, 3 x the flapping limit); worst utilisation 0.58 (buckling, one
  wing blocked); handling poke 1 N anywhere: 0.37 mm.
* The **rear and front yokes** bolt to the gearbox (countersunk M2 from inside into heat-set inserts) and clamp the
  rocker bearing flanges.  Anchor cups take the rear ends of the longerons and the torsion-bar anchor.
* Avionics tray: 1.0 mm CFRP plate under the gearbox; the battery hangs below it on a 3 mm EVA pad in two velcro
  straps; ESC and receiver in snap clips, the flight controller on four grommets; GPS on a cradle on the front-arch hub.
* Tail: the tail boom rods end in the tail hub, which holds the 2 mm steel elevon axle (press fit) and the
  **dorsal fin** (0.5 mm CFRP, 54.6 cm^2, glued into a slot on the hub, between the elevon spines with 8 mm to spare).
* 119 kit parts, 74 g (wings and elevons excluded); 46 printed parts (`cad/print/kit/`), two CNC plates
  (`cad/cnc/bird3_kit_tray_cfrp_1.0mm.dxf`, `cad/cnc/bird3_kit_fin_cfrp_0.5mm.dxf`).

Assembly check (`tools/freecad/check_kit.py check_assembly`): every solid against every other - no unexpected
overlap (36 intended thread engagements), and every part is connected to the mechanism through contacts (nothing
floats).

### 3.1 Clearance through the flap cycle

All 25 moving mechanism parts (cranks, pushrods, rockers, spar sockets, gears, shafts, pins, bushes) are exported at
72 crank angles (`tools/freecad/export_mechanism_meshes.py`) and measured against every kit part with exact
point-to-triangle distances (`tools/clearance_check.py --target kit`, `results/layout/clearance/clearance_kit.md`).
Everything the kit adds keeps >= 3 mm to every part that moves relative to it.  The values below 3 mm are parts that
turn in place (rocker tube end 0.9 mm axial running gap in the yoke, spar-socket ring 2.9 mm, constant) or are
separated by a bulkhead (crank web and pin 2.5 mm through the 1.5 mm rear bulkhead).  The wings sweep -16 .. +24 deg
with >= 7.2 mm to the frame (rear knuckle to the S2 collar), the elevons +-38 deg with >= 3.3 mm.

## 4. Wings

`tools/freecad/build_wings_tail.py` (group WingsAndTail):

* Spar: pultruded carbon tube 5/3 mm to r = 400 mm, 3 mm rod to the tip (r = 550 mm), in the PA66-GF30 spar socket on
  the rocker.
* **Two-point wing root**: the spar socket on the rocker is one hinge point; a printed root fitting carries a straight
  3 mm root rib from the leading edge to the trailing edge, ending in an eye that rides in a **rear knuckle** on the
  longeron (PA12 hub on a 6 x 8 x 6 polymer bush) - a second hinge on the same axis, 144 mm behind the first.  The
  wing's chordwise load (inertia and lift act ~55 mm behind the spar) is reacted as a couple between the two points
  instead of twisting the spar socket: 4 N at the knuckle in cruise, 17 N at the climb peak.
* Four laminated carbon battens (1 x 2 mm) at r = 135 / 240 / 345 / 450 mm with 4 % camber (flat at the root,
  ramped), ripstop membrane 50 g/m^2 sewn as a sleeve round the spar; tip cap.
* Mass 18.2 g per wing, centre of mass 63 mm forward of the hinge reference and 209 mm out (`results/generative/
  wings_tail/mass_properties.json`); inertia about the hinge 1.26e-3 kg m^2 (bird2's wing 1.39e-3): the torsion bars
  put the spring-wing resonance at $\frac{1}{2\pi}\sqrt{k/I} = 6.4$ Hz, just above the 5.4-6 Hz cruise frequency.
* The simulator uses these mass properties and the 4 % cambered-plate section of the wing study.

See `docs/wing_design.md` for the section, jointed-wing and wing-twist studies and `docs/patents_prescreen.md` for
the patent situation of wing-twist mechanisms.

## 5. Tail and steering

* Two elevons (left and right tail halves) on a common 2 mm steel axle in the tail hub, PTFE washers and wheel collars;
  each has a printed root fitting with a 10 mm horn, a 2 mm carbon spine to x = -400 mm, 1.5 mm leading-edge rods,
  a batten and a membrane; 3.8 g each.
* Two 6 g digital micro servos in the servo tray behind the rear bulkhead, single arms with the hole at 7.1 mm:
  +-45 deg servo = +-30 deg elevon.  The hinge moment estimate is 0.1 N m at the elevon; the servo gives ~0.18 N m
  there (simulator: 0.2 N m torque limit).
* Pushrods: 0.8 mm music wire in a PTFE liner (2 x 1) inside an aluminium guide tube (3 x 0.5) bent on the route found
  by `tools/route_tail_pushrods.py` (planar at z = 16.5 mm, 6.4 mm minimum clearance to everything, bend radius
  25 mm, 135 mm long), held by a snap clip on a boom rod and an anchor clip near the hub; Z-bend at the horn,
  screw-lock connector at the servo arm.

## 6. Power train, avionics and centre of gravity

| item | choice | position (x, z) mm |
|---|---|---|
| battery | 3S 1300 mAh LiPo, 105 g, 75 x 34 x 22 | under the tray, x 101.6 (slides in its straps from 92 to 107.5) |
| motor | 24 x 20 mm outrunner class, 18 g | front of the gearbox, on the body axis |
| ESC | 20 A BLHeli, 4.5 g | clip on the tray, x 99.5 |
| flight controller | 30.5 mm class on grommets, 9 g | tray, x 128 |
| receiver | ELRS 2.4 GHz nano | clip at the tray front, x 152.5 |
| GPS + compass | M10 class | cradle on the front-arch hub, x 119.5, z 50 (clear sky view) |
| tail servos | 2 x 6 g micro | servo tray, x 18 |
| wiring | XT30, harness along the tray | 11 g allowance |

Mass budget (`results/layout/mass_budget.md`): **364 g** (bird2: 408 g): mechanism 98.7 g with all hardware (18 g of
it the motor), frame kit 74 g, wings 2 x 18.2 g, elevons 2 x 3.8 g, battery 105 g, electronics and wiring 38 g.
The centre of gravity is set to **x = 57.5 mm** by sliding the battery: the middle of the 57-59 mm band in which
level flight, the climb at the frequency limit and the motor-off glide all passed in the simulator while the fin and
the CG were chosen (section 8).  With 54-56 mm the full-frequency climb departed in roll; part of that was the wake
model's spike problem fixed afterwards, so the band is on the safe side.

## 7. Biology check

Reference bird: common gull (*Larus canus*): 40-46 cm long, span 1.11-1.22 m, ~0.41 kg, head + bill ~87 mm (BTO;
Craik 1997).  bird3: span 1.14 m, 364 g, wing area 0.142 m^2 (wing loading 25 N/m^2, gull ~24 N/m^2), shoulder
width 44 mm (body-side hinges).  The trunk cross-section of the gearbox (~50 x 60 mm) fits inside the frontal area
of a gull-sized body (Pennycuick: $S_b = 0.00813\,m^{0.666}$ m^2 = 46 cm^2 for 0.43 kg).  Where bird3 departs from the
bird: the wing root leading edge sits 63 mm behind the nose (a gull's shoulder is ~120 mm behind the bill tip, ~28 %
of its length) and the tail arm is long (tail hinge 150 mm, fin and elevon trailing edges 260-420 mm behind the body
origin).  An ornithopter has no head and neck to balance and needs a long tail arm for pitch stability without
active tail and body control; bird2 has the same proportions.  The centre of gravity lies 45 mm behind the wing root
leading edge, about a quarter of the root chord, as in gliding birds.

## 8. Flight checks in the simulator

`tools/compare_v2_v3.py` (results in `results/v3_comparison/summary.md`) trims every design at the design speed
(prescribed flapping), then flies it free with all controllers: 30 s level, 14 s climb at the 11.5 Hz frequency
limit, 14 s full-power climb (frequency limit lifted to 16 Hz), and a glide with the motor off from 40 m.  bird3's
design speed is 9.5 m/s: with the cambered wing it trims at a lower pitch than bird2, and at 10.5 m/s its lateral
oscillation grows.

| at 9.5 m/s | mass [g] | f [Hz] | P el [W] | I rms [A] | pushrod peak [N] | climb at the limit [m/s] | full-power climb [m/s] | glide sink [m/s] |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| v2 bird2 (retrimmed; limit 11.5 Hz) | 408 | 6.74 | 18.77 | 4.25 | 88 | 1.54 | 4.56 | 1.56 |
| v3 A mechanism in bird2 (limit 10.5 Hz) | 408 | 6.73 | 16.39 | 2.90 | 44 | 1.84 | 2.47 | 1.35 |
| **bird3** | 364 | 5.44 | 11.86 | 2.72 | 53 | 1.23 | 2.40 | 0.89 |
| bird3b | 354 | 5.32 | 11.49 | 2.72 | 48 | 1.30 | 2.65 | 0.90 |

bird3 climbs less than bird2 at full power because its frequency is limited (10.5 Hz) and its wing is tuned for
cruise; it needs a third less power to stay up.

Lessons from getting there (they matter for the real aircraft too):

* With the CAD wing (heavy carbon leading edge: centre of mass 26 % chord instead of bird2's 45 %) and the uncovered
  kit, the aircraft had almost no side area behind its centre of gravity: the motor-off glide went into a spiral
  dive and the full-frequency climb departed in roll.  The **dorsal fin** fixed both; its 4.3 g at the tail also
  moved the CG back.
* With the fin, the CG band 57-59 mm passed every manoeuvre; 54-56 mm did not pass the full-frequency climb.
* The full-frequency climbs also exposed a numerical problem of the wake model (induced-velocity spikes when the
  wings meet their own newest wake rows); bird3 now caps the wake's induced velocity at 3 m/s
  (`aero.wake.max_induced_speed`, `docs/physics_model.md` I.2), which makes all four manoeuvres pass.
* Build the fin, set the CG with the battery, and test the glide over soft ground first.

## 9. Regenerating everything

FreeCAD 1.x / 26 macros (run in FreeCAD's Python console with both documents open):

```python
exec(open("tools/freecad/build_mechanism_hardware.py").read())
build_hardware(App.getDocument("bird3_flapping_mechanism"), App.getDocument("bird3_airframe"))
exec(open("tools/freecad/build_frame_kit.py").read()); build_kit(App.getDocument("bird3_airframe"))
exec(open("tools/freecad/build_wings_tail.py").read())          # wings, elevons, steering (see the file header)
exec(open("tools/freecad/check_kit.py").read())
check_assembly(App.getDocument("bird3_airframe"), ignore_pairs=WINGS_TAIL_IGNORE)
export_kit(App.getDocument("bird3_airframe"))                    # kit_parts.json, STL, STEP, DXF, clearance meshes
exec(open("tools/freecad/export_mechanism_meshes.py").read())   # three calls of 24 poses each, see its header
exec(open("tools/freecad/mechanism_masses.py").read()); write_masses(App.getDocument("bird3_flapping_mechanism"))
```

then, outside FreeCAD:

```
python tools/clearance_check.py --target kit --title "bird3 frame kit"
python tools/kit_bom.py
python tools/make_bird3_airframes.py --structure kit --keep-trims-from airframes/bird3/airframe.json airframes/bird3b/airframe.json
python tools/compare_v2_v3.py --speed 9.5 --write-trims
python tools/make_gazebo_models.py
```

## 10. Not verified

* Nothing has been built or flown; all flight numbers are from the stand-alone simulator.
* Strength of the bonded joints (rod sockets, spar sleeve, fin tab), the printed parts' long-term creep, and the
  bearing fits in 1.5 mm CFRP plates (press fits need a test plate first).
* Real friction of the PTFE-lined pushrods (Bowden) and the servo's torque at the elevon.
* The body drag area (30 cm^2) is a component build-up estimate; polars of the membrane wing are model values.
* Concept B's hardware is not detailed; the frame kit fits concept A.
* Dog-bone torsion bars need a careful turner (3 mm over 170 mm in titanium); a centreless-ground 3 mm Ti rod with
  bonded 4 mm end sleeves is the fallback.
