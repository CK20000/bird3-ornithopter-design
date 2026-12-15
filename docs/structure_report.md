> **Historical study only.** Do not fabricate, procure or commission from this document. See the [v4 project and acceptance record](../../README.md), the [current purchasing holds](bird3_cost_LK.xlsx) and [loom corrections](wiring.md).

> **V4 / HOLD**: 2.2 mm bundle clearance and 17 N load margins are superseded screens. At Ø2.66 mm, estimated harness clearance is only 2.896 mm vs 3 mm required. No manufacture, power or motion release.

# bird3 structure, connector FEA and vibration

**Revision 2 hinge-line frame · Saved analyses, 13 December 2026**

All **22 printed connectors** with a design strength result meet the project's minimum margin of 1.00.
The rear yoke (`RB_T`) has the least reserve: **1.04** with both rear wing knuckles loaded upwards at 17 N each.
The first elastic mode of the 421.9 g airframe is **16.87 Hz**, above the entire **4–10.5 Hz** wing-beat range.
The wing beat itself misses the modes, but its harmonics still cross them.

These results describe the configurations in the linked project files. No analysis was rerun for this report.

## Frame and load paths

The [frame layout](../results/generative/frame_kit/frame_kit.json) places a 6 mm OD, 4 mm ID carbon tube on each
wing hinge line. The titanium torsion bars run freely inside the tubes. The two longerons and 43 glued carbon rods
form the frame: 39 rods are 2 mm in diameter and the four connecting the head to the arch knees and tray feet are 3 mm.

![Side view of the frame. The rear yoke has margin 1.04, the two anchors 1.27 each and the head 1.65.](images/structure/frame_map.png)

*Side projection of the saved member centre lines. Left and right overlap. Grey links show connections within
printed parts. Each margin comes from that part's own governing case, not a single load on the whole frame.*

- **Wing loads.** The spar socket and the rear knuckle, 144 mm apart, react wing-root torque as a couple.
  The knuckle loads the longeron between the rear-yoke cup (`LR`) and the anchor cup (`LE`). The 17 N upward
  case governs the rear yoke and both anchors. The tube seat `LR_R` belongs to `RB_T`, which explains the
  different part and socket names in the strength table.
- **Nose loads.** The rim of the head bears on the rear-wall shoulder of `HD`. The four rods transmit the load
  to the knees (`NA`) and tray feet (`TE`), then into the braced cage. The frame analysis considers both a rigid
  tray and a tray that carries only in-plane loads.

The [rigid-jointed frame analysis](../results/generative/frame_kit/report.md) reports maximum **utilisations**
of 0.30 for rods and tubes, 0.65 for buckling, 0.47 for socket bonds and 0.57 for printed sleeves. All four maxima
occur under the 140 N oblique nose load from either side with the tray acting as a membrane. The highest deflection,
0.42 mm, occurs under the oblique load from above with the same tray model. **Lower is better for utilisation**
(limit 1.00); the local connector margins below use the opposite convention.

## Socket fillets and joint details

The [printed sockets](../tools/freecad/build_frame_kit.py) have a nominal wall of 1.5 mm and a 0.10 mm radial
adhesive gap. The 2 mm rods seat 6 mm deep and the 3 mm rods 9 mm deep. The head uses 2.0 mm sleeve walls
and conical roots. A 1 mm bleed passage lets air, powder and excess adhesive escape. At the cage corners the
passage is lifted 0.15 mm off the bore floor; at the head it runs along the rod axis through the rear wall.

Sleeves less than 45° apart would leave a narrow slit. The [node design](../tools/freecad/node_blend.py)
merges their outer surfaces into one body while retaining individual bores. Fillets round the remaining inside
corners. The [socket inspection record](../results/generative/frame_kit/socket_report.json) distinguishes two
kinds of edge:

- **Between sleeves:** no socket body reports an unrounded crease in its `left` list. The recorded radius is
  1.2 mm on the rear yoke, cage corners, anchors and tray feet, 1.0 mm on the front yoke and GPS hub, and
  0.6 mm at the six-sleeve knees. The three tail sockets share one outer body with no intervening crease.
- **Between socket body and mount:** the collars and GPS hub have 0.8 mm junction fillets. The yokes, anchors,
  tray feet, knees, tail hub, head and servo tray did not retain these additional fillets (`junction.kept` is
  false). A smooth sleeve blend does not imply a rounded flange.

### What the blends change

The [pure-bending comparisons](../results/fea/connectors.json) apply 100 N·mm to one socket and hold the other
bores fixed. The reported stress concentration factor `kt_outside` compares the outside von Mises stress with
nominal sleeve bending stress. **Lower is better here.** Values below 1 are not failed strength margins.

| Node | Loaded socket | Plain sleeves | Blended node |
|---|---|---:|---:|
| `CF_L` | `CF_L-CR_L` | 1.57 | 1.09 |
| `NA_L` | `NA_L-HD` | 1.49 | 1.31 |
| `CR_L` | `CR_L-ST_L` | 1.42 | 1.12 |
| `H2` | `H2-LE_R` | 1.16 | 0.90 |
| `C71_B` | `C71_B-ST_R` | 1.83 | 0.67 |

All five matched pairs have lower factors with the blends. That does not guarantee a lower stress under every
combination of rod loads. For example, under a blocked wing the outside stress at `C71_B` was 4.64 MPa for the
plain reference and 5.40 MPa for the blended design. Its design margin is still 5.93.

## Connector strength: static finite-element analysis

The [connector loads](../results/fea/connector_loads.json) give forces and moments at the intersection of the
socket axes. For each part, the [load selection](../tools/connector_loads.py) identifies the highest nominal
sleeve stress relative to the allowable. The [local analysis](../tools/freecad/connector_fea.py) then applies
the corresponding case's member loads together. It does not solve every connector under every frame load case.

- **Material and mesh:** linear elastic PA12, Young's modulus 1,700 MPa, Poisson's ratio 0.40. Gmsh generated
  straight-sided, ten-node tetrahedra for CalculiX. The limiting rear-yoke run used a 0.90 mm element setting,
  56,066 tetrahedra and 93,100 nodes.
- **Supports:** the glued rods act through rigid socket bores. Mounted connectors are held at their mounting
  holes, free nodes at a lightly loaded socket, and the head at the shoulder supporting the rim. The torsion-bar
  passage behind a tube seat is free.
- **Stress criterion:** the project reports both the unrestricted peak and the highest von Mises stress away
  from load introduction. The latter excludes constrained face nodes and their neighbourhood using a 0.6 mm
  cell grid. An ideal rigid insert can create a stress singularity at a bore mouth. At `RB_T`, the unrestricted
  peak is **44.68 MPa**; the outside value used for acceptance is **23.17 MPa** against **24 MPa**. The check
  does not establish the local strength of the bond line or contact edge.

**Margin** is the allowable divided by the outside von Mises stress. A value of 1.00 meets the criterion;
higher is better. The project uses 12 MPa for flight, 24 MPa for rare loads and 32 MPa for abnormal loads.
The [saved strength results](../results/fea/connectors.json) below use `margin_outside` as recorded, not ratios
recomputed from rounded stresses. They exclude the `plain_` references and `_M100` bending tests.

**Load key.** The rare cases in this table apply 17 N upwards at each knuckle or 10 N at a handling point.
Abnormal cases are a blocked wing applying 1.44 N·m at the bar anchor or a 140 N nose impact at 30° from the
indicated direction. “Flexible tray” means the membrane model. The socket column names the nominal governing
load path, not necessarily the location of peak stress.

| Part | Socket | Governing case | Allowable (MPa) | Outside (MPa) | Margin |
|---|---|---|---:|---:|---:|
| `RB_T` | `LR_R-S1_R` | Both knuckles up | 24 | 23.17 | 1.04 |
| `AN_L` | `AN_L-ST_L` | Both knuckles up | 24 | 18.89 | 1.27 |
| `AN_R` | `AN_R-ST_R` | Both knuckles up | 24 | 18.95 | 1.27 |
| `HD` | `HD-NA_L` | Right impact, flexible tray | 32 | 19.42 | 1.65 |
| `TE_R` | `TE_R-HD` | Upper impact, rigid tray | 32 | 16.82 | 1.90 |
| `TE_L` | `TE_L-HD` | Upper impact, rigid tray | 32 | 16.50 | 1.94 |
| `CF_T` | `FY_L-NA_L` | Right impact, flexible tray | 32 | 13.94 | 2.30 |
| `NA_L` | `NA_L-HD` | Right impact, flexible tray | 32 | 11.02 | 2.90 |
| `NA_R` | `NA_R-HD` | Left impact, flexible tray | 32 | 11.01 | 2.91 |
| `HG` | `HG-NA_R` | Handling at HG, +z | 24 | 7.53 | 3.19 |
| `CR_L` | `CR_L-ST_L` | Right impact, flexible tray | 32 | 7.88 | 4.06 |
| `CR_R` | `CR_R-ST_R` | Left impact, flexible tray | 32 | 7.89 | 4.06 |
| `CF_L` | `CF_L-CR_L` | Upper impact, flexible tray | 32 | 6.85 | 4.67 |
| `CF_R` | `CF_R-CR_R` | Upper impact, flexible tray | 32 | 6.85 | 4.67 |
| `H2` | `H2-LE_R` | Handling at H2, +z | 24 | 4.10 | 5.86 |
| `C71_B` | `C71_B-ST_R` | One wing blocked | 32 | 5.40 | 5.93 |
| `H1` | `H1-S1_R` | Handling at H1, +z | 24 | 4.01 | 5.98 |
| `TAIL` | `TAIL-AN_R` | Handling at TAIL, +y | 24 | 2.85 | 8.41 |
| `S2_L` | `S2_L-H2` | Handling at H2, +z | 24 | 2.10 | 11.41 |
| `S1_L` | `S1_L-H1` | Handling at H1, +z | 24 | 2.10 | 11.42 |
| `S1_R` | `S1_R-H1` | Handling at H1, +z | 24 | 2.10 | 11.43 |
| `S2_R` | `S2_R-H2` | Handling at H2, +z | 24 | 2.07 | 11.58 |

## Vibration of the complete airframe

The [revised model](../results/fea/airframe_modes.json) reports **no elastic mode from 4 to 10.5 Hz**, including
the endpoints. The [earlier model](../results/fea/airframe_modes_before.json) had two in that band, both
dominated by elevon motion.

![The first two elastic frequencies move from 8.58 and 9.30 Hz to 16.87 and 19.33 Hz. Mode 3 is wing motion at 20.91 Hz.](images/structure/elastic_modes.png)

*Frequencies from the two saved modal records. The three views come from the [mode sheet](images/bird3_modes.png).
Their displacement is exaggerated, not a predicted vibration amplitude.*

The earlier 407.8 g configuration used a solid 2 mm elevon spine, a 1.5 mm leading-edge root rod and no fin keel.
The revised 421.9 g configuration uses 3 mm OD, 2 mm ID tubes for the spine and leading-edge root, plus a 2 mm
fin keel. The head and the struts between the cage and tray also differ, so the comparison does not isolate
one modification.

The [complete-airframe model](../tools/airframe_modes.py) is free-free: no ground support, with the crank locked
and the wing roots fixed to a rigid gearbox. It includes frame and wing beams, torsion bars, tail, tray, battery,
equipment and wiring masses. It assumes 4,000 N·mm/rad rotational stiffness for the servo and elevon linkage.
The frame-only result of 250 Hz has the gearbox, servo tray and tray fixed. It is not the first mode of the
assembled aircraft.

### Excitation crossings

The first frequency column is the **natural frequency**. The last three give the **wing-beat rate** at which
that excitation meets the mode, not three more natural frequencies. Bold values carry the study's cruise flag
(5.5–7.5 Hz before rounding). A dash means no crossing in the operating range. Percentages are shares of modal
kinetic energy; the letter is the main axis of motion.

| Mode | Natural (Hz) | Dominant motion | 2× (Hz) | 3× (Hz) | Shaft 3.4× (Hz) |
|---:|---:|---|---:|---:|---:|
| 1 | 16.87 | Elevons, 48% each (z) | 8.44 | **5.62** | 4.96 |
| 2 | 19.33 | Elevons, 40% each (z) | 9.67 | **6.44** | **5.69** |
| 3 | 20.91 | Wings, 45% each (z) | 10.45 | **6.97** | **6.15** |
| 4 | 25.51 | Elevons, 36% each; fin, 26% (z) | — | 8.50 | 7.50 |
| 5 | 27.49 | Elevons, 48% each (z) | — | 9.16 | 8.09 |
| 6 | 28.34 | Fin, 52%; elevons, 19% each (y) | — | 9.45 | 8.34 |

At **5.62 Hz** the third harmonic coincides with the first elevon mode. At **10.45 Hz** the second harmonic
coincides with the first wing mode. The [Campbell diagram](images/bird3_campbell.png) also shows the motor
and gear-mesh orders. At a 6.00 Hz wing beat, the motor order (20.12×) crosses the 120.80 Hz wing mode.
The first body-dominated modes, largely in the torsion bars, are 351.50 and 352.55 Hz;
the gear-mesh order (34×) reaches them at 10.34 and 10.37 Hz respectively, above the diagram's vertical scale.

### What to verify on the hardware

A frequency crossing alone does not predict response amplitude. The locked-crank model omits joint play,
bearing and gear-train compliance, aerodynamic added mass and aerodynamic damping. The static checks do not
establish fatigue life or crash survival. Prioritise a load test of the rear-yoke cups and anchor bonds, then
a tap test with the equipment installed and a vibration sweep through the listed crossings. Watch the elevons
in cruise and the wings and torsion bars near the upper end of the operating range.
