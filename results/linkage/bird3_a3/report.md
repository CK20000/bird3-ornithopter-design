# Linkage loads and strength: bird3 frame kit (421.0 g, 20.1167:1)

Airframe `airframes/bird3/airframe.json`.  Pushrod force + = compression (rod pushes the wing up).

Simulation screening only. Section: CFRP tube 5 x 3 mm. Remaining dimensions, material properties and bearing ratings are reference assumptions from `bird3_a3.json`, not a structural qualification. The climb case is limited to 10.5 Hz.

## cruise (height hold, settled: 25-30 s)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 44.5 | 25.0 | 16.9 | 34.8 | 2.0 | 2.65 | 708 | 3.89e+04 | 1.43 |
| 1 | 44.6 | 24.9 | 17.0 | 34.8 | 2.0 | 2.65 | 708 | 3.9e+04 | 1.43 |

## climb at the speed controller's frequency limit

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 173.7 | 94.7 | 16.9 | 134.2 | 5.8 | 28.91 | 6789 | 2.8e+06 | 1.49 |
| 1 | 171.6 | 92.7 | 17.8 | 132.2 | 5.6 | 26.73 | 6497 | 2.68e+06 | 1.49 |

## pull-up (full pitch stick 1.5 s)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 48.5 | 33.4 | 16.6 | 41.0 | 2.0 | 4.34 | 972 | 6.44e+04 | 1.43 |
| 1 | 48.8 | 33.2 | 16.8 | 41.0 | 2.0 | 4.34 | 972 | 6.44e+04 | 1.43 |

## Strength of the parts (worst case over all load cases and wings)

| part | idealisation | material | peak stress MPa | static | fatigue (Goodman) | buckling | PV | case | note |
|---|---|---|---|---|---|---|---|---|---|
| crank pin | double_shear_pin | steel_hardened | 59 | 16.96 | 6.45 | - | - | climb_full | 3 mm hardened ground pin between the two 7075 webs (gap 3.6 mm) |
| crank webs | beam_rect | al7075 | 36 | 15.73 | 3.03 | - | - | climb_full | two 2 mm webs, each F/2 at the crank radius 6.84 mm, 7 mm wide at the pin boss |
| rod-eye bushes (crank and lever end) | bushing | pom | 19 | 7.34 | - | - | 2.68 | climb_full | PTFE-lined bronze bush 3x4.5x3 (DU 0303 type): dynamic 140 MPa, PV 1.8 MPa m/s continuous, 3.6 short |
| pushrod (7075 dog-bone) | column | al7075 | 14 | 39.53 | 9.39 | 72.64 | - | climb_full | shank 4 x 3 mm (eye width 3), buckling about the thin axis over the full length |
| lever pin | double_shear_pin | steel_hardened | 59 | 16.96 | 6.45 | - | - | climb_full | 3 mm pin across the clevis cheeks |
| clevis cheeks | beam_rect | ti64 | 108 | 8.75 | 4.42 | - | - | climb_full | Ti-6Al-4V rocker: two 1.5 mm cheeks, each F/2 at the 20 mm lever; root 8 mm wide |
| rocker shaft in torsion | tube_torsion | ti64 | 97 | 5.64 | 3.23 | - | - | climb_full | Ti-6Al-4V rocker shaft 6/4 (integral with the clevis) |
| wing spar root in bending | round_bending | cfrp_ud | 310 | 4.85 | 2.59 | - | - | climb_full | CFRP tube 5 x 3 mm at the socket exit (CAD kit) |
| rocker bearings | ball_bearing | bearing | 130 N | 1.67 | L10 21183 h | - | - | climb_full | MF106ZZ (6x10x3) front and rear bulkhead, 3/4 of the pushrod force on one; L10 as rotation (conservative for +-20 deg) |
| crank journal bearings | ball_bearing | bearing | 104 N | 1.82 | L10 31085 h | - | - | climb_full | MF104ZZ / MR104 (4x10x4), two per crank + gear mesh |
| torsion bar | shaft_torsion | ti64 | 282 | 1.95 | 1.30 | - | - | climb_full | Ti-6Al-4V 3.0 mm, 170 mm active |

Factors are strength / stress (>= 1.5 static and >= 1.3 fatigue wanted).  Materials (assumed):

- `steel_hardened`: Su 1000 MPa, Se 380 MPa (hardened steel pin / ball stud)
- `steel_8_8`: Su 800 MPa, Se 250 MPa (M3 bolt, property class 8.8)
- `bearing`: Su 1 MPa, Se 1 MPa (catalogue ratings used instead (NSK))
- `steel_stainless_ball`: Su 700 MPa, Se 250 MPa (stainless ball stud)
- `al7075`: Su 572 MPa, Se 110 MPa (7075-T6 (notched, 1e7))
- `ti64`: Su 950 MPa, Se 480 MPa (Ti-6Al-4V bar, polished)
- `cfrp_ud`: Su 1500 MPa, Se 700 MPa (pultruded carbon rod (0 deg))
- `cfrp_tube_shear`: Su 60 MPa, Se 30 MPa (roll-wrapped carbon tube, in-plane shear)
- `cfrp_plate`: Su 450 MPa, Se 200 MPa (quasi-isotropic carbon plate)
- `pa66gf30`: Su 150 MPa, Se 35 MPa (PA66-GF30, conditioned)
- `pom`: Su 65 MPa, Se 25 MPa (POM ball-link socket)
- `epoxy_bond`: Su 20 MPa, Se 6 MPa (toughened epoxy lap shear)
