# Linkage loads and strength: concept A iteration 1 (dual crank four-bar, pinned eyes)

Airframe `airframes/bird3/airframe.json`.  Pushrod force + = compression (rod pushes the wing up).

## cruise (height hold)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 43.2 | 37.6 | 10.1 | 40.4 | 2.0 | 13.73 | 11588 | 2.19e+06 | 1.39 |
| 1 | 43.3 | 37.4 | 10.1 | 40.3 | 2.0 | 13.76 | 11590 | 2.19e+06 | 1.39 |

## full-power climb (max frequency)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 76.9 | 89.9 | 10.6 | 83.4 | 2.0 | 15.47 | 19333 | 3.82e+06 | 1.40 |
| 1 | 76.6 | 90.5 | 10.6 | 83.6 | 2.0 | 15.14 | 19207 | 3.79e+06 | 1.40 |

## pull-up (full pitch stick 1.5 s)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 52.2 | 58.8 | 9.7 | 55.5 | 2.0 | 6.34 | 19705 | 3.33e+06 | 1.40 |
| 1 | 52.3 | 58.6 | 9.7 | 55.4 | 2.0 | 6.37 | 19701 | 3.33e+06 | 1.40 |

## Strength of the parts (worst case over all load cases and wings)

| part | idealisation | material | peak stress MPa | static | fatigue (Goodman) | buckling | PV | case | note |
|---|---|---|---|---|---|---|---|---|---|
| crank pin | cantilever_pin | al7075 | 229 | 2.50 | 0.48 | - | - | climb_full | 2 mm pin machined on the 7075 crank, eye 3 mm thick |
| rocker pin | cantilever_pin | al7075 | 229 | 2.50 | 0.48 | - | - | climb_full | 2 mm pin on the 7075 horn |
| pushrod | column | cfrp_ud | 29 | 52.07 | 25.41 | 39.67 | - | climb_full | CFRP strip 3 x 2 mm (weak axis) |
| rocker horn | beam_rect | al7075 | 121 | 4.74 | 0.91 | - | - | climb_full | 6 mm wide horn next to the hub |
| horn-to-tube bond | bond | epoxy_bond | 15 | 1.36 | 0.43 | - | - | climb_full | horn bonded on the 6 mm wing tube over its 2 mm thickness |
| wing root tube in torsion | tube_torsion | cfrp_tube_shear | 42 | 1.42 | 0.74 | - | - | climb_full | carbon tube 6/3.2 between horn and spar socket |
| torsion bar | shaft_torsion | ti64 | 325 | 1.69 | 1.13 | - | - | climb_full | Ti-6Al-4V 2.8 mm, active 133 mm |
| hinge bushings | bushing | pa66gf30 | 2 | 14.28 | - | - | 5.57 | pull_up | two flanged sintered-bronze bushings 6 x 2 mm per wing |

Factors are strength / stress (>= 1.5 static and >= 1.3 fatigue wanted).  Materials (assumed):

- `steel_hardened`: Su 1000 MPa, Se 380 MPa (hardened steel pin / ball stud)
- `steel_stainless_ball`: Su 700 MPa, Se 250 MPa (stainless ball stud)
- `al7075`: Su 572 MPa, Se 110 MPa (7075-T6 (notched, 1e7))
- `ti64`: Su 950 MPa, Se 480 MPa (Ti-6Al-4V bar, polished)
- `cfrp_ud`: Su 1500 MPa, Se 700 MPa (pultruded carbon rod (0 deg))
- `cfrp_tube_shear`: Su 60 MPa, Se 30 MPa (roll-wrapped carbon tube, in-plane shear)
- `cfrp_plate`: Su 450 MPa, Se 200 MPa (quasi-isotropic carbon plate)
- `pa66gf30`: Su 150 MPa, Se 35 MPa (PA66-GF30, conditioned)
- `pom`: Su 65 MPa, Se 25 MPa (POM ball-link socket)
- `epoxy_bond`: Su 20 MPa, Se 6 MPa (toughened epoxy lap shear)
