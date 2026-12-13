# Linkage loads and strength: concept B iteration 1 (plane crank, ball links)

Airframe `.tools/runs/mech/loads_bird3b/bird3b.json`.  Pushrod force + = compression (rod pushes the wing up).

## cruise (height hold)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 45.5 | 31.3 | 10.9 | 38.4 | 2.0 | 8.44 | 14482 | 2.46e+06 | 1.39 |
| 1 | 45.6 | 31.1 | 11.0 | 38.4 | 2.0 | 8.39 | 14479 | 2.46e+06 | 1.39 |

## full-power climb (max frequency)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 74.6 | 82.2 | 11.7 | 78.4 | 2.0 | 22.10 | 22433 | 4.18e+06 | 1.40 |
| 1 | 74.3 | 83.2 | 11.7 | 78.7 | 2.0 | 22.18 | 22565 | 4.22e+06 | 1.40 |

## pull-up (full pitch stick 1.5 s)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 49.8 | 51.1 | 10.6 | 50.5 | 2.0 | 14.06 | 9055 | 1.75e+06 | 1.40 |
| 1 | 49.9 | 50.9 | 10.7 | 50.4 | 2.0 | 14.11 | 9051 | 1.75e+06 | 1.40 |

## Strength of the parts (worst case over all load cases and wings)

| part | idealisation | material | peak stress MPa | static | fatigue (Goodman) | buckling | PV | case | note |
|---|---|---|---|---|---|---|---|---|---|
| crank ball stud | cantilever_pin | steel_hardened | 621 | 1.61 | 0.61 | - | - | climb_full | M2 ball stud (root 1.6 mm), ball centre 3 mm from the gear / arm face |
| rocker ball stud | cantilever_pin | steel_hardened | 621 | 1.61 | 0.61 | - | - | climb_full | M2 ball stud in the horn |
| ball-link sockets | rated | pom | 83 N | 1.80 | 0.60 | - | - | climb_full | M2 POM ball links; rating assumed (no catalogue value) |
| pushrod | column | cfrp_ud | 46 | 32.24 | 15.50 | 3.13 | - | climb_full | pultruded carbon rod 1.5 mm, pinned ends |
| crank arm (right) | beam_rect | al7075 | 11 | 52.64 | 10.12 | - | - | climb_full | section at the hub |
| rocker horn | beam_rect | al7075 | 41 | 14.08 | 2.71 | - | - | climb_full | section next to the 10 mm hub |
| horn-to-tube bond | bond | epoxy_bond | 13 | 1.52 | 0.47 | - | - | climb_full | horn bonded on the 6 mm wing tube over its 2 mm thickness |
| wing root tube in torsion | tube_torsion | cfrp_tube_shear | 38 | 1.57 | 0.80 | - | - | climb_full | carbon tube 6/3.2 between horn and spar socket |
| torsion bar | shaft_torsion | ti64 | 325 | 1.69 | 1.13 | - | - | climb_full | Ti-6Al-4V 2.8 mm, active 133 mm |
| hinge bushings | bushing | pa66gf30 | 4 | 10.10 | - | - | 5.19 | climb_full | two flanged sintered-bronze bushings 6 x 2 mm per wing |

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
