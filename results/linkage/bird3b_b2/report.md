# Linkage loads and strength: bird3b frame kit (412.3 g, 24:1)

Airframe `airframes/bird3b/airframe.json`.  Pushrod force + = compression (rod pushes the wing up).

Simulation screening only. Section: CFRP tube 5 x 3 mm. Remaining dimensions, material properties and bearing ratings are reference assumptions from `bird3b_b2.json`, not a structural qualification. The climb case is limited to 10.5 Hz.

## cruise (height hold, settled: 25-30 s)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 41.1 | 18.8 | 16.2 | 30.0 | 2.0 | 1.88 | 631 | 4.92e+04 | 1.43 |
| 1 | 41.2 | 18.7 | 16.4 | 30.0 | 2.0 | 1.88 | 631 | 4.92e+04 | 1.43 |

## climb at the speed controller's frequency limit

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 143.3 | 98.5 | 16.4 | 120.9 | 5.6 | 24.51 | 7135 | 2.97e+06 | 1.49 |
| 1 | 144.3 | 87.8 | 17.3 | 116.0 | 5.6 | 23.95 | 7082 | 2.92e+06 | 1.49 |

## pull-up (full pitch stick 1.5 s)

| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 45.4 | 26.3 | 16.2 | 35.9 | 2.0 | 3.08 | 859 | 5.23e+04 | 1.43 |
| 1 | 45.7 | 26.1 | 16.5 | 35.9 | 2.0 | 3.08 | 859 | 5.23e+04 | 1.43 |

## Strength of the parts (worst case over all load cases and wings)

| part | idealisation | material | peak stress MPa | static | fatigue (Goodman) | buckling | PV | case | note |
|---|---|---|---|---|---|---|---|---|---|
| crank pin (both rod ends) | double_shear_pin | steel_hardened | 92 | 10.89 | 4.14 | - | - | climb_full | 4 mm pin, rod ends at y +-3.5 between webs at +-7.5: M = 4 F, 2 F through the pin |
| crank webs | beam_rect | al7075 | 37 | 15.58 | 3.00 | - | - | climb_full | two 2 mm webs, each F (half of both rods) at the crank radius |
| rod ends (M3, steel/PTFE) | rated | bearing | 144 N | 3.47 | 1.39 | - | - | climb_full | ASSUMED rating: check the data sheet of the chosen M3 rod end |
| pushrod (CFRP rod 4 mm) | column | cfrp_ud | 11 | 131.57 | 69.32 | 132.50 | - | climb_full | pultruded rod, rod ends bonded/threaded |
| lever bolt (M3, double shear) | double_shear_pin | steel_8_8 | 84 | 9.48 | 2.96 | - | - | climb_full | M3 8.8 bolt through the clevis (gap 6.2 mm) |
| clevis cheeks | beam_rect | ti64 | 90 | 10.54 | 5.32 | - | - | climb_full | Ti-6Al-4V rocker: two 1.5 mm cheeks, each F/2 at the 20 mm lever |
| rocker shaft in torsion | tube_torsion | ti64 | 80 | 6.86 | 3.87 | - | - | climb_full | Ti-6Al-4V rocker shaft 6/4 (integral with the clevis) |
| wing spar root in bending | round_bending | cfrp_ud | 254 | 5.90 | 3.10 | - | - | climb_full | CFRP tube 5 x 3 mm at the socket exit (CAD kit) |
| rocker bearings | ball_bearing | bearing | 108 N | 2.01 | L10 27537 h | - | - | climb_full | MR106ZZ (6x10x3) |
| crank bearings | ball_bearing | bearing | 144 N | 2.98 | L10 120659 h | - | - | climb_full | 695ZZ (5x13x4), NSK Cr 1080 N / C0r 430 N (catalogue value to confirm), each about one rod force |
| torsion bar | shaft_torsion | ti64 | 281 | 1.95 | 1.30 | - | - | climb_full | Ti-6Al-4V 3.0 mm, 170 mm active |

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
