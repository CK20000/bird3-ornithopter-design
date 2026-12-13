# Patent pre-screen (not legal advice)

The designer asked whether the wing-tilt mechanisms near the wing root seen on Festo's birds are covered by patents,
because v3 is to be published as open source.  This is an engineer's first look at the public record, made to steer
the design away from obvious conflicts.  **It is not a freedom-to-operate opinion.**  Before selling kits or
hardware, have a patent attorney check the countries concerned.

## What was looked at

| document | owner | filed / granted | what it claims (short) | status as far as found |
|---|---|---|---|---|
| EP 2 683 608 B1, "Flapping wing device and method for operating a flapping wing device" (WO 2012/119761) | Festo AG & Co. KG | filed 2012, granted 20 Dec 2017 | a flapping wing of at least two sections joined by a hinge, with rib elements on the wing spar that an **actuator in the wing** pivots about the spar axis, twisting the wing (SmartBird's "active articulated torsional drive") | European patent; can stay in force until 2032 in the states where fees are paid - treat as in force |
| DE 10 2009 015 974, "Flügelanordnung und damit ausgestattetes Fortbewegungsgerät" | Festo AG & Co. KG | filed 26 Mar 2009, granted 7 Nov 2013 | a flexible flapping wing whose longitudinal spar arrangement is adjustable between working positions | German patent; maximum term to 2029 if maintained - treat as in force |
| US 9 216 823, "Wing flapping mechanism and method" | (see the record) | filed 2014, issued 22 Dec 2015 | a wing flapping drive mechanism | not analysed in detail; US only |

Sources: EPO publication server (EP2683608B1), DPMA/espacenet record of DE102009015974, Justia/USPTO record of
US9216823, Festo's SmartBird documentation (media.festo.com, document 113631).  Searched December 2026.

## How bird3 stays clear of these

* **No actuator in or on the wing and no powered twist.**  bird3's wing twists passively: a stiff leading-edge spar,
  battens and a membrane with a free trailing edge (the classic hobby-ornithopter wing, public for decades).  The
  wing study (`docs/wing_design.md`) found powered root feathering worse than the passive twist anyway.
* **One-piece wing.**  bird3 does not use a two-section wing with a hinge between the sections.  The jointed-wing
  options exist only in the simulator.
* **The second root hinge** (the rear knuckle) is on the same axis as the main hinge and carries the wing's chordwise
  load; it does not pivot ribs about the spar and twists nothing.
* **The drive** - a motor, a two-stage spur reduction, two meshing output gears and a crank-rocker four-bar per wing -
  is the textbook ornithopter drive (dual-crank gearboxes of rubber-band and RC ornithopters since the 1990s, e.g.
  Kinkade's Slow Hawk, Park Hawk, Cybird).  Torsion-bar hinge springs are classic machine elements.

## What would need a closer look

* Anyone adding an **actuated wing twist** (servo-driven ribs, a torsion drive in the wing, a hand wing on a hinge
  with active twist) to a bird3 derivative: that is close to EP 2 683 608.
* Selling or publishing **two-section wings with active elements** in Germany or the EPC states before ~2032.
* The US: US 9 216 823 and other flapping-mechanism patents were not analysed; a US search is open.

The simulator itself (software modelling a flapping wing) is not what these patents claim.
