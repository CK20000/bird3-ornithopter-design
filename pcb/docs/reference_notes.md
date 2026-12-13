# What was taken from the reference `the earlier H743 flight controller design (github.com/CK20000/h743-flight-controller)` (read only)

The reference is an STM32H743 flight controller of the same size (36 x 36 mm) with the same sensors.
The bird3 specification has priority; the reference only confirms details the specification leaves open.

## Circuit details checked against the reference netlist (H743_FC.net, Rev A)

| Part | Reference | bird3 board |
|---|---|---|
| ICM-42688-P | pin 7 and pin 9 (INT2/FSYNC/CLKIN) to ground, pins 2, 3, 10, 11 open, VDD = VDDIO | the same |
| BMI270 | pins 2, 3, 9, 11 open, OCSB (10) tied to VDDIO, 10 k pull-up on CSB | pins 2, 3, 9, 10, 11 open (Bosch: not used = do not connect); no CS pull-up (one slave per bus) |
| DPS310 | CSB open, SDO to ground (0x76, a BMP388 has 0x77) | CSB to VDDIO (I2C fixed), SDO to ground: address 0x76 |
| W25Q128JV | 10 k pull-ups on CS, WP, HOLD | 10 k pull-ups on CS, WP and HOLD (standard SPI) |
| USB-C | 5.1 k on CC1 and CC2, USBLC6 with both pins of each line on the line's net, D+/D- straight to the MCU | the same; no polyfuse (not in the specification) |
| I2C pull-ups | 2.2 k to the barometer rail | 2.2 k to 3V3, as the specification says |

## Findings of the reference's design review that this board must not repeat

* Inductor value and saturation current against the converter's datasheet and current limit (BK-1, BK-5, RA-3).
* USB hot plug can ring a small capacitor on VBUS above the 6 V limit of parts behind it (TR-3): check by simulation.
* Every MCU supply pin needs its own close capacitor, by copper length (PDN-1); VCAP capacitors under bias (PDN-3).
* A ferrite bead with 1 uF on VDDA peaks near 150 kHz (PDN-2): a 4.7 ohm resistor is used in the VDDA feed instead; the sensor LDO also has series damping.
* ADC inputs and the crystal away from the converter (BK-3); the hot loop of the converter on one side (BK-2).
* External inputs only on 5 V tolerant pins (FW-1).
* A power feed through a single via (DC-1, DC-2); ground vias beside layer changes (SI-5).
* Text on the silkscreen for every pad a wire is soldered to (MF-5).

## Lessons of its routing and failure logs used for the layout stage

* Via sites are the scarce thing: plan the escape via of every pad before routing; stitch vias last.
* Power as pours and trunks along the edges, never wide tracks through the signal field.
* Write down the pin order at both ends of a fan-out before drawing; reversed order means a layer change.
* Rip-up and re-route for signals with protected nets fixed; one small transaction at a time; after each write
  compare the open connections per net, not only the total; keep a backup to return to.
* A via inside a power region can cut it without DRC noticing: check the pieces of each region after every via.
* Raster search with no safety margin, then an exact check; holes without copper are obstacles on every layer.
* Two zones of one net at the same priority that overlap are a DRC error.
* KiCad 9 Python: `via.GetWidth(layer)`, `zone.IsOnLayer` before `GetFilledPolysList`, `pad.GetShape()`; the
  stack-up is not wrapped (write it as text in the board file); never change footprints through the live API.
* Long kicad-cli jobs (ray-traced renders) in a background session; a rotate value must not start with '-'.
* PowerShell 5 `>` writes UTF-16; numbers in notes come from the board file, not from memory.
