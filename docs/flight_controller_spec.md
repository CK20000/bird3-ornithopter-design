> **A3 v4 override • HOLD** — [connection schedule and stop conditions](wiring.md). J4.1 is live battery copper: leave insulated and unwired. J4.2 ground, J4.3 regulated 5 V servo supply only; JP1 open. Prior cut lengths below are study values.

# bird3 flight controller board: specification for the PCB design

Status: specification, version 0.2 (2026-12-13).  Nothing here has been built or tested; the pin map is a proposal
(section 5) and the part numbers are suggestions that must be checked for stock before the schematic is frozen.

Change from 0.1 to 0.2 (nothing moves on the board): the external BEC of the servos is no longer fed through the
board.  Its input pair is soldered to the battery pads of the ESC, so the pad `VBAT_OUT` on the left edge is a
**spare** (leave it if it is already drawn, or drop it), the VBAT net carries the board's own 0.35 A only, and the
1.5 A track from the right to the left edge is not needed any more.  The left pad row still takes the output
pair of the BEC on its pads `GND` and `5V_SERVO`.

The board is the one modelled in `cad/bird3_airframe.FCStd` (object `KitFlightControllerBoard`, shape and
connection points in `tools/freecad/avionics.py`).  Mechanical numbers in this document are the numbers of that
model: a board made to them drops into the airframe and meets the wiring harness of `docs/wiring.md`.

## 1. What the board does

| Function | Requirement of bird3 | Provided |
|---|---|---|
| flapping motor | 1 ESC (Hobbywing XRotor Micro 20A BLHeli), PWM or DShot | 1 timer output with DMA (+1 spare) |
| elevons | 2 servos Hitec HS-55, 50 Hz PWM, 5 V | 2 timer outputs on their own timer, 2 headers on the servo rail |
| attitude | body vibrates with the wing beat (4 - 10.5 Hz and harmonics) | 2 IMUs of different make on separate SPI buses |
| height | pressure pulses of the wing beat reach the sensor | 1 barometer under foam, filtered in firmware |
| radio | ExpressLRS receiver (CRSF, 420 kbaud) | UART + 5 V on a 4-pin connector |
| position | M10 GPS with compass | UART + I2C + 5 V on a 6-pin connector |
| supply | 3S LiPo (9.0 - 12.6 V); the ESC has no BEC | 5 V / 2 A buck for the board, receiver and GPS; the servos get 5 V from the external Matek BEC (fed from the battery pads of the ESC), which comes in on the pads `GND` and `5V_SERVO` |
| logging | flight logs for tuning the flapping controller | 16 MB SPI flash |
| setup | firmware load and configuration | USB-C (full speed), DFU boot button, SWD pads |

Not on the minimal board: OSD, SD card, CAN, current sensor (pads for an external one are provided), second
barometer, on-board compass (it is in the GPS module, away from the motor leads).

## 2. Mechanical

![Flight controller board, top view with dimensions](images/bird3_fc_board.png)

The same geometry as a DXF for the PCB tool (outline and holes on `Edge.Cuts`, connector outlines, pads and
keep-outs on their own layers, mm, origin = centre of the board): `cad/pcb/bird3_fc_board.dxf`; as a table:
`cad/pcb/bird3_fc_board.json`.  Both and the picture are written by `tools/fc_board_drawing.py`.

Board frame: origin in the centre of the board, **+x towards the nose**, +y to the left of the aircraft, component
side up.  Second pair of columns: the same point measured from the rear right corner of the 36 x 36 outline.

| Feature | x | y | from rear edge | from right edge | Notes |
|---|---:|---:|---:|---:|---|
| outline | -18 ... 18 | -18 ... 18 | 0 ... 36 | 0 ... 36 | 36.0 x 36.0 mm, corners R3.0, thickness 1.6 mm |
| mounting holes (4) | +-15.25 | +-15.25 | 2.75 / 33.25 | 2.75 / 33.25 | 4.0 mm, not plated, for M3 silicone grommets (7 mm); no parts within 8 mm diameter |
| J_SERVO_L, 3-pin 2.54 mm right-angle | -16.45 | +7.40 | 1.55 | 25.40 | top side, pins point aft and overhang the rear edge by 6 mm; body 2.5 x 7.62 |
| J_SERVO_R, 3-pin 2.54 mm right-angle | -16.45 | -7.40 | 1.55 | 10.60 | as above |
| ESC pad VBAT | -10.50 | -16.60 | 7.50 | 1.40 | right edge; pads 1.8 x 2.2 mm, 2.54 mm pitch, 0.3 mm from the edge |
| ESC pad GND | -7.96 | -16.60 | 10.04 | 1.40 | |
| ESC pad SIGNAL | -5.42 | -16.60 | 12.58 | 1.40 | |
| pad VBAT_OUT (spare) | -10.50 | +16.60 | 7.50 | 34.60 | left edge; same pad size and pitch; not used by the harness (version 0.2) |
| BEC pad GND | -7.96 | +16.60 | 10.04 | 34.60 | output pair of the BEC, minus |
| BEC pad 5V_SERVO | -5.42 | +16.60 | 12.58 | 34.60 | output pair of the BEC, plus |
| J_USB, USB-C receptacle | 6.50 | -14.35 | 24.50 | 3.65 | body 9.0 (along x) x 7.3, mouth flush with the right edge |
| J_RX, JST-SH 4-pin side entry (SM04B-SRSS-TB) | 15.85 | +5.00 | 33.85 | 23.00 | body 4.3 x 6.0, mouth flush with the front edge, plug enters from the front |
| J_GPS, JST-SH 6-pin side entry (SM06B-SRSS-TB) | 15.85 | -6.00 | 33.85 | 12.00 | body 4.3 x 8.0, mouth flush with the front edge |
| IMU 1, IMU 2 | within 8 mm of (0, 0) | | | | see section 6 |

Heights and clearances in the airframe:

* The board sits on four M3 x 8 mm nylon standoffs with silicone grommets: its underside is 9.0 mm above the
  carbon tray.  The ESC lies under the rear edge and its three motor leads come up to 0.25 mm below the underside
  there: **no parts on the underside within 3 mm of the rear edge**; elsewhere on the underside up to 2.5 mm.
* Top side: nothing of the airframe is closer than 10 mm above the board.  The model allows 3.2 mm (USB-C) and
  the servo plugs (14 x 7.6 x 2.6 mm, they lie aft of the rear edge over the ESC); keep other parts under 4 mm.
* The loom from the ESC comes up outside the right edge and lies on the ESC pads from outboard; the output pair of
  the BEC does the same on the left edge (pads `GND` and `5V_SERVO`).  Keep 2.5 mm beside both pad rows free of
  tall parts.
* Mass budget in the airframe: **9 g** populated.  A heavier board is balanced by sliding the battery aft on
  its pad (the board is in front of the centre of gravity).

Pin 1 conventions (so that the harness matches): servo headers - the pin nearest the centre line of the board
(y = 0) is the signal, the middle pin +5 V servo, the outer pin ground.  J_RX and J_GPS - pin 1 is the pin nearest
the centre line.

## 3. Supply

```
battery 3S --- XT60 --- ESC ---+--- motor
                               |
              battery pads of the ESC ---+--- input pair 2 x 26 AWG ---> Matek Micro BEC (6-30V IN, GND)
                               |                                              |
        ESC lead, third wire (26 AWG, 0.35 A)                 output pair 2 x 26 AWG (5V OUT, GND)
                               |                                              |
   pad VBAT ---+--- TVS, 22 uF/35 V --- buck 5 V / 2 A ---+--- 5V: J_RX, J_GPS, USB diode-OR
               |                                          +--- LDO 3.3 V / 0.5 A: MCU, flash
               |                                          +--- LDO 3.3 V low noise: IMU 1, IMU 2, baro
               +--- divider 10 k / 1 k --- ADC (battery voltage)
               +--- pad VBAT_OUT (spare)
                                          pads GND, 5V_SERVO <--- BEC --- 220 uF --- J_SERVO_L, J_SERVO_R
```

| Rail | Source | Load (estimate) | Design value |
|---|---|---|---|
| VBAT | ESC pad row | 0.35 A (the board only; the BEC has its own input pair from the ESC pads) | 6 - 17 V operating (2S - 4S), parts on this net rated 25 V or more, TVS SMAJ18A; 0.5 mm track is enough |
| 5V | buck from VBAT (suggested: Diodes AP63205, 3.8 - 32 V in, 2 A, fixed 5 V), or USB through a Schottky diode | MCU and sensors 0.13 A, receiver 0.10 A, GPS and compass 0.05 A, LEDs 0.02 A: 0.30 A | 2 A: more than six times the load |
| 3V3 | LDO 0.5 A (TLV75533 class) | MCU 0.10 A at 168 MHz, flash 0.025 A while writing | |
| 3V3_SENS | separate low-noise LDO (LP5907-3.3 class, 250 mA) behind a ferrite bead | two IMUs and the barometer: under 5 mA | keeps servo and radio noise out of the sensors |
| 5V_SERVO | **external** BEC (Matek MBEC6S, 1.5 A continuous, 2.5 A for 5 s) on the pads `GND` and `5V_SERVO` of the left row; NOT connected to 5V (solder jumper, open by default) | two HS-55: 0.3 A running, 1.6 A if both stall (stall current assumed 0.8 A each, not published) | track 2.5 A to both headers and its return to the `GND` pad of the left row, 220 uF low-ESR at the headers, voltage divider to an ADC pin so that the firmware sees a sagging servo supply |

No reverse-polarity protection on the board: the battery connector (XT60) is keyed, and the board is fed through
the ESC.

## 4. Parts

| Function | Suggested part | Package | Why |
|---|---|---|---|
| MCU | STM32F405RGT6 | LQFP-64, 10 x 10 mm | Cortex-M4F, 168 MHz, 1 MB flash, 192 KB RAM; three SPI, six UART, the timers needed; supported by Betaflight, INAV, ArduPilot (1 MB builds) and PX4-class code |
| IMU 1 | TDK ICM-42688-P | LGA-14, 2.5 x 3 mm | +-16 g, +-2000 deg/s, low noise, on-chip anti-alias filter |
| IMU 2 | Bosch BMI270 | LGA-14, 2.5 x 3 mm | different make and resonance: the two do not alias the same way |
| barometer | Infineon DPS310 (or its successor DPS368) | LGA-8, 2 x 2.5 mm | I2C, +-0.005 hPa resolution class |
| log flash | Winbond W25Q128JV | SOIC-8 or WSON-8 | 16 MB on SPI |
| crystal | 8 MHz, 3.2 x 2.5 mm | | the usual HSE of F405 targets |
| USB | USB-C 2.0 receptacle (16 pin), 5.1 k on CC1 and CC2, ESD array (USBLC6-2) | | device only |
| connectors | JST SM04B-SRSS-TB, SM06B-SRSS-TB; two 1 x 3 right-angle 2.54 mm headers | | as in section 2 |
| small parts | status LEDs (2), boot push button, buzzer driver pad | | |

Firmware headroom of the F405RG: a dedicated flapping-wing controller (two IMUs at 1 kHz, attitude filter and
control at 500 Hz, CRSF, GPS, logging) needs in the order of a quarter of the CPU, 300 KB of flash and 64 KB of
RAM - a factor of three or more is left in each.  ArduPilot runs on this chip as a "1 MB" build with some features
left out; if ArduPilot with everything is the goal, a 2 MB part (STM32H743 in LQFP-100) is the next step and still
fits on 36 x 36 mm, but it is a different pin map and not the minimal board described here.

## 5. Proposed pin map (STM32F405RG, LQFP-64)

| Net | Pin | Peripheral | Notes |
|---|---|---|---|
| IMU1 SCK / MISO / MOSI | PA5 / PA6 / PA7 | SPI1 | ICM-42688-P |
| IMU1 CS / INT | PA4 / PC4 | | |
| IMU2 SCK / MISO / MOSI | PB13 / PB14 / PB15 | SPI2 | BMI270, its own bus |
| IMU2 CS / INT | PB12 / PC5 | | |
| FLASH SCK / MISO / MOSI / CS | PC10 / PC11 / PC12 / PA15 | SPI3 | W25Q128 |
| BARO, GPS compass SCL / SDA | PB8 / PB9 | I2C1 | 2.2 k pull-ups to 3V3; SDA and SCL also on J_GPS pins 5, 6 |
| receiver TX / RX | PB6 / PB7 | USART1 | J_RX pins 4, 3 (CRSF, 420 kbaud) |
| GPS TX / RX | PA2 / PA3 | USART2 | J_GPS pins 3, 4 |
| spare UART (telemetry) | PB10 / PB11 | USART3 | test pads |
| spare UART (ESC telemetry in) | PA0 / PA1 | UART4 | test pads |
| ESC signal | PB0 | TIM3_CH3 | DShot capable; to the SIGNAL pad through 100 R |
| spare motor-type output | PB1 | TIM3_CH4 | pad |
| servo left / right | PC6 / PC7 | TIM8_CH1 / CH2 | own timer (50 Hz); through 100 R to the header signal pins |
| spare PWM / LED strip | PA8 | TIM1_CH1 | pad |
| battery voltage | PC0 | ADC1_IN10 | divider 10 k / 1 k (11 : 1) |
| current sensor input | PC1 | ADC1_IN11 | pad, for an external sensor |
| servo rail voltage | PC3 | ADC1_IN13 | divider 10 k / 10 k from 5V_SERVO |
| spare analogue | PC2 | ADC1_IN12 | pad |
| USB D- / D+ / VBUS sense | PA11 / PA12 / PA9 | OTG_FS | |
| LEDs, buzzer | PB5, PB4 / PB3 | GPIO | buzzer through an N-FET |
| SWDIO / SWCLK / NRST | PA13 / PA14 / NRST | | test pads with 3V3 and GND |
| BOOT0 | BOOT0 | | push button to 3V3, 10 k to ground |
| HSE | PH0 / PH1 | | 8 MHz crystal |

If an existing firmware target is to be reused unchanged (for example one of the F405 "wing" targets of INAV or
ArduPilot), take its pin map instead of this one before the layout starts: the mechanical part of this
specification does not depend on it.

Connector pins:

| Connector | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| J_SERVO_L / J_SERVO_R | signal | 5V_SERVO | GND | | | |
| J_RX (to the receiver) | 5V | GND | RX of the board (receiver TX) | TX of the board (receiver RX) | | |
| J_GPS | 5V | GND | TX of the board | RX of the board | SDA | SCL |

The order of the wires in bought GPS and receiver cables differs from maker to maker: check it against the
module in hand, the plugs are not keyed against a wrong order.

## 6. Layout rules that matter for this aircraft

1. **IMUs in the middle.**  Both inside the 16 mm circle round the board centre, at least 5 mm from a mounting hole
   keep-out, at least 10 mm from the buck inductor, not under or beside the USB connector; no tracks or vias under
   the packages, 100 nF and 2.2 uF at each.  Mark the axes on the silkscreen (+x to the nose).
2. The board sits several centimetres ahead of the centre of gravity of the aircraft: the firmware needs the
   lever arm of the IMUs (their position in the board frame goes into the documentation of the finished board;
   the board centre is at x = 128 mm, z = -8.2 mm of the layout frame of `cad/bird3_airframe.FCStd`).
3. **Barometer** on the top side, away from the buck converter and the MCU (heat), with a 6 x 6 mm keep-out for
   an open-cell foam block.  The wings pump the air at the flapping frequency: the height estimate needs a filter
   below that frequency or a notch on it.
4. Solid ground plane on layer 2 under the whole board; four layers (signal - ground - power - signal), 1.6 mm.
5. The servo current comes in on the left pad row (`5V_SERVO`, `GND`) and leaves through the two headers on the
   rear edge: keep that loop along the rear left of the board, track and return side by side, away from the IMUs.
   (No VBAT track across the board any more: the BEC is fed from the ESC pads.)
6. Buck converter and its inductor in the rear right quarter (near the VBAT pad), sensors' LDO next to the sensors.
7. USB-C mouth flush with the right edge; the connector is reached from the right side of the aircraft, between
   the tray and the wing root.

## 7. Open points

* Pin order of the GPS and receiver cables (section 5); stall current of the HS-55 (assumed 0.8 A).
* The third wire of the ESC lead feeds the board only (0.35 A); the servos draw from the battery through the BEC
  without passing the board.  No current sensor on the minimal board, the consumed charge is not measured.
* The positions in section 2 are those of the generic board in the CAD model.  If a connector has to move, change
  `tools/freecad/avionics.py` and `tools/fc_board_drawing.py` together and rebuild the harness
  (`tools/freecad/build_frame_kit.py`, `tools/freecad/build_wiring.py`): the wire lengths in `docs/wiring.md`
  follow from them.
