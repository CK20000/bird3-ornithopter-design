# Bird3 A3 v4 • locked bench source only

**HOLD.** No physical commissioning, flashing or connected propulsion. The image still drives PWM at minimum and centred outputs. Treat every signal as live; remove motor energy physically and unload the linkages. Never infer a safe state from a disconnected USB cable or a stationary crank.

Use this tree only. The historical simulator-bundled build deliberately refuses compilation. The source targets the layout-B4 board, schematic 0.1 and the current 421.627 g A3 simulation candidate. Its approved-profile gate returns false; a readable fallback and a matching checksum are not flight approval. The console distinguishes recovery from approval. The first motor request is a launch proxy, not an independent separation detector. Before that request the stabilized integrators do not accumulate. Groundspeed trim is disabled. Overspeed from vibration is advisory, never a safety tachometer.

| Snapshot | SHA-256 |
|---|---|
| [Airframe](airframe_reference.json) | `d1893f566d2b461b5f1301b47e22a584be07c65f3cc5d0bdfc970105aaa00106` |
| [Active B4](../bird3-fc-pcb/bird3_fc-routed.kicad_pcb) | `e9ba5e1cc65daf671836ee08adf0c5a164c667fe2414e891829bfd41b127e29e` |
| [Locked binary](build/A3-v4-e9ba5e1c-d1893f56-locked.bin) | `5648fc6dcb6a4f58b741c1b58893f25bb9b1a48e681a239aa282c7b0e3d4234d` |
| [SIL record](build/A3-v4-SIL.csv) | `c4841bdda478633805ed28a224cd462f408a9756decda5a24f3b703b3ee640e3` |

Run `python -B build.py pcb` and `python -B build.py test --trace` in this folder for host checks. The explicit `board` target checks PCB, model and host tests before building. No programming or provisioning is part of this workflow. Individual files in this folder are not a portable release without their sibling projects. See [verification](../verification/acceptance.md) and [gates](../HOLD.md).

The previous controller documentation below is kept as a record only. Its tuning, commands, release permissions, binaries, pinout descriptions, nominal thresholds and claims cannot override the v4 sources or the hold.

---

# bird3 | STM32F405 flight controller

**Prototype firmware. No physical board, actuators or aircraft have been tested.** The supplied image is for bench inspection: it cannot enter `ARMED`. It still sends minimum ESC pulses and servo center pulses. Disconnect the motor and unload the linkages before powering hardware.

**Target:** bird3 concept A, iteration 5, 421.046 g with no camera, 3S pack at the 92.2 mm setting. Schematic 0.1 and PCB layout B (`bird3_fc-0.1-B`); aircraft wiring specification 0.2. The original 364 g tune is superseded.

The default tests load `<simulator repo>\airframes\bird3\airframe.json`. This release was derived from SHA-256 `f01ab743587dc5ff97c470aab471a4210906184223085924a6c454f187cb10c9`. The firmware reference is a byte-for-byte snapshot of that same file, not a fallback selected by the build. Model checks compare the mass, trim, drive, servo limits and CG against the compiled parameters before any simulated flight.

**Upgrade:** settings saved with the previous 364 g tune are not loaded. Record any measured calibration values before updating. Verify the new defaults with the motor disconnected, re-enter only applicable measured values, save and restart. The supplied bench image stays arming-locked even after that procedure.

## Deliverables and build

- Bench binary: `firmware\build\A3-v4-e9ba5e1c-d1893f56-locked.bin`, linked at `0x08000000`. No resident bootloader offset. SHA-256: `5648fc6dcb6a4f58b741c1b58893f25bb9b1a48e681a239aa282c7b0e3d4234d`. `status` on its console answers `board=bird3_fc-0.1-B`.
- Debug image with symbols: `firmware\build\A3-v4-e9ba5e1c-d1893f56-locked.elf`.

Python 3.9+ with the standard library. Native tests need GCC/G++ with C11 and C++17; board builds need Arm GNU Toolchain with newlib-nano. From PowerShell:

```powershell
Set-Location 'firmware'
$builder = 'firmware\build.py'
py -3 -B $builder pcb
py -3 -B $builder test --trace
py -3 -B $builder board
```

`all --trace` runs the PCB comparison, full tests and cross-build in order. `test` compiles the simulator from source unless `--sim-lib` is explicitly selected. `-v` prints half-second traces. The optional `--airframe` override is for replay, not required for this aircraft. `--trace` publishes the five 50 Hz flight traces only after the suite passes. For a non-PATH Arm compiler use `--arm-bin DIR`; Windows users can explicitly request the checksum-verified portable compiler via `--fetch-gcc`. No build step flashes a board. `pcb --kicad-cli PATH` also exports the netlist from a private copy of the schematic.

A separate, explicit `--commissioned` build enables the **possibility** of RC arming. It is not a certification or a calibration routine and is not needed for USB setup. Both builds were cross-linked and their IRQ vectors checked; only the locked images are supplied. On target, use SW1 (BOOT0) with the F405 system-memory USB DFU, or the SWD pads. The application USB interface is CDC, **not** a DFU bootloader.

### Source map

| Path | Responsibility |
| --- | --- |
| `firmware\board.h` | **The board**: name and revisions, MCU pin table with KiCad nets, dividers, straps, polarities, IMU places and axes. The only place a pin or an IMU place is named |
| `firmware\pcb_check.py` | Reads the KiCad schematic, netlist and layout and compares `board.h` with them |
| `firmware\pcb_reference.json` | SHA-256 of the three KiCad files of the last accepted comparison |
| `firmware\airframe_reference.json` | Snapshot of the 421.046 g model used for this tune |
| `firmware\docs\tuning-421g.csv` | Candidate parameters and outcomes from the tuning study |
| `firmware\build\A3-v4-SIL.csv` | Final host simulation traces, sampled at 50 Hz |
| `firmware\docs\bird3-421g-flights.png` | Response plots from those traces |
| `firmware\docs\imu_axes.py` | Draws `firmware\docs\imu_axes.png` from the KiCad board file and `board.h` (needs matplotlib) |
| `firmware\build.py` | Board comparison, native tests, dependency integrity, board build, vector and size checks |
| `firmware\bird3.h` | Common flight state, limits, parameter schema, input/output interfaces |
| `firmware\control.c` | Calibration, attitude, lever compensation, filtering, modes, safety, mixer |
| `firmware\wire.c` | CRSF, GPS framing, DPS310 coefficients and conversion |
| `firmware\platform.h` | Hardware boundary and persistent log format |
| `firmware\board.c` | Startup, interrupt vectors, clocks, pins from the table, PWM, UARTs, I2C, SPI, ADC, data-ready counters, watchdogs |
| `firmware\sensors.c` | Both IMUs, pressure sensor and optional compass |
| `firmware\storage.c` | Settings journal and append-only logging |
| `firmware\main.c` | Scheduler, VBUS lock, USB descriptors and console |
| `firmware\tusb_config.h` | TinyUSB device configuration |
| `firmware\stm32f405.ld` | 1 MiB flash, 128 KiB contiguous SRAM, 16 KiB minimum stack/library headroom; CCM unused |
| `firmware\board_model.c` | Runs `board.c` on a PC and compares the pin states it leaves with a list written from the netlist |
| `firmware\model_core_cm4.h` | Stand-in for the CMSIS core header in that PC run |
| `firmware\tests.cpp` | Protocol, safety, bus emulation, storage, mounting and closed-loop simulation checks |
| `firmware\vendor.zip` | Offline dependency subset, source URLs/hashes, upstream licenses and notices |

## Agreement with the board

The PCB checker reads `pcb\bird3_fc.kicad_sch`, `pcb\bird3_fc.net` and `pcb\bird3_fc.kicad_pcb`. All 22 offline checks passed on the files recorded in the firmware reference. The board has 107 parts, 94 nets and 336 numbered pad assignments. The previous independent KiCad export agreed with this same schematic and netlist. The latest board marking and title both identify layout B. No PCB or simulator file was edited by the retune.

The comparison includes the 51 MCU port pins, alternate functions, straps, connectors, dividers and IMU placement. U2 and U3 remain on the component side at 0°; the different chip axis conventions are accounted for separately. Recheck after a hardware revision.

Board-specific behavior relative to the initial pre-layout firmware:

| Board fact (KiCad) | Before | Now |
| --- | --- | --- |
| D5 red on PB5, D6 green on PB4, cathodes at the MCU, anodes through 1 k to +3V3 | PB5 "status", PB4 "fault", lit on a high pin | Red = PB5, green = PB4, lit on a **low** pin, off after reset |
| U4 DPS310: SDO at ground, CSB at the sensor supply | 0x77 tried first, then 0x76 | 0x76 only; 0x77 is never addressed (the GPS lead shares the bus) |
| VBUS reaches PA9 through R9 1 k / R10 2.2 k (3.0–3.6 V) | OTG core's VBUS comparator on PA9 | Comparator off (`NOVBUSSENS`); PA9 read as an input, 20 ms of agreement before a change counts |
| U3 BMI270 at 0°: its X axis points to the aircraft's left, Y aft (pin 1 is at the chip's +X/+Y corner) | taken as aligned with the board | `imu2_quarters` = 1 by default |
| U2 ICM-42688-P at 0°: its axes are the board's (pin 1 at the chip's −X/+Y corner) | aligned | `imu1_quarters` = 0 (unchanged) |
| U2 at (−4.65, +3.50) mm, U3 at (+2.85, −1.60) mm from the board center, component side (layout B; layout A: (−4.20, +3.50) and (+3.60, −2.60) mm) | both at the center, whole millimetres | Places in micrometres (`imuN_x_um`, `_y_um`, `_z_um`), each IMU with its own lever arm; saved settings are tied to these places |
| IMU interrupt nets: sensor pin to MCU pin, no resistor | floating inputs; ICM line open drain | Both INT1 outputs push-pull, active high, data ready; PC4/PC5 pulled down; edges counted (`drdy_hz`) |
| U2 pin 9 (INT2/FSYNC/CLKIN) and pin 7 soldered to ground | pin 9 left as INT2 | Pin 9 switched to the FSYNC input; INT2 bits kept open drain |
| PC8, PC9, PC13–15, PA10, PD2 open; UART3/4, MOTOR2, LED_STRIP, CURR_SENSE, ADC_SPARE pads; BOOT1 | floating inputs | Analog mode |
| ESC (PB0) and servo (PC6, PC7) lines through 100 Ω | servo lines floating until PWM starts | All three low from the reset code on, then handed to TIM3/TIM8 |
| Unchanged and confirmed | | SPI1/2/3, I2C1, USART1/2, TIM3 CH3, TIM8 CH1/2, ADC IN10/IN13, 11:1 and 2:1 dividers, 8 MHz crystal, buzzer on PB3 (active high), W25Q128, SWD on PA13/PA14 |

The sensing axes were taken from the data sheets themselves (TDK DS-000347 rev 1.2 figure 15; Bosch BST-BMI270-DS000-08 section 8.2, figure and orientation table), not from a summary: the small figure beside the ICM pin-out carries its labels at the far ends of the axes and reads as a left-handed set. **They are still only drawings: check them on the first board** (below).

![IMU places and sensing axes on bird3_fc 0.1, layout B](docs/imu_axes.png)

The figure is drawn by `firmware\docs\imu_axes.py` from the board file and `board.h`, and only when the two agree.

The KiCad files cannot show whether the fitted parts, their markings and the soldering match, nor the INT, VBUS and LED behaviour of real silicon.

The two LEDs have the silkscreen letters S (D5, red) and T (D6, green); the board does not say what they stand for. Meaning here, by color: **green** blinks slowly while not ready, fast when ready to arm, steady when armed; **red** is on while locked (always, on the bench image), on a sensor, supply, radio or storage fault, and in an alarm. The buzzer pads (TP14 +5 V, TP15 switched) get 0.1 s pulses twice a second in an alarm: an active (self-oscillating) 5 V buzzer is assumed.

## Aircraft-specific design

**Axes:** forward, left, up. Body X rotation positive is right wing down. Nose up is negative Y rotation. Yaw is gyro-relative, positive left internally; this is not a navigation controller. No yaw actuator, autonomous launch, route following, return-to-home or terrain estimation.

- Both IMUs are polled for fresh data each 1 ms (their data-ready lines are only counted, see below). The ICM runs at 1 kHz. The BMI270 has no 1 kHz ODR; it runs at 1.6 kHz and the latest complete pair is read. Gyros use the 2000 deg/s range and accelerometers 16 g. The firmware checks identity, initialization, data-ready, saturation, age and disagreement. Both units are required for calibration and arming. In flight one missing data stream permits operation on the other; persistent disagreement cannot be voted out with only two sensors.
- The normalized attitude quaternion and the controller run at 500 Hz. The estimator rejects launch and stroke disturbances, uses approximate coordinated-turn compensation at 9.5 m/s, and tunes its gyro notch with a vibration estimate. Two 0.10 s pressure stages and a 0.15 s climb filter operate below the wingbeat band. Height is relative, not terrain clearance.

### 421 g derivation

| Quantity | Source and use |
| --- | --- |
| Design condition | 9.5 m/s, 5.925 Hz, pitch +0.035929697 rad (+2.05862°), elevator −0.011519173 rad (−0.66°). The nearest running throttle is CRSF channel 3 value 713, not a pulse width. |
| Drive | Hacker A10-9L, 20.1167:1 reduction, motor constant 0.005617 V s/rad, 0.21 Ω winding, 0.72 A no-load current, 7.5 A **simulator** limit. The plant retains the 0.85 efficiency, rotor inertia of 7 × 10⁻⁷ kg m², linkage and battery. |
| Slew | Flap demand changes at 6 Hz/s. Each elevon is independently limited to 4.1 rad/s (0.0082 rad per controller tick), ±0.52 rad and 50 Hz PWM. The plant includes the 0.165 N m servo limit. Motor PWM is 250 Hz. |
| Mixer | Positive trailing edge up. Left is pitch minus roll; right is pitch plus roll. The physical servo reversals still require a linkage check. |

Each link COM is transformed into the root frame at zero joint angles before summing its moment. \(r_{CG}=\sum_i m_i (t_i+R_i c_i)/\sum_i m_i\), with mass 421.046 g. The simulator origin is 23 mm right of the centerline.

| Body-frame geometry (mm) | X | Y | Z |
| --- | ---: | ---: | ---: |
| Aircraft CG | 57.510583 | 22.875014 | 8.111047 |
| Board mid-plane center | 128 | 23 | −8.2 |
| CG to board | 70.489417 | 0.124986 | −16.311047 |
| CG to U2 | 65.839417 | 3.624986 | −15.061047 |
| CG to U3 | 73.339417 | −1.475014 | −15.111047 |

The board offsets are added to the CG-to-board vector, with estimated chip heights of 1.25 and 1.20 mm above the mid-plane. The measured specific force is corrected with \(a_{CG}=a_{IMU}-\alpha\times r-\omega\times(\omega\times r)\). This is the nominal fixed CG, not a measured in-flight value. Recheck the CG after changing the battery station or payload.

### Motor feed-forward and tune

For a running command \(f\) in Hz, the motor back-EMF factor is \(k_f=2\pi K_e G=0.709972\ \mathrm{V/Hz}\). A first estimate from the model's 14.93 W nominal drive power, \(V^2-k_f f V-RP=0\), gives 4.853 V at trim. Subtracting back-EMF and no-load losses leaves about 0.495 V of additional loss. The open-loop command uses

\[
D(f)=\min\left(R I_{\mathrm{lim}},\ R I_0\min(f/4,1)+0.495(f/5.925)^2\right),\qquad
V_{cmd}=\min(k_f f+D(f),\ 10 k_f).
\]

`load_mv` is the **additional** drop at trim (495 mV). The pulse represents the ratio of commanded volts to measured pack voltage, subject to `esc_max_us`. Idle and trips bypass the ramp. The predicted trim voltage is 4.853 V, about 1437 µs at 11.1 V. The pilot frequency range is 4–10.5 Hz, but the conservative 7.100 V model ceiling can saturate before reaching the largest requested rate. The previous fast-beat trip is retained. **No tachometer or onboard current sensor is fitted.** The voltage cap and drop model cannot impose real current or shaft speed limits; measure both on a guarded fixture.

The 92 tuning runs compared load, hold bias, flight-path feedback, loop gains, mirrored steps and pack charge. Four candidate left turns missed the minimum bank response and were rejected. The 495 mV candidate gave 5.929 Hz in the stabilized cruise sweep. Removing the earlier 0.013 rad hold-only pitch offset corrected the speed shortfall. The chosen setting (`p100`, trial 89 in the sweep) passed left and right step tests without a command lead and used less roll P than `p115`.

| Loop | Effective P / I / D at the new defaults | Other settings |
| --- | --- | --- |
| Pitch | 0.88 / 0.88 / 0.066 | `pitch_pct` 110, derivative on measured rate |
| Roll | 1.35 / 0.1755 / 0.135 | `roll_pct` 135, differential bound ±0.17 rad |
| Height | 1.20 / 0.12 / 1.60 | `height_pct` 80, climb feed-forward 2.7 Hz per m/s |

Hold shares the path correction with pitch: \(0.095(v_{z,ref}-v_z)+0.050(h_{ref}-h)\), bounded with any optional speed correction to ±0.070 rad, filtered at 0.22 s. There is no pitot sensor. GPS speed assistance remains off by default. In the tuning CSV, base gains are multiplied by the percentage columns, `roll_sign` gives the direction, and `z_rms_m` during a climb includes the intended climb, not just tracking error.

## Board connections (bird3_fc 0.1, layout B)

Board frame: origin at the board center, +x to the nose, +y to the aircraft's left, component side up (silkscreen arrows +X, +Y). Connector pins count outwards from the center line.

| Function | Wiring on the board |
| --- | --- |
| STM32F405RGT6 (U1) | 8 MHz crystal Y1, 168 MHz core, 48 MHz USB. TIM2 microseconds, TIM6 1 kHz scheduler. SWD on PA13/PA14 (pads D, C, V, G, R = SWDIO, SWCLK, 3V3, GND, NRST); PB3, PB4 and PA15 are taken from JTAG. BOOT0 on SW1, BOOT1 low. |
| ICM-42688-P (U2, silkscreen 1) | SPI1 PA5/PA6/PA7, CS PA4, INT1 → PC4, mode 0. |
| BMI270 (U3, silkscreen 2) | SPI2 PB13/PB14/PB15, CS PB12, INT1 → PC5, mode 0. Bosch's complete 8192-byte initialization data is built in. INT2, OCSB, OSDO, ASDx, ASCx are open and stay off. |
| DPS310 (U4) | I2C1 PB8 (SCL) / PB9 (SDA), 2.2 k to +3V3, address 0x76. Pressure 32 Hz at 4x, temperature 8 Hz at 2x. Use the foam of the specification. |
| J7 GPS, pins 1–6 | +5 V, GND, board TX (PA2), board RX (PA3), SDA, SCL. **Pin 1 is JST contact 6**; check the lead before plugging. 38400/9600/115200/57600 baud detection, UBX NAV-PVT or checksummed RMC/GGA. Only enable `qmc5883l` for that compass at 0x0D; its raw readings are logged, not fused. |
| J6 receiver, pins 1–4 | +5 V, GND, board RX (PB7), board TX (PB6). Non-inverted CRSF 420000 8N1; battery, attitude, GPS or vario and mode go back. No current sensor: those fields are zero. |
| J3 ESC pads (right edge), rear to nose | battery in, GND, ESC signal from PB0 (TIM3 CH3) through 100 Ω: 250 Hz PWM, not DShot. |
| J1 / J2 servo headers (rear) | signal (PC6 left, PC7 right; TIM8 CH1/CH2, 50 Hz, 100 Ω), servo 5 V, GND. |
| J4 BEC pads (left edge), rear to nose | battery pad (a spare since specification 0.2: the BEC takes its input at the ESC), GND, servo 5 V in. JP1 stays open with a BEC fitted. |
| Supply monitors | PC0 = battery through 10 k / 1 k (11:1), PC3 = servo rail through 10 k / 10 k (2:1), VDDA 3.3 V as reference. |
| Log flash (U5) | W25Q128JV on SPI3 PC10/PC11/PC12, CS PA15. |
| USB-C (J5) | PA11/PA12, device only; VBUS level on PA9. USB alone powers the MCU, sensors, receiver and GPS, not the servo rail. TinyUSB example VID/PID: for isolated lab use only. |
| LEDs, buzzer | D5 red PB5, D6 green PB4 (lit low), buzzer gate PB3 (high = on). |
| Pads without a function here | TP1–TP8: UART3, UART4, PB1, PA8, PC1, PC2. Left in analog mode. |

## RC mapping, arming and fault response

Use standard CRSF channels with nominal low/center/high 172/992/1811. Configure receiver failsafe to **stop sending valid commands**, not hold stale values. Verify transmitter signs and switch endpoints using `status` before mechanical tests.

| Channel | Meaning |
| --- | --- |
| 1 | Roll, high commands right wing down |
| 2 | Pitch, high commands nose up; in hold, high commands climb up to 0.8 m/s |
| 3 | Throttle; values through 250 force motor off in any mode |
| 4 | Unused (no rudder) |
| 5 | Low disarms. Deliberate low-to-high transition required for arming. |
| 6 | Below 600 direct manual mix, 600–1399 attitude stabilization, 1400+ height hold |

On a commissioned build, arming still requires a verified saved configuration loaded at startup, no USB since reset, both calibrated agreeing IMUs, timely RC data, healthy timing and acceptable supply rails. Start stationary and upright; calibration requires 1.5 s of sufficiently still samples. Maintain low arm and throttle below 230, mode outside height hold, for 0.5 s after calibration. The controller checks rate and tilt before accepting an arm transition. The supplied bench image bypasses none of these checks and additionally prohibits arming at compile time.

Select hold only once pressure has settled and the running command has reached at least 4 Hz. It captures current filtered height. With a centered pitch stick it holds; after climb/descent it captures with a 0.5 s lead. A pressure gap over 180 ms, invalid entry or idle throttle blocks hold and selects stabilized throttle control. The pilot must exit and reselect hold. **Throttle position matters on fallback.** There is no barometric ground cutoff because the launch datum is not a ground range measurement.

- A missing valid RC frame for 100 ms, zero link quality or stale link statistics after detection, both IMUs lost, persistent disagreement, confirmed fast beat, USB attach, severe voltage fault, invalid math or missed tick cuts the motor command and centers the surfaces. Link recovery alone cannot re-arm. One IMU stale for 4 ms flags degraded operation. IMU disagreement uses a persistence counter with a 40 ms trip threshold.
- Prearm: battery 10.5–12.9 V and servo rail 4.75–5.4 V. Running: below 10.5 V warns; below 9.9 V for 200 ms or below 9.0 V immediately trips. Servo rail below 4.55 V for 30 ms or below 4.0 V immediately trips. Readings over 12.9 V or 5.6 V respectively also trip. These are provisional thresholds for bird3's 3S system, not a general 2S/4S target.
- TIM6 forces the ESC pin low if the foreground fails to check in for more than four ticks. A separate IWDG resets a stalled system (nominally 125 ms). Verify actual timing and response on the board; vector checks do not exercise the electronics.

## USB console and records

With motor disconnected, open the CDC serial device with DTR asserted. Send ASCII commands terminated by CR or LF. Connecting VBUS latches the arming interlock until reset without USB. No console command can arm or set motor power.

| Command | Result |
| --- | --- |
| `status` | Build lock, sensor mask, state, faults, six raw channels, voltages, attitude, GPS, log usage, peak loop time, board name, data-ready edges per second of both IMUs |
| `imu` | Each sensor in board axes: age, acceleration in mg, rate and bias in mrad/s |
| `config` | Staged parameter values and integer ranges |
| `set KEY INTEGER` | Stage a bounded change, e.g. `set imu2_quarters 1`. Use only measured values. |
| `defaults` | Stage defaults; does not write flash |
| `save` | Update the inactive settings slot; wait for `OK verified`, then restart to load. `loaded` refers to the last boot. |
| `dump` / `stop` | Stream CSV with units and per-record CRC validation, or interrupt the download |
| `erase LOGS` | Destructive, logs only. Back up first and keep power on until completion. |

`imu1/2_quarters` are quarter turns about +z from chip axes to board axes; the defaults are those of this layout. `imuN_x_um`, `_y_um`, `_z_um` are the place of each IMU from the board center in micrometres (z from the mid-plane of the board). The lever arm to the center of gravity assumes the nominal CG: it shifts when the battery is moved. Servo spans are one-sided pulse travel at maximum aerodynamic deflection. Opposite pulse signs are an assumption. Tune voltage scale factors against measured rails; check that the maximum ESC pulse is conservative before any powered test. Saved settings hold the IMU places, so they are tied to the board layout: the schema word of a settings slot is made of the list version and of the IMU places and turns of `board.h`. Settings from the prior aircraft tune or a different layout are not loaded. The defaults apply and `loaded` stays 0 until a verified save and restart. The bench build remains locked.

Sensor mask bits 0–3: ICM, BMI, DPS, optional compass. State 0/1/2/3: calibrating/disarmed/armed/failsafe. Mode 0/1/2: manual/stabilized/hold. Flags by bit 0 through 12: RC, both IMUs lost, disagreement, battery, BEC, timing, lock, one IMU lost, missing height, low battery, no GPS fix, math, fast wingbeat. The `trip` field retains the fault snapshot. A missing fix is informational. `drdy_hz` should read about 1000 and 1600 (the sensors' own clocks); `drdy_ok=0` means a line chattered and was masked. Flight does not depend on these lines.

Two 4 KiB sectors store independently verified configurations. The rest holds 262,016 records of 64 bytes (about 43.7 minutes at 100 Hz). Records append while armed, with a final disarm/fault sample when possible. No in-flight erase or wraparound. A full device stops logging; a torn slot is skipped. Power loss can lose the last record. CSV positions can reveal flight locations.

## Verification on this PC

Arm GNU Toolchain 13.3.Rel1: locked image 59,364 bytes of flash and 5,136 bytes of static RAM, excluding stack and dynamic allocations. Initial stack, all 97 handler addresses and critical vector bindings passed; both the bench and commissioned variants linked. Only the locked image is retained.

The default `all --trace` run used the completed 421.046 g airframe and the unmodified native multibody simulator compiled from source. It used the actual firmware C modules: 1 ms sampling, 2 ms control and zero-order holds at the real PWM frame rates. The simulator's own attitude and ideal tachometer loops are disabled. Only the simulated plant uses the instantaneous terminal voltage; the controller sees a delayed 12-bit ADC sample. The harness checks the applied voltage and simulated current at each step. Inputs include acceleration and biased gyro signals in each IMU's axes, 32 Hz pressure with wingbeat ripple, and packed CRSF frames. No true attitude or airspeed is fed to the controller. The model starts at 2 m with its 1 s launch assist.

| Case | Mean horizontal speed (m/s) | Mean flap (Hz) | Drive power (W) | Final height (m) | Peak bank (°) | Result |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 30 s hold | 9.513 | 5.90 | 14.721 | 2.289 | 1.21 | 0.025 m RMS offset |
| 14 s right turn, climb and failover | 9.634 | 6.13 | 15.713 | 2.689 | +5.96 | +0.416 m climb |
| 15 s stabilization, no barometer | 9.519 | 5.93 | 14.747 | 2.349 | 1.21 | No hold entered |
| 14 s left turn, climb and failover | 9.643 | 6.13 | 15.709 | 2.683 | −4.05 | +0.410 m climb |
| 60 s hold, 50% initial pack | 9.520 | 5.92 | 14.802 | 2.291 | 1.21 | 0.018 m RMS offset |

Means and hold RMS are computed from 5 s to the end at the 1 ms physics rate; the reference is true height at capture (2.273 m at 2.5 s). The baseline hold with the new model but the former feedback settings gave 9.088 m/s and 0.070 m RMS. The tuned 30 s hold had a peak offset of 0.051 m and 3.490 A RMS modeled winding current. The largest modeled sample across all five flights was 6.94 A. The left case used 45% initial charge, and both additional cases applied a 1.2 rad pressure-ripple phase shift. The other cases used the model's 95% initial charge. Both bank commands lasted 1.3 s; peak response did not reach the full ±8.16° command. Both turns lost the ICM from 6.2 to 6.7 s and stayed armed on the BMI270. The largest roll or pitch estimation error was 0.49°.

![421 g bird3 flight tests](docs/bird3-421g-flights.png)

`--trace` produces 6,650 samples over 133 simulated seconds. CSV power/current are subsampled instantaneous values, not cycle averages. The tests also cover the 49 pin states, sensor and communication protocols, calibration, pressure loss, supply faults, stale radio, overspeed, servo/motor slew separation, voltage compensation, old settings rejection, NOR recovery and lever-arm compensation. These checks do **not** establish hardware timing, real ESC mapping, a safe operating envelope or physical flight readiness.

### Before a hardware trial

1. With propulsion disconnected and a current-limited supply: rails, HSE and USB enumeration, DFU with SW1, `status` showing `board=bird3_fc-0.1-B` on a board of layout B (compare the IMU places with the figure above) and `sensors=07` (0f with the compass), the receiver and GPS leads against the pin order above, `drdy_hz` near 1000 and 1600, the barometer answering (bit 2 of the mask), both LEDs and the buzzer as described, PA9 reading the cable (the console answers with USB in; a commissioned build started from the battery alone must not carry the lock flag, bit 6).
2. **Axes of both IMUs**, with `imu`: level and component side up reads about (0, 0, +1000) mg on both lines; nose up +x, nose down −x; right wing down +y, left wing down −y; upside down −z. Turning the nose up gives a negative y rate, rolling right a positive x rate, turning the nose left a positive z rate. Both lines must agree in every position. A wrong quarter turn is refused by the firmware only on a tilted start: do this test, do not rely on that.
3. Calibration, filtered pressure behavior under foam, supply readings against a meter (then `vbat_permille`, `bec_permille`), loss/restore behavior, configuration retention, log integrity, timing and watchdog action. Inspect pulse levels and frame periods with a scope; the ESC and servo lines must be low from power-up until the pulses start. Independently verify minimum-throttle interpretation.
4. With the drive physically isolated, check both elevon senses and travel against the mechanism, no binding, correct stabilizing response, servo supply sag, and radio failsafe. Establish a measured PWM/voltage/load-to-crank-speed envelope on a guarded test fixture with independent speed measurement and power isolation. Do not assume the simulator's linear ESC model or the vibration detector limits real RPM.
5. Validate current, temperatures, vibration rejection, link range, CG (and the lever arm that follows from it), launch and recovery under controlled conditions before considering free flight. A successful compilation, comparison or simulation does not complete commissioning.

## Dependencies and provenance

The offline source archive contains the required subset of [Arm CMSIS 5.9.0](https://github.com/ARM-software/CMSIS_5/tree/5.9.0), [ST cmsis-device-f4 v2.6.10](https://github.com/STMicroelectronics/cmsis-device-f4/tree/v2.6.10), [TinyUSB 0.18.0](https://github.com/hathach/tinyusb/tree/0.18.0) and [Bosch BMI270 SensorAPI v2.86.1](https://github.com/boschsensortec/BMI270_SensorAPI/tree/v2.86.1) configuration bytes, with upstream licenses. Retain those notices, including the Bosch BSD-3-Clause notice, with redistribution. Protocol reference: [TBS CRSF specification](https://github.com/tbs-fpv/tbs-crsf-spec). Original firmware code is Apache-2.0. Simulator code is linked into host tests only, not the STM32 image.
