# MCU STM32F405RGT6 (LQFP-64): supply pins with their capacitors, VDDA filter, VCAP capacitors, and every
# signal of the pin map of the specification (section 5) as a named net.  Grid units of 2.54 mm.
note("MCU STM32F405RGT6: pin map of the specification, section 5", 80, 31, size=2.0)

place("MCU_ST_STM32F4", "STM32F405RGTx", "U1", 104, 62, value="STM32F405RGT6", footprint="Package_QFP:LQFP-64_10x10mm_P0.5mm",
      ref=(-16.4, -47.2), val=(14.0, 47.3))

# 3V3 on VBAT and the four VDD pins, one 100 nF for each of the five pins and 4.7 uF bulk
for x in (102, 103, 104, 105, 106):
    wire((x, 43), (x, 42))
wire((102, 42), (103, 42), (104, 42), (105, 42), (106, 42))
junction((103, 42), (104, 42), (105, 42))
wire((104, 42), (104, 36))
wire((80, 36), (84, 36), (88, 36), (92, 36), (96, 36), (100, 36), (104, 36), (107, 36))
junction((84, 36), (88, 36), (92, 36), (96, 36), (100, 36), (104, 36))
supply("+3V3", 104, 36)
for index, (x, reference, value) in enumerate(((80, "C18", "4u7"), (84, "C13", "100n"), (88, "C14", "100n"),
                                              (92, "C15", "100n"), (96, "C16", "100n"), (100, "C17", "100n"))):
    between("Device", "C", reference, (x, 36), (x, 39), value=value,
            footprint="Capacitor_SMD:C_0603_1608Metric" if value == "4u7" else C0402)
wire((80, 39), (84, 39), (88, 39), (92, 39), (96, 39), (100, 39))
junction((84, 39), (88, 39), (92, 39), (96, 39))
supply("GND", 80, 39)

# VDDA through 4.7 ohm with 1 uF and 100 nF (a resistor, not a bead: no resonance with the capacitors)
between("Device", "R", "R18", (107, 39), (107, 36), value="4R7", footprint=R0402)
wire((107, 43), (107, 40), (107, 39))
wire((107, 40), (114, 40), (118, 40), (122, 40), (124, 40))
junction((107, 40), (114, 40), (118, 40), (122, 40))
between("Device", "C", "C19", (114, 40), (114, 43), value="1u", footprint=C0402)
supply("GND", 114, 43)
between("Device", "C", "C20", (118, 40), (118, 43), value="100n", footprint=C0402)
supply("GND", 118, 43)
supply("VDDA", 122, 40)
supply("PWR_FLAG", 124, 40)

# ground pins and the two regulator capacitors
wire((104, 81), (104, 82), (105, 82), (105, 81))
supply("GND", 104, 82)
wire((96, 72), (86, 72))
between("Device", "C", "C21", (86, 72), (86, 75), value="2u2", footprint=C0402)
supply("GND", 86, 75)
wire((96, 73), (92, 73))
between("Device", "C", "C22", (92, 73), (92, 76), value="2u2", footprint=C0402)
supply("GND", 92, 76)

# signals: pin number, net
MCU_NETS = {7: "NRST", 60: "BOOT0", 5: "HSE_IN", 6: "HSE_OUT", 8: "VBAT_SENSE", 9: "CURR_SENSE", 10: "ADC_SPARE",
            11: "SERVO_SENSE", 24: "IMU1_INT", 25: "IMU2_INT", 37: "SERVO_L_PWM", 38: "SERVO_R_PWM", 51: "FLASH_SCK",
            52: "FLASH_MISO", 53: "FLASH_MOSI", 14: "UART4_TX", 15: "UART4_RX", 16: "GPS_TX", 17: "GPS_RX",
            20: "IMU1_CS", 21: "IMU1_SCK", 22: "IMU1_MISO", 23: "IMU1_MOSI", 41: "LED_STRIP", 42: "VBUS_SENSE",
            44: "USB_DM", 45: "USB_DP", 46: "SWDIO", 49: "SWCLK", 50: "FLASH_CS", 27: "MOTOR2", 28: "BOOT1",
            55: "BUZZER", 56: "LED2", 57: "LED1", 58: "CRSF_TX", 59: "CRSF_RX", 61: "I2C1_SCL", 62: "I2C1_SDA",
            29: "UART3_TX", 30: "UART3_RX", 33: "IMU2_CS", 34: "IMU2_SCK", 35: "IMU2_MISO", 36: "IMU2_MOSI"}
for number, net in MCU_NETS.items():
    stub("U1", number, 1, net)
no_connect("U1", 54, 39, 40, 2, 3, 4, 43)

# PB0: ESC signal through 100 ohm
wire(at("U1", 26), (121, 63))
between("Device", "R", "R11", (121, 63), (124, 63), value="100R", footprint=R0402)
wire((124, 63), (125, 63))
label("ESC_SIG", (125, 63))

part("U1", "STMicroelectronics", "STM32F405RGT6", "Cortex-M4F 168 MHz, 1 MB flash, LQFP-64")
part("C18", "Murata", "GRM188R61A475KE15D", "4.7 uF 10 V X5R 0603")
for reference in ("C13", "C14", "C15", "C16", "C17", "C20"):
    part(reference, "Murata", "GRM155R71C104KA88D", "100 nF 16 V X7R")
part("C19", "Murata", "GRM155R61C105KA12D", "1 uF 16 V X5R")
part("R18", "Yageo", "RC0402FR-074R7L", "1 % 1/16 W")
part("C21", "Murata", "GRM155R61A225KE95D", "2.2 uF 10 V X5R")
part("C22", "Murata", "GRM155R61A225KE95D", "2.2 uF 10 V X5R")
part("R11", "Yageo", "RC0402FR-07100RL", "1 % 1/16 W")
