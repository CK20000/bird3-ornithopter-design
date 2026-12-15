// SPDX-License-Identifier: Apache-2.0
// bird3_fc, schematic rev 0.1, layout rev B4: every fact the firmware takes from the
// board, as drawn in the KiCad project (bird3_fc.kicad_sch, bird3_fc.net,
// bird3_fc.kicad_pcb).
// `python build.py pcb` compares each row and constant below with those files.
// No other firmware file names an MCU pin or an IMU place: change the board here,
// and only after the KiCad files have changed.
#ifndef BIRD3_BOARD_H
#define BIRD3_BOARD_H

// Project, revision of the schematic (its title block) and revision of the layout
// (first word of the title block of the board file).  `status` prints this name.
#define B3_BOARD_NAME "bird3_fc-0.1-B4"

// U1, STM32F405RGT6 (LQFP-64).
//  signal      port pin  first state   AF  MCU function    KiCad net         pin at the other end
#define B3_PINS(X) \
    X(IMU1_CS,    A,  4, OUT_HIGH,     0, GPIO,           "/IMU1_CS",       "U2.12") \
    X(IMU1_SCK,   A,  5, ALT,          5, SPI1_SCK,       "/IMU1_SCK",      "U2.13") \
    X(IMU1_MISO,  A,  6, ALT,          5, SPI1_MISO,      "/IMU1_MISO",     "U2.1")  \
    X(IMU1_MOSI,  A,  7, ALT,          5, SPI1_MOSI,      "/IMU1_MOSI",     "U2.14") \
    X(IMU1_INT,   C,  4, IN_PULLDOWN,  0, GPIO,           "/IMU1_INT",      "U2.4")  \
    X(IMU2_CS,    B, 12, OUT_HIGH,     0, GPIO,           "/IMU2_CS",       "U3.12") \
    X(IMU2_SCK,   B, 13, ALT,          5, SPI2_SCK,       "/IMU2_SCK",      "U3.13") \
    X(IMU2_MISO,  B, 14, ALT,          5, SPI2_MISO,      "/IMU2_MISO",     "U3.1")  \
    X(IMU2_MOSI,  B, 15, ALT,          5, SPI2_MOSI,      "/IMU2_MOSI",     "U3.14") \
    X(IMU2_INT,   C,  5, IN_PULLDOWN,  0, GPIO,           "/IMU2_INT",      "U3.4")  \
    X(FLASH_CS,   A, 15, OUT_HIGH,     0, GPIO,           "/FLASH_CS",      "U5.1")  \
    X(FLASH_SCK,  C, 10, ALT,          6, SPI3_SCK,       "/FLASH_SCK",     "U5.6")  \
    X(FLASH_MISO, C, 11, ALT,          6, SPI3_MISO,      "/FLASH_MISO",    "U5.2")  \
    X(FLASH_MOSI, C, 12, ALT,          6, SPI3_MOSI,      "/FLASH_MOSI",    "U5.5")  \
    X(I2C_SCL,    B,  8, ALT_DRAIN,    4, I2C1_SCL,       "/I2C1_SCL",      "U4.4")  \
    X(I2C_SDA,    B,  9, ALT_DRAIN,    4, I2C1_SDA,       "/I2C1_SDA",      "U4.3")  \
    X(CRSF_TX,    B,  6, ALT,          7, USART1_TX,      "/CRSF_TX",       "J6.4")  \
    X(CRSF_RX,    B,  7, ALT_PULLUP,   7, USART1_RX,      "/CRSF_RX",       "J6.3")  \
    X(GPS_TX,     A,  2, ALT,          7, USART2_TX,      "/GPS_TX",        "J7.3")  \
    X(GPS_RX,     A,  3, ALT_PULLUP,   7, USART2_RX,      "/GPS_RX",        "J7.4")  \
    X(ESC,        B,  0, OUT_LOW,      2, TIM3_CH3,       "Net-(U1-PB0)",   "R11.1") \
    X(SERVO_L,    C,  6, OUT_LOW,      3, TIM8_CH1,       "/SERVO_L_PWM",   "R5.2")  \
    X(SERVO_R,    C,  7, OUT_LOW,      3, TIM8_CH2,       "/SERVO_R_PWM",   "R6.2")  \
    X(VBAT_ADC,   C,  0, ANALOG,       0, ADC1_IN10,      "/VBAT_SENSE",    "R1.2")  \
    X(SERVO_ADC,  C,  3, ANALOG,       0, ADC1_IN13,      "/SERVO_SENSE",   "R3.2")  \
    X(VBUS,       A,  9, IN_FLOAT,     0, GPIO,           "/VBUS_SENSE",    "R9.2")  \
    X(USB_DM,     A, 11, ALT,         10, USB_OTG_FS_DM,  "/USB_DM",        "J5.A7") \
    X(USB_DP,     A, 12, ALT,         10, USB_OTG_FS_DP,  "/USB_DP",        "J5.A6") \
    X(LED_RED,    B,  5, OUT_HIGH,     0, GPIO,           "/LED1",          "D5.1")  \
    X(LED_GREEN,  B,  4, OUT_HIGH,     0, GPIO,           "/LED2",          "D6.1")  \
    X(BUZZER,     B,  3, OUT_LOW,      0, GPIO,           "/BUZZER",        "Q1.1")

// Pads and open pins the firmware does not use: analog mode (high impedance,
// input buffer off).  "-" = not connected on the board.
//  port pin  KiCad net
#define B3_UNUSED_PINS(X) \
    X(A,  0, "/UART4_TX")   X(A,  1, "/UART4_RX")  X(A,  8, "/LED_STRIP")  X(A, 10, "-") \
    X(B,  1, "/MOTOR2")     X(B,  2, "/BOOT1")     X(B, 10, "/UART3_TX")   X(B, 11, "/UART3_RX") \
    X(C,  1, "/CURR_SENSE") X(C,  2, "/ADC_SPARE") X(C,  8, "-")           X(C,  9, "-") \
    X(C, 13, "-")           X(C, 14, "-")          X(C, 15, "-")           X(D,  2, "-")

// Left in their reset function: SWD and the crystal.
#define B3_RESERVED_PINS(X) \
    X(A, 13, "/SWDIO") X(A, 14, "/SWCLK") X(H, 0, "/HSE_IN") X(H, 1, "/HSE_OUT")

// Y1 "8MHz" between PH0 and (through R23, 0 ohm) PH1.
#define B3_HSE_HZ 8000000u

// Dividers in ohms: battery R1/R2 to PC0, servo rail R3/R4 to PC3, VBUS R9/R10 to PA9.
#define B3_VBAT_TOP_OHM     10000
#define B3_VBAT_BOTTOM_OHM   1000
#define B3_SERVO_TOP_OHM    10000
#define B3_SERVO_BOTTOM_OHM 10000
#define B3_VBUS_TOP_OHM      1000
#define B3_VBUS_BOTTOM_OHM   2200

// Straps and polarities.
#define B3_DPS310_ADDRESS    0x76   // U4: CSB at 3V3_SENS (I2C only), SDO at ground
#define B3_ICM_PIN9_GROUNDED    1   // U2.9 (INT2 / FSYNC / CLKIN) and U2.7 are soldered to ground
#define B3_LED_ON_LEVEL         0   // D5, D6: cathode at the MCU pin, anode through 1 k to +3V3
#define B3_BUZZER_ON_LEVEL      1   // Q1: N-FET to ground, gate pulled down by R17

// U2 (ICM-42688-P) and U3 (BMI270): both on the component side at 0 degrees,
// pad 1 at the rear left (-x, +y) corner of the package.
// Package centre in the board frame (+x nose, +y left, origin = board centre), micrometres.
// Layout B.  (Layout A had U2 at (-4200, 3500) and U3 at (3600, -2600).)
#define B3_IMU1_X_UM   (-4650)
#define B3_IMU1_Y_UM     3500
#define B3_IMU2_X_UM     2850
#define B3_IMU2_Y_UM   (-1600)
// Height above the mid-plane of the 1.6 mm board (the layout datum z = -8.2 mm):
// 0.8 mm plus about half the package (0.91 mm and 0.83 mm high).  The data sheets
// do not place the proof mass.
#define B3_IMU1_Z_UM     1250
#define B3_IMU2_Z_UM     1200
// Quarter turns about +z that carry chip axes into board axes for this placement.
// ICM-42688-P (DS-000347 rev 1.2, figure 15): pin 1 at the chip's (-X, +Y) corner,
//   so chip X = board +x.
// BMI270 (BST-BMI270-DS000-08, section 8.2): pin 1 at the chip's (+X, +Y) corner,
//   so chip X = board +y and chip Y = board -x.
#define B3_IMU1_QUARTERS 0
#define B3_IMU2_QUARTERS 1

#endif
