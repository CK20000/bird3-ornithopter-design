# Servo rail: BEC pad row (battery out, ground, 5 V from the BEC), 220 uF at the headers, rail monitor 2 : 1,
# solder jumper to the board's 5 V (open), and the two servo headers.  Grid units of 2.54 mm.
HEADER = "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Horizontal"
HEADER_MIRRORED = "bird3_fc:PinHeader_1x03_P2.54mm_Horizontal_MirroredNumbering"

note("Servo rail: BEC pad row, 220 uF, rail monitor, servo headers", 10, 27, size=2.0)

# BEC pad row J4: 1 battery out, 2 ground, 3 servo rail in
place_by_pin("Connector_Generic", "Conn_01x03", "J4", 1, (14, 30), rotation, mirror, value="J_BEC", footprint=PAD_ROW,
             ref=(0.0, -7.0), val=(0.0, 7.0))
wire((14, 30), (19, 30))
supply("VBAT", 19, 30)
wire((14, 31), (17, 31), (17, 33))
supply("GND", 17, 33)
wire((14, 32), (15, 32), (15, 36), (20, 36), (22, 36), (26, 36), (31, 36), (48, 36))
supply("5V_SERVO", 20, 36)
supply("PWR_FLAG", 22, 36)
junction((20, 36), (22, 36), (26, 36), (31, 36))

# bulk capacitor at the headers and the rail monitor for the ADC
between("Device", "C_Polarized", "C8", (26, 36), (26, 39), value="220u", footprint="Capacitor_Tantalum_SMD:CP_EIA-7343-31_Kemet-D")
supply("GND", 26, 39)
between("Device", "R", "R3", (31, 36), (31, 39), value="10k", footprint=R0402)
between("Device", "R", "R4", (31, 39), (31, 42), value="10k", footprint=R0402)
supply("GND", 31, 42)
wire((31, 39), (35, 39), (37, 39))
junction((31, 39), (35, 39))
between("Device", "C", "C7", (35, 39), (35, 42), value="100n", footprint=C0402)
supply("GND", 35, 42)
label("SERVO_SENSE", (37, 39))

# solder jumper to the board's own 5 V: open, the servos are fed by the BEC
between("Jumper", "SolderJumper_2_Open", "JP1", (48, 36), (51, 36), value="open",
        footprint="Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm")
wire((51, 36), (53, 36))
supply("+5V", 53, 36)
note("JP1: close only when no BEC is fitted", 44, 39.2, size=1.27)

# servo headers: 1 signal (nearest the centre line of the board), 2 servo rail, 3 ground
for reference, name_shown, top, net, resistor, footprint in (("J1", "J_SERVO_L", 45, "SERVO_L_PWM", "R5", HEADER),
                                                              ("J2", "J_SERVO_R", 53, "SERVO_R_PWM", "R6", HEADER_MIRRORED)):
    place_by_pin("Connector_Generic", "Conn_01x03", reference, 1, (14, top), rotation, mirror, value=name_shown,
                 footprint=footprint, ref=(0.0, -7.0), val=(0.0, 7.0))
    wire((14, top), (15, top), (15, top - 2), (17, top - 2))
    between("Device", "R", resistor, (17, top - 2), (20, top - 2), value="100R", footprint=R0402)
    wire((20, top - 2), (21, top - 2))
    label(net, (21, top - 2))
    wire((14, top + 1), (24, top + 1))
    supply("5V_SERVO", 24, top + 1)
    wire((14, top + 2), (16, top + 2))
    supply("GND", 16, top + 2)
note("J2: footprint numbered from the other end, so that pin 1", 28, 55.8, size=1.27)
note("(signal) is nearest the centre line on both headers", 28, 57.0, size=1.27)

part("J4", "-", "solder pads, no part", "wire pads 1.8 x 2.2 mm with 1.0 mm plated hole")
part("C8", "KEMET", "T520D227M010ATE040", "220 uF 10 V polymer tantalum, 40 mOhm, 7343-31")
part("R3", "Yageo", "RC0402FR-0710KL", "1 % 1/16 W")
part("R4", "Yageo", "RC0402FR-0710KL", "1 % 1/16 W")
part("C7", "Murata", "GRM155R71C104KA88D", "100 nF 16 V X7R")
part("JP1", "-", "solder jumper, no part", "open")
part("R5", "Yageo", "RC0402FR-07100RL", "1 % 1/16 W")
part("R6", "Yageo", "RC0402FR-07100RL", "1 % 1/16 W")
part("J1", "Wurth Elektronik", "61300311021", "1 x 3 pin header 2.54 mm, right angle")
part("J2", "Wurth Elektronik", "61300311021", "1 x 3 pin header 2.54 mm, right angle")
