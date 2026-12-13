# Receiver connector J6 (JST-SH 4) and GPS + compass connector J7 (JST-SH 6), I2C pull-ups.
# Grid units of 2.54 mm.  Contact numbers are JST's own; the specification counts from the centre line of the
# board, which is the same for J_RX and the other way round for J_GPS (see the note on the sheet).
SH4 = "bird3_fc:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal_EdgeFlush"
SH6 = "bird3_fc:JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal_EdgeFlush"
note("Receiver and GPS connectors", 100, 88, size=2.0)

# J6, receiver (CRSF): 1 5 V, 2 ground, 3 RX of the board, 4 TX of the board
turn4, flip4 = orientation("Connector_Generic_MountingPin", "Conn_01x04_MountingPin",
                           lambda layout: layout["1"][2:] == (1, 0) and layout["1"][1] < layout["4"][1])
box4 = body_box("Connector_Generic_MountingPin", "Conn_01x04_MountingPin", turn4, flip4)
place_by_pin("Connector_Generic_MountingPin", "Conn_01x04_MountingPin", "J6", 1, (104, 92), turn4, flip4, value="J_RX",
             footprint=SH4, ref=((box4[0] + box4[2]) / 2.0, box4[1] - 1.4), val=(box4[0] - 3.8, (box4[1] + box4[3]) / 2.0))
wire(at("J6", 1), (107, 92))
supply("+5V", 107, 92)
wire(at("J6", 2), (110, 93), (110, 97))
supply("GND", 110, 97)
stub("J6", 3, 1, "CRSF_RX")
stub("J6", 4, 1, "CRSF_TX")
supply("GND", *at("J6", "MP"))

# J7, GPS and compass: JST contact 6 5 V, 5 ground, 4 TX of the board, 3 RX of the board, 2 SDA, 1 SCL
turn6, flip6 = orientation("Connector_Generic_MountingPin", "Conn_01x06_MountingPin",
                           lambda layout: layout["1"][2:] == (1, 0) and layout["6"][1] < layout["1"][1])
box6 = body_box("Connector_Generic_MountingPin", "Conn_01x06_MountingPin", turn6, flip6)
place_by_pin("Connector_Generic_MountingPin", "Conn_01x06_MountingPin", "J7", 6, (120, 92), turn6, flip6, value="J_GPS",
             footprint=SH6, ref=(box6[0] - 2.4, box6[1] + 1.3), val=(box6[0] - 4.4, (box6[1] + box6[3]) / 2.0 + 1.3))
wire(at("J7", 6), (123, 92))
supply("+5V", 123, 92)
wire(at("J7", 5), (127, 93), (127, 96))
supply("GND", 127, 96)
stub("J7", 4, 1, "GPS_TX")
stub("J7", 3, 1, "GPS_RX")
stub("J7", 2, 1, "I2C1_SDA")
stub("J7", 1, 1, "I2C1_SCL")
mount = at("J7", "MP")
wire(mount, (mount[0], mount[1] - 1), (127, mount[1] - 1), (127, 93))
junction((127, 93))
note("J_GPS: specification pin 1 (5 V) = JST contact 6,", 92, 100.8, size=1.27)
note("its pin 6 (SCL) = JST contact 1.  Pin 1 is the", 92, 101.9, size=1.27)
note("pin nearest the centre line of the board.", 92, 103.0, size=1.27)
note("J_RX: specification pin = JST contact.", 92, 104.1, size=1.27)

# I2C1 pull-ups to 3V3
wire((135, 90), (137, 90), (139, 90))
junction((137, 90))
supply("+3V3", 137, 90)
between("Device", "R", "R14", (135, 90), (135, 93), value="2k2", footprint=R0402)
between("Device", "R", "R15", (139, 90), (139, 93), value="2k2", footprint=R0402)
wire((135, 93), (135, 94))
label("I2C1_SCL", (135, 94), (-1, 0))
wire((139, 93), (139, 94))
label("I2C1_SDA", (139, 94))

part("J6", "JST", "SM04B-SRSS-TB(LF)(SN)", "SH 1.0 mm, 4 contacts, side entry")
part("J7", "JST", "SM06B-SRSS-TB(LF)(SN)", "SH 1.0 mm, 6 contacts, side entry")
part("R14", "Yageo", "RC0402FR-072K2L", "1 % 1/16 W")
part("R15", "Yageo", "RC0402FR-072K2L", "1 % 1/16 W")
