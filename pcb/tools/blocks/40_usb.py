# USB-C receptacle, device only, full speed: 5.1 k on CC1 and CC2, ESD array, VBUS sense divider, Schottky
# diode from VBUS to the board's 5 V.  Grid units of 2.54 mm.
note("USB-C device, full speed: VBUS sense, diode to 5 V", 10, 88, size=2.0)

place_by_pin("Connector", "USB_C_Receptacle_USB2.0_16P", "J5", "A4", (22, 93), value="J_USB",
             footprint="Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12", ref=(-8.8, -19.2), val=(-2.6, -19.2))

# VBUS: supply symbol, flag, ESD array, bulk capacitor, sense divider, diode to +5V
wire((22, 93), (26, 93), (28, 93), (32, 93), (36, 93), (46, 93), (48, 93))
supply("VBUS", 26, 93)
supply("PWR_FLAG", 28, 93)
junction((26, 93), (28, 93), (32, 93), (36, 93), (46, 93))
between("Device", "C", "C35", (36, 93), (36, 96), value="1u", footprint=C0402)
supply("GND", 36, 96)
between("Device", "R", "R9", (46, 93), (46, 96), value="1k", footprint=R0402)
between("Device", "R", "R10", (46, 96), (46, 99), value="2k2", footprint=R0402)
supply("GND", 46, 99)
wire((46, 96), (49, 96))
junction((46, 96))
label("VBUS_SENSE", (49, 96))
# R25 damps the ringing of the cable's inductance with the capacitors of the 5 V rail at hot plug
between("Device", "R", "R25", (48, 93), (51, 93), value="0R47", footprint="Resistor_SMD:R_0805_2012Metric",
        ref=(-2.6, -2.3), val=(2.7, -2.3))
wire((51, 93), (52, 93))
note("R25: damps hot-plug ringing", 38, 90.2, size=1.27)
between("Device", "D_Schottky", "D3", (55, 93), (52, 93), value="PMEG4020ER", footprint=SCHOTTKY)
wire((55, 93), (57, 93))
supply("+5V", 57, 93)

# CC pull-downs: the board is a device (UFP)
wire((22, 95), (23, 95))
between("Device", "R", "R7", (23, 95), (26, 95), value="5k1", footprint=R0402, ref=(-2.2, -2.3), val=(2.0, -2.3))
wire((22, 96), (27, 96))
between("Device", "R", "R8", (27, 96), (30, 96), value="5k1", footprint=R0402, ref=(-2.2, 2.4), val=(2.0, 2.4))
wire((26, 95), (31, 95), (31, 96), (30, 96))
supply("GND", 31, 96, show=False)

# data lines: both contacts of each line joined at the connector; both pins of each ESD line on the line's net
place_by_pin("Power_Protection", "USBLC6-2SC6", "U9", 1, (30, 99), value="USBLC6-2SC6",
             footprint="Package_TO_SOT_SMD:SOT-23-6", ref=(4.6, -6.3), val=(8.6, 7.6))
wire((22, 98), (23, 98), (23, 99), (22, 99))
wire((23, 99), (30, 99))
junction((23, 99))
label("USB_DM", (25, 99))
wire((22, 101), (24, 101), (24, 100), (22, 100))
wire((24, 100), (30, 100))
junction((24, 100))
label("USB_DP", (25, 100))
wire(at("U9", 5), (32, 93))
supply("GND", *at("U9", 2))
wire(at("U9", 6), (36, 99))
label("USB_DM", (36, 99))
wire(at("U9", 4), (36, 100))
label("USB_DP", (36, 100))
no_connect("J5", "A8", "B8")

# shell and ground
wire(at("J5", "S1"), (13, 109), (16, 109))
wire(at("J5", "A1"), (16, 109))
supply("GND", 16, 109)

part("J5", "Korean Hroparts Elec", "TYPE-C-31-M-12", "USB-C 2.0 receptacle, 16 contacts, 3.26 mm high")
part("C35", "Murata", "GRM155R61C105KA12D", "1 uF 16 V X5R")
part("R9", "Yageo", "RC0402FR-071KL", "1 % 1/16 W")
part("R10", "Yageo", "RC0402FR-072K2L", "1 % 1/16 W")
part("D3", "Nexperia", "PMEG4020ER,115", "40 V 2 A Schottky, SOD-123W")
part("R25", "Yageo", "RL0805FR-070R47L", "0.47 Ohm 1 % 1/8 W, 0805")
part("R7", "Yageo", "RC0402FR-075K1L", "1 % 1/16 W")
part("R8", "Yageo", "RC0402FR-075K1L", "1 % 1/16 W")
part("U9", "STMicroelectronics", "USBLC6-2SC6", "ESD array for D+ / D- / VBUS, SOT-23-6")
