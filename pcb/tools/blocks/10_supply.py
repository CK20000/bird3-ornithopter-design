# Supply input: ESC pad row (battery +, ground, motor signal), transient suppressor, battery divider,
# series diode and the 5 V / 2 A buck converter.  Grid units of 2.54 mm.
C0402 = "Capacitor_SMD:C_0402_1005Metric"
R0402 = "Resistor_SMD:R_0402_1005Metric"
PAD_ROW = "bird3_fc:SolderPads_1x03_P2.54mm_1.8x2.2mm_Drill1.0mm"
SCHOTTKY = "Diode_SMD:Nexperia_CFP3_SOD-123W"

note("Supply input (ESC pad row) and 5 V / 2 A buck converter", 10, 9, size=2.0)

# ESC pad row J3: 1 battery +, 2 ground, 3 motor signal
pins_right = lambda layout: layout["1"][2:] == (1, 0) and layout["1"][1] < layout["3"][1]
rotation, mirror = orientation("Connector_Generic", "Conn_01x03", pins_right)
place_by_pin("Connector_Generic", "Conn_01x03", "J3", 1, (14, 13), rotation, mirror, value="J_ESC", footprint=PAD_ROW,
             ref=(0.0, -7.0), val=(0.0, 7.0))
wire((14, 13), (18, 13), (20, 13), (25, 13), (30, 13), (42, 13))
supply("VBAT", 18, 13)
supply("PWR_FLAG", 20, 13)
junction((18, 13), (20, 13), (25, 13), (30, 13))
wire((14, 14), (22, 14), (22, 18))
supply("GND", 22, 18)
wire((14, 15), (15, 15), (15, 20))
label("ESC_SIG", (15, 20))
supply("GND", 10, 23)
supply("PWR_FLAG", 10, 23)

# transient suppressor on the battery net, battery voltage divider 11 : 1 with its filter capacitor
between("Diode", "SMAJ18A", "D1", (25, 13), (25, 16), value="SMAJ18A", footprint="Diode_SMD:D_SMA")
supply("GND", 25, 16)
between("Device", "R", "R1", (30, 13), (30, 16), value="10k", footprint=R0402)
between("Device", "R", "R2", (30, 16), (30, 19), value="1k", footprint=R0402)
supply("GND", 30, 19)
wire((30, 16), (34, 16), (36, 16))
junction((30, 16), (34, 16))
between("Device", "C", "C6", (34, 16), (34, 19), value="100n", footprint=C0402)
supply("GND", 34, 19)
label("VBAT_SENSE", (36, 16))

# series diode: USB cannot feed the battery net (ESC, BEC) back through the converter
between("Device", "D_Schottky", "D2", (45, 13), (42, 13), value="PMEG4020ER", footprint=SCHOTTKY)
wire((45, 13), (46, 13), (48, 13), (52, 13), (56, 13), (57, 13))
supply("PWR_FLAG", 46, 13)
junction((46, 13), (48, 13), (52, 13), (56, 13))
label("VIN_BUCK", (48, 12))
wire((48, 12), (48, 13))
between("Device", "C", "C1", (48, 13), (48, 16), value="22u", footprint="Capacitor_SMD:C_1210_3225Metric")
supply("GND", 48, 16)
between("Device", "C", "C2", (52, 13), (52, 16), value="100n", footprint=C0402)
supply("GND", 52, 16)

# buck converter U6, fixed 5 V: EN tied to the input, bootstrap capacitor from BST to SW, FB at the output capacitors
place_by_pin("Regulator_Switching", "AP63205WU", "U6", 3, (57, 13), value="AP63205WU-7",
             footprint="Package_TO_SOT_SMD:TSOT-23-6", ref=(-6.3, -6.5), val=(3.6, -6.5))
wire(at("U6", 2), (56, 15), (56, 13))
supply("GND", *at("U6", 4))
wire(at("U6", 5), (69, 13), (70, 13))
wire(at("U6", 6), (66, 14))
between("Device", "C", "C3", (66, 14), (69, 14), value="100n", footprint=C0402, ref=(-1.2, 3.0), val=(3.7, 3.0))
wire((69, 14), (69, 13))
junction((69, 13))
between("Device", "L", "L1", (70, 13), (73, 13), value="6.8uH", footprint="Inductor_SMD:L_Coilcraft_XAL4030-XXX")
wire((73, 13), (74, 13), (77, 13), (81, 13), (85, 13), (87, 13))
wire(at("U6", 1), (66, 15), (66, 16), (74, 16), (74, 13))
junction((74, 13), (77, 13), (81, 13), (85, 13))
between("Device", "C", "C4", (77, 13), (77, 16), value="22u", footprint="Capacitor_SMD:C_0805_2012Metric")
supply("GND", 77, 16)
between("Device", "C", "C5", (81, 13), (81, 16), value="22u", footprint="Capacitor_SMD:C_0805_2012Metric")
supply("GND", 81, 16)
supply("+5V", 85, 13)
supply("PWR_FLAG", 87, 13)

part("J3", "-", "solder pads, no part", "wire pads 1.8 x 2.2 mm with 1.0 mm plated hole")
part("D1", "Littelfuse", "SMAJ18A", "18 V stand-off, clamps 29.2 V at 13.7 A, 400 W")
part("R1", "Yageo", "RC0402FR-0710KL", "1 % 1/16 W")
part("R2", "Yageo", "RC0402FR-071KL", "1 % 1/16 W")
part("C6", "Murata", "GRM155R71C104KA88D", "100 nF 16 V X7R")
part("D2", "Nexperia", "PMEG4020ER,115", "40 V 2 A Schottky, SOD-123W")
part("C1", "TDK", "C3225X5R1V226M250AC", "22 uF 35 V X5R 1210")
part("C2", "Murata", "GRM155R71H104KE14D", "100 nF 50 V X7R")
part("U6", "Diodes Incorporated", "AP63205WU-7", "3.8-32 V in, 5 V 2 A, 1.1 MHz")
part("C3", "Murata", "GRM155R71C104KA88D", "100 nF 16 V X7R")
part("L1", "Coilcraft", "XAL4030-682ME", "6.8 uH, Isat 3.6 A, 74 mOhm max")
part("C4", "Samsung", "CL21A226MAQNNNE", "22 uF 25 V X5R 0805")
part("C5", "Samsung", "CL21A226MAQNNNE", "22 uF 25 V X5R 0805")
