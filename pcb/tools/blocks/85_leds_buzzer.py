# Two status LEDs (on when the pin is low) and the buzzer driver with its two pads.  Grid units of 2.54 mm.
# the project's own pads: KiCad's test point pads claim a courtyard too wide for a row at 2 mm pitch
PAD15 = "bird3_fc:SolderPad_D1.5mm"
PAD10 = "bird3_fc:ProbePad_D1.0mm"

for row, resistor, diode, net, colour in ((107, "R19", "D5", "LED1", "red"), (110.5, "R20", "D6", "LED2", "green")):
    supply("+3V3", 96, row)
    wire((96, row), (98, row))
    between("Device", "R", resistor, (98, row), (101, row), value="1k", footprint=R0402)
    wire((101, row), (102, row))
    between("Device", "LED", diode, (105, row), (102, row), value=colour, footprint="LED_SMD:LED_0603_1608Metric")
    wire((105, row), (107, row))
    label(net, (107, row))

# buzzer: low-side N-FET, gate pulled down, diode across the two pads for a magnetic buzzer
# (drawn two grid steps above the title block of the sheet)
note("Buzzer driver", 146, 83, size=1.6)
place_by_pin("Transistor_FET", "AO3400A", "Q1", 1, (150, 93), value="AO3400A", footprint="Package_TO_SOT_SMD:SOT-23",
             ref=(6.6, -1.6), val=(9.9, 1.3))
wire((150, 93), (148, 93), (146, 93))
junction((148, 93))
label("BUZZER", (146, 93), (-1, 0))
between("Device", "R", "R17", (148, 93), (148, 96), value="10k", footprint=R0402)
supply("GND", 148, 96)
supply("GND", *at("Q1", 2))
wire(at("Q1", 3), (153, 89))
between("Device", "D", "D4", (153, 86), (153, 89), value="1N4148", footprint="Diode_SMD:D_SOD-323")
wire((153, 86), (156, 86))
wire((153, 89), (156, 89))
junction((153, 86), (153, 89))
supply("+5V", 153, 86)
pad("TP14", (156, 86), PAD15, value="BUZ+")
pad("TP15", (156, 89), PAD15, value="BUZ-")

part("R19", "Yageo", "RC0402FR-071KL", "1 % 1/16 W")
part("R20", "Yageo", "RC0402FR-071KL", "1 % 1/16 W")
part("D5", "Wurth Elektronik", "150060RS75000", "LED red 0603, 2.0 V")
part("D6", "Wurth Elektronik", "150060GS75000", "LED green 570 nm 0603, 2.0 V")
part("Q1", "Alpha and Omega", "AO3400A", "N-MOSFET 30 V, 45 mOhm max at 2.5 V gate, SOT-23")
part("R17", "Yageo", "RC0402FR-0710KL", "1 % 1/16 W")
part("D4", "Diodes Incorporated", "1N4148WS-7-F", "switching diode 75 V 150 mA, SOD-323")
