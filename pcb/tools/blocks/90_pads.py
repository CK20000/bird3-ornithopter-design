# Solder pads for the spare functions of the pin map and the probe pads for SWD.  Grid units of 2.54 mm.
note("Solder and probe pads", 60, 88, size=2.0)

for index, net in enumerate(("UART3_TX", "UART3_RX", "UART4_TX", "UART4_RX", "MOTOR2", "LED_STRIP", "CURR_SENSE", "ADC_SPARE")):
    row = 90 + 2 * index
    wire((66, row), (69, row))
    label(net, (66, row), (-1, 0))
    pad(f"TP{index + 1}", (69, row), PAD15, value=net)

# SWD: SWDIO, SWCLK, 3V3, ground, NRST with its capacitor
for row, net, reference in ((90, "SWDIO", "TP9"), (92, "SWCLK", "TP10")):
    wire((84, row), (87, row))
    label(net, (84, row), (-1, 0))
    pad(reference, (87, row), PAD10, value=net)
wire((85, 95), (87, 95))
supply("+3V3", 85, 95)
pad("TP11", (87, 95), PAD10, value="3V3")
wire((85, 98), (87, 98))
supply("GND", 85, 98)
pad("TP12", (87, 98), PAD10, value="GND")
wire((82, 102), (84, 102), (87, 102))
junction((84, 102))
label("NRST", (82, 102), (-1, 0))
between("Device", "C", "C23", (84, 102), (84, 105), value="100n", footprint=C0402)
supply("GND", 84, 105)
pad("TP13", (87, 102), PAD10, value="NRST")

# mounting holes: 4.0 mm, not plated, for M3 silicone grommets
note("Mounting holes 4.0 mm, not plated (M3 grommets)", 60, 108.4, size=1.27)
for index, x in enumerate((62, 67, 72, 77)):
    place("Mechanical", "MountingHole", f"H{index + 1}", x, 110.5, value="4.0 NPTH",
          footprint="bird3_fc:MountingHole_4mm_NPTH_Grommet7mm", ref=(0.0, 3.2), val=None)

part("C23", "Murata", "GRM155R71C104KA88D", "100 nF 16 V X7R")
