# The two IMUs on their own SPI buses and the barometer on I2C1, all on the low-noise 3V3_SENS rail.
# Grid units of 2.54 mm.
LGA14 = "Package_LGA:Bosch_LGA-14_3x2.5mm_P0.5mm"
note("Sensors on 3V3_SENS", 130, 7.5, size=2.0)

for reference, symbol, top, bus, capacitors in (("U2", "ICM-42688-P", 16, "IMU1", ("C26", "C27", "C28")),
                                                ("U3", "BMI270", 34, "IMU2", ("C29", "C30", "C31"))):
    place("bird3_fc", symbol, reference, 140, top, value=symbol, footprint=LGA14,
          ref=(-8.8, -9.1), val=(3.2 + len(symbol) * CHAR / 2.0, 17.6))
    rail = top - 5
    note(f"{bus[:3]} {bus[3]} on SPI{bus[3]}", 143, rail - 1.3, size=1.27)
    # VDD and VDDIO together on the sensor rail: 100 nF at each pin and 2.2 uF
    wire((139, rail + 1), (139, rail))
    wire((140, rail + 1), (140, rail))
    wire((137, rail), (139, rail), (140, rail), (146, rail), (150, rail), (154, rail))
    junction((139, rail), (140, rail), (146, rail), (150, rail))
    supply("3V3_SENS", 137, rail)
    for x, capacitor, value in zip((146, 150, 154), capacitors, ("100n", "100n", "2u2")):
        between("Device", "C", capacitor, (x, rail), (x, rail + 3), value=value, footprint=C0402)
        supply("GND", x, rail + 3)
    for number, signal in ((1, "MISO"), (14, "MOSI"), (13, "SCK"), (12, "CS"), (4, "INT")):
        stub(reference, number, 1, f"{bus}_{signal}")
    no_connect(reference, 2, 3, 10, 11)
    if reference == "U2":
        # ICM-42688-P: pin 7 (reserved) and pin 9 (INT2 / FSYNC / CLKIN, not used) to ground, as its data sheet asks
        wire(at("U2", 9), (134, top + 3), (134, top + 6), (140, top + 6))
        wire(at("U2", 7), (145, top + 3), (145, top + 6), (140, top + 6))
        wire(at("U2", 6), (140, top + 6))
        note("U2: pin 7 and pin 9 (INT2 / FSYNC / CLKIN, not used) to ground", 105, top + 7.6, size=1.27)
    else:
        # BMI270: INT2 not used, left open
        no_connect(reference, 9)
        wire((139, top + 5), (139, top + 6), (140, top + 6))
        wire((140, top + 5), (140, top + 6))
    junction((140, top + 6))
    supply("GND", 140, top + 6)

# barometer DPS310 on I2C1: CSB high selects I2C, SDO low gives address 0x76
place("bird3_fc", "DPS310", "U4", 141, 52, value="DPS310",
      footprint="Package_LGA:Bosch_LGA-8_2x2.5mm_P0.65mm_ClockwisePinNumbering", ref=(-6.3, -9.1), val=(9.0, 6.5))
note("Barometer on I2C1, address 0x76", 143, 45.7, size=1.27)
wire((141, 48), (141, 47))
wire((142, 48), (142, 47))
wire((139, 47), (141, 47), (142, 47), (146, 47), (150, 47))
junction((141, 47), (142, 47), (146, 47))
supply("3V3_SENS", 139, 47)
for x, capacitor in ((146, "C32"), (150, "C33")):
    between("Device", "C", capacitor, (x, 47), (x, 50), value="100n", footprint=C0402)
    supply("GND", x, 50)
stub("U4", 4, 1, "I2C1_SCL")
stub("U4", 3, 1, "I2C1_SDA")
wire(at("U4", 5), (136, 52))
supply("GND", 136, 52, show=False)
wire(at("U4", 2), (136, 53), (136, 54), (132, 54))
supply("3V3_SENS", 132, 54)
wire((141, 55), (141, 56), (142, 56))
wire((142, 55), (142, 56))
supply("GND", 142, 56)

part("U2", "TDK InvenSense", "ICM-42688-P", "6-axis IMU, LGA-14 2.5 x 3 mm")
part("U3", "Bosch Sensortec", "BMI270", "6-axis IMU, LGA-14 2.5 x 3 mm")
part("U4", "Infineon", "DPS310XTSA1", "barometer, LGA-8 2 x 2.5 mm")
for reference in ("C26", "C27", "C29", "C30", "C32", "C33"):
    part(reference, "Murata", "GRM155R71C104KA88D", "100 nF 16 V X7R")
for reference in ("C28", "C31"):
    part(reference, "Murata", "GRM155R61A225KE95D", "2.2 uF 10 V X5R")
