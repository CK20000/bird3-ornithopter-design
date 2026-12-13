# 8 MHz crystal with its load capacitors, BOOT0 push button and the BOOT1 strap.  Grid units of 2.54 mm.
note("HSE 8 MHz crystal; boot pins", 58, 43, size=2.0)

# crystal Y1 (3.2 x 2.5 mm, pads 1 and 3 the crystal, 2 and 4 the can): load 10 pF, 2 x 12 pF with about 4 pF stray
place("Device", "Crystal_GND24", "Y1", 72.5, 48, value="8MHz", footprint="Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
      ref=(-5.6, -4.6), val=(6.2, -4.6))
wire((71, 48), (68, 48), (66, 48))
junction((68, 48))
between("Device", "C", "C24", (68, 48), (68, 51), value="12p", footprint=C0402)
supply("GND", 68, 51)
label("HSE_IN", (66, 48), (-1, 0))
wire((74, 48), (77, 48), (80, 48))
junction((77, 48))
between("Device", "C", "C25", (77, 48), (77, 51), value="12p", footprint=C0402)
supply("GND", 77, 51)
# R23 in series with OSC_OUT: 0 ohm; the place to set the crystal's drive level once it has been measured
between("Device", "R", "R23", (80, 48), (83, 48), value="0R", footprint=R0402)
wire((83, 48), (84, 48))
label("HSE_OUT", (84, 48))
note("R23: place to set the drive level", 62, 54.4, size=1.27)
supply("GND", 72.5, 50)
supply("GND", 72.5, 46, rotation=180)

# BOOT0: 10 k to ground, push button to 3V3 (hold while plugging USB in: DFU loader)
supply("+3V3", 62, 58)
wire((62, 58), (64, 58))
between("Switch", "SW_Push", "SW1", (64, 58), (68, 58), value="BOOT", footprint="Button_Switch_SMD:SW_SPST_B3U-1000P",
        ref=(0.0, -5.2), val=(0.0, 2.7))
wire((68, 58), (72, 58), (74, 58))
junction((72, 58))
between("Device", "R", "R12", (72, 58), (72, 61), value="10k", footprint=R0402)
supply("GND", 72, 61)
label("BOOT0", (74, 58))

# BOOT1 (PB2) low, so that BOOT0 high selects the system memory
label("BOOT1", (64, 64), (-1, 0))
wire((64, 64), (66, 64))
between("Device", "R", "R13", (66, 64), (69, 64), value="10k", footprint=R0402)
wire((69, 64), (70, 64))
supply("GND", 70, 64)

part("Y1", "Abracon", "ABM8-8.000MHZ-10-1-U-T",
     "8 MHz, 3.2 x 2.5 mm, load 10 pF, ESR 400 Ohm max, C0 3 pF max, 100 uW max (as reported from abm8.pdf)")
part("R23", "Yageo", "RC0402JR-070RL", "0 Ohm jumper")
part("C24", "Murata", "GRM1555C1H120JA01D", "12 pF 50 V C0G")
part("C25", "Murata", "GRM1555C1H120JA01D", "12 pF 50 V C0G")
part("SW1", "Omron", "B3U-1000P", "push button 3 x 2.5 mm, top actuated")
part("R12", "Yageo", "RC0402FR-0710KL", "1 % 1/16 W")
part("R13", "Yageo", "RC0402FR-0710KL", "1 % 1/16 W")
