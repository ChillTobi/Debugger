# FtdiDebugger

USB-C debugger and programmer for AVR and SAM microcontrollers, built around an FT2232HL.
The schematic is `FtdiDebugger.kicad_sch` (KiCad 10, A2). `FtdiDebugger_schematic.pdf` is the PDF export.

| Interface | Targets | FT2232H channel | Software |
|---|---|---|---|
| JTAG | AVR (mega/XMEGA/UC3 JTAG), SAM | A, MPSSE | OpenOCD (`ftdi`) |
| SWD | SAM (Cortex-M) | A, MPSSE | OpenOCD (`ftdi`, SWD) |
| ISP (SPI) | classic AVR | A, MPSSE | avrdude `avrftdi` |
| TPI | ATtiny4/5/9/10/20/40 | A, MPSSE | avrdude `avrftdi` |
| UPDI | tinyAVR 0/1/2, megaAVR 0, AVR Dx/Ex | B, UART | avrdude `serialupdi`, pymcuprog |
| ADC, 1 channel (2-pin Phoenix terminal, ±12.3 V or ±37 V by relay) | ADS8661W, 12 bit, 1.25 MSPS | B, MPSSE | own software (SPI) |
| Logic analyzer, 4 bit | VTG or 3.3 V logic | B, async bitbang | own software / sigrok `ftdi-la` (untried) |

Channel B does one of the three (UPDI, ADC, logic analyzer) at a time; the software picks the mode.

## Circuit

- **Parts**: single 0603 resistors only, no resistor networks. Every 100n is a 0603, 100 nF 50 V ceramic (hidden symbol field `Voltage` = 50V, so it shows up in the BOM). Other ceramics are 50 V as well (title block).
- **USB-C**: 5k1 CC pull-downs, USBLC6-2SC6 ESD protection (100n C61 at its 5 V pin), VBUS through a ferrite to +5V.
- **Power**: an LP38690DT-3.3 makes +3V3 (TO-252, 1 A, 0.45 V dropout, so it holds 3.3 V at USB's lowest voltage). The tab is GND: give it a copper area. The FT2232H's internal regulator makes +1V8 for VCORE.
- **FT2232HL**: 12 MHz crystal and a 93LC56B EEPROM, for names and serial numbers via FT_PROG. VPHY and VPLL are fed through ferrites with 4u7 + 100n.
- **Target side**: one 4-channel fixed-direction translator per mode (changed 2026-12-08 from eleven TXU0101). The FTDI side (VCCA) runs at 3.3 V; the target side (VCCB) runs from **VTG** (1.65 to 5.5 V).
  - A TXU0x04 has one OE for all four channels, so the chips are split by mode, not by signal:

    | Chip | Mode | Enable | To the target | From the target |
    |---|---|---|---|---|
    | U5 TXU0304 | JTAG, ISP | JTAG_EN (AD6) | TCK, TDI, TMS (22R each) | TDO / MISO → AD2 |
    | U6 TXU0204 | SWD | SWD_EN (AC0) | SWCLK (22R); SWDIO = AD1 over 1k | SWDIO → AD2 |
    | U7 TXU0204 | TPI | TPI_EN (AC1) | TPICLK (22R); TPIDATA = AD1 over 1k onto the MISO pin | TPIDATA → AD2 |
    | U8 TXU0204 | UPDI | UPDI_EN (logic, see below) | BD0 over 1k onto the MISO pin | → BD1 |
    | U9 TXU0101 | reset, all modes | RST_OE (AD5) | RESET (100R) | |
    | U16 TXU0101 | always on | | | VTG → VTG_OK (AD7), yellow LED |

  - **Only one of JTAG_EN, SWD_EN and TPI_EN may be high.** U5, U6 and U7 all drive T_TCK and AD2. Two at once would let two outputs fight on AD2.
  - SWDIO, TPIDATA, PGD and UPDI use the "resistor between TX and RX" scheme, buffered: the FTDI drives the line through 1k for the whole session and reads it back over the receiver. The target overrides the 1k when it answers. For SWD this is the wiring OpenOCD's `ftdi` driver expects (TDI over a resistor, TDO direct), so no turnaround enable is needed any more.
  - The OE pull-downs (10k) keep every translator off while the FT2232H is in reset or the channel is closed. The FTDI I/O pins have 75k pull-ups.
  - Without VTG, all translator outputs are high-Z (VCC isolation below 100 mV). Unused translator inputs stay open; TI puts static pull-downs on them.
  - The 1k limits the current while both sides drive: 5 mA at 5 V. SWD speed is limited by the 1k and the line capacitance (about 30 ns with 30 pF), so stay at a few MHz.
- **Connectors** (all wired in parallel):
  - J2: AVR JTAG 10-pin, 2.54 mm (Atmel-ICE pinout)
  - J3: AVR ISP 6-pin, 2.54 mm
  - J4: Cortex Debug 10-pin, 1.27 mm (SAM), Samtec SHF-105-01-L-D-SM-LC: SMD box header with locking clips. The standard 1.27 mm ARM ribbon cables fit.
  - J2, J3 and J4 are IDC box headers since 2026-12-27.
  - J5: UPDI 3-pin (1 VTG, 2 UPDI, 3 GND)
  - The Microchip 8-pin header J9 was removed on 2026-12-27, and with it PIC programming. U7 stays: it also drives TPI, on J3.
- **Target supply** (slide switches since 2026-12-08):
  - SW1 (C&K SK-12D07-VG 4 NS PA, right angle, SPDT, non-shorting) picks 5 V or 3.3 V for U17's input. Its rating is 0.3 A at 30 V DC, above U17's 0.24 A limit. It has the same body, pins and 4 mm lever as SW2 and SW3 (OS102011MA1Q) and uses their footprint. **Do not fit an OS102011 here:** it is only rated 0.1 A. Do not use a shorting type either: it would connect +5V to +3V3 while switching.
    - Until 2026-12-27 SW1 was a C&K JS202011AQN (DPDT). **In commit a7b368e and older its pins 4 and 6 were the wrong way round, which shorted +5V to +3V3 through the switch. Do not build those revisions.**
  - SW3 (C&K OS102011MA1Q, right angle, SPDT) switches U17's EN pin (net TGT_ON): +3V3 = target supply on, GND = off. It carries no load current. With SW3 off, the target supplies itself and VTG is only sensed.
  - Both go through the electronic fuse U17 (TPS2553). R28 = 130k sets the limit to 0.18–0.24 A.
  - On overload it holds the current at the limit, switches off when it gets too hot, and restarts by itself.
  - It also switches off when the target pushes VTG above the selected voltage.
  - FAULT (open drain, 10k to 3.3 V) goes to AC6. Low means overload. It only means something with SW3 on.
- **LEDs**:
  - All LEDs are 3 mm wired (THT) LEDs since 2026-12-08.
  - D1 green: +3V3
  - D3 yellow: VTG present (from U16, also read on AD7)
  - D2 red: activity (AC7)
  - D9 green RX / D10 red TX: channel B RXLED# (BC3, pin 54) and TXLED# (BC4, pin 55). The FT2232H pulses them low in UART mode (DS_FT2232H table 3.4), so they show UPDI traffic. In MPSSE and bitbang mode BC3 / BC4 are inputs with pull-ups, so the LEDs stay off.
- **ADC input** (J8, Phoenix Contact PTSM 0,5/ 2-2,5-H THR, 2.5 mm push-in terminal; it replaced the BNC on 2026-12-27. The "ADC input protection" and "Range" blocks):
  - J8 pin 1 (+) → R34 20k → AIN_P. J8 pin 2 (−) → R35 20k → AIN_N. The ADS8661W samples AIN_P − AIN_N, and TI asks for equal source resistance on both inputs, so the negative input gets the same 20k.
  - The input is a differential pair: ADC_IN_P / ADC_IN_N before the resistors, AIN_P / AIN_N after them, net class `DIFF`, drawn red.
  - C59 / C60 1n from AIN_P / AIN_N to GND, at the ADC pins. With the resistors they limit the bandwidth to about 8 kHz in the 1:1 range and 24 kHz in the 1:3 range (calculated). Use smaller capacitors for faster signals.
  - Pin 2 is not hard-wired to GND. Fit JP3 to ground it (normal single-ended use). With JP3 open the input is differential; keep pin 2 within a few volts of GND.
  - D4 SMBJ36CA from pin 1 to GND, D5 SMBJ36CA from pin 2 to GND, and C56 / C57 10p from pin 1 / 2 to GND (user's change, 2026-12-06).
  - There are no clamps at the ADC pins any more. The ADS8661W's internal protection holds ±20 V on each pin. In the 1:3 range a 36 V input gives 12 V at the pins, and even the D4 clamp voltage stays below 20 V there. **In the 1:1 range the input must stay within ±20 V.** Above that the ADC can be damaged (SBASB35, Table 6-1).
  - Range relay K1 (Omron G6K-2F-Y, 5 V, DPDT). Off (default): its NC contacts connect R36 / R37 10k from AIN_P / AIN_N to GND → 1:3. On: divider open → 1:1.
  - The relay is driven by BCBUS1 (net RANGE, Q1 BSS138, D8 flyback, R38 10k pull-down) in MPSSE mode. R38 overrides the FTDI's 75k internal pull-up (gate about 0.4 V), so the relay stays off, in the safe 36 V range, in every other mode and before the software runs. RANGE moved from BC0 to BC1 on 2026-12-08: in UART mode (UPDI) BC0 is the TXDEN output, which would switch the relay on every transmit; BC1 has no function in UART mode.
  - Ratios, with the ADC's 1.2 MΩ (±15 %) input in the ±12.288 V range:
    - 1:3: 10k ∥ 1.2 MΩ = 9.92k → gain 9.92 / 29.92 = 0.331 → full scale about ±37 V. Input resistance about 30 kΩ per side.
    - 1:1: gain 1.2 MΩ / 1.22 MΩ = 0.984. Input resistance about 1.2 MΩ.
    - The ±15 % of the ADC's input resistance changes the 1:3 gain by about 0.1 % and the 1:1 gain by about 0.3 %. Calibrate gain and offset per range in software.
    - Dissipation at 36 V single-ended: 1.2 mA, about 29 mW in R34 and 14 mW in R36. That is fine for 0603 (0.1 W).
    - Values 20k / 10k set by the user in KiCad on 2026-12-06 (were 10k / 4k99).
  - Resistors 0.1 % thin film, 0603.
  - Keep the ADS8661W at its ±3 × VREF range (±12.288 V, RANGE_SEL); the divider ratios assume it.
- **ADC channel** (U21 ADS8661W):
  - The input range is set over SPI (RANGE_SEL register).
  - External 4.096 V reference U22 REF5040ID (SOIC-8; 0.05 %, 3 ppm/°C max), supplied from +5VA. It needs at least VOUT + 0.2 V = 4.3 V in, which the ADC's own 4.75 V minimum already covers.
    - VOUT drives REFIO. C49 10u is its load capacitor (TI allows 1–50 µF). REFCAP has C51 10u (C50 1u removed 2026-12-08).
    - VIN has 100n (C58). TI recommends 1–10 µF on VIN; C44 10u at FB4 sits on the same +5VA rail. Add one at U22 if the layout puts it far away.
    - TRIM/NR and TEMP are open. A 1 µF on TRIM/NR would halve the reference noise, but that doesn't matter at 12 bits.
    - Software: set INTREF_DIS = 1 (RANGE_SEL_REG bit 6) after power-up, so REFIO becomes an input. Until then the internal reference drives REFIO at the same nominal 4.096 V, as in TI's own connection diagram (SBASB35, Figure 6-12).
    - Cheaper option: REF5040AD (0.1 %, 8 ppm/°C), same pinout.
  - AVDD = +5VA (USB 5 V through FB4) must stay between 4.75 and 5.25 V. A weak USB port can drop below that.
  - DVDD = 3.3 V, so the SPI levels match the FT2232H.
  - SPI over channel B in MPSSE mode. SDO is high-Z while CS is high.
- **Logic analyzer** (J7, 5 pins: 4 inputs + 1 GND):
  - Path: J7 → R39–R42 100R → U20 TXU0104 → R43–R46 330R → BD1, BD5, BD6, BD7.
  - Slide switch SW2 (C&K OS102011MA1Q, right angle) sets the input side of U20 (VCCA): A = VTG (target logic), C = 3.3 V.
  - U20 OE = LA_REQ (BD4) AND NOT UPDI_EN (U19, U11B). R33 pulls LA_REQ low, so the LA outputs are off by default.
  - R43 limits the current if U20 and the FT2232H ever drive BD1 at the same time.
- **Channel B interlock**:
  - UPDI_EN = NOT RTS# (BD2) AND CS (BD3); U11A, U18. It switches on U8 (UPDI driver and receiver).
  - R32 pulls BD2 up and R31 pulls BD3 up. In MPSSE (ADC) and bitbang (LA) mode both are high or idle high, so UPDI_EN stays low.
  - In UART mode BD3 is the CTS# input, which R31 holds high, and RTS# goes low when the port is opened.

### Pin use

| FT2232H | Net | Function |
|---|---|---|
| AD0 | TCK_O | TCK / SCK / SWCLK / TPICLK |
| AD1 | TDI_O | TDI / MOSI (U5); SWDIO out over 1k (U6); TPIDATA / PGD out over 1k (U7) |
| AD2 | TDO_I | TDO / MISO (U5), SWDIO in (U6) or TPIDATA / PGD in (U7): enable only one chip |
| AD3 | TMS_O | TMS |
| AD4 | RST_O | RESET level |
| AD5 | RST_OE | RESET driver on (low = released, high-Z) |
| AD6 | JTAG_EN | U5 on: JTAG / ISP (10k pull-down) |
| AD7 | VTG_OK | target voltage present (input) |
| AC0 | SWD_EN | U6 on: SWD (10k pull-down) |
| AC1 | TPI_EN | U7 on: TPI (10k pull-down) |
| AC2 … AC5 | – | free (not connected) |
| AC6 | VTG_FAULT | target supply fuse tripped (input, low = overload) |
| AC7 | LED_ACT | red LED, high = on |
| BD0 | B_TXD_SCLK | UART: UPDI TX (via U8 and 1k); MPSSE: ADC SCLK |
| BD1 | B_RXD_SDI | UART: UPDI RX (U8); MPSSE: ADC SDI; bitbang: LA0 |
| BD2 | B_RTS_SDO | UART: RTS#, low = UPDI on; MPSSE: ADC SDO (10k pull-up) |
| BD3 | ADC_CS | MPSSE: ADC CS (10k pull-up); UART: CTS#, must stay high for UPDI |
| BD4 | LA_REQ | bitbang: output high = LA translator on (10k pull-down); keep low otherwise |
| BD5 / BD6 / BD7 | LA1 / LA2 / LA3 | bitbang: LA inputs |
| BC1 | RANGE | MPSSE (GPIOH1): high = relay K1 on = ADC range 1:1 (±12.3 V); low / input = 1:3 (±37 V) |
| BC3 / BC4 | – | UART mode: RXLED# / TXLED#, D9 green RX / D10 red TX (keep them as inputs in MPSSE mode) |

Target nets:
- T_TCK
- T_TDI
- T_TMS (= SWDIO)
- T_TDO (= MISO, SWO, UPDI, TPIDATA)
- T_RST

## Software setup (untested drafts, not checked on hardware)

On Windows, channel A (interface 0) needs the WinUSB driver (Zadig) for OpenOCD and avrdude. Channel B stays on the FTDI VCP driver and shows up as a COM port for UPDI.

### avrdude (`avrdude.conf` or `~/.avrduderc`)

```
programmer
  id         = "ftdidbg";
  desc       = "FtdiDebugger ISP (FT2232H channel A)";
  type       = "avrftdi";
  prog_modes = PM_ISP;
  connection_type = usb;
  usbvid     = 0x0403;
  usbpid     = 0x6010;
  usbdev     = "A";
  reset      = 4;
  sck        = 0;
  sdo        = 1;
  sdi        = 2;
  buff       = 5, 6;           # RST_OE, JTAG_EN (U5)
  pgmled     = 15;
;

programmer
  id         = "ftdidbg-tpi";
  desc       = "FtdiDebugger TPI (FT2232H channel A)";
  type       = "avrftdi";
  prog_modes = PM_TPI;
  connection_type = usb;
  usbvid     = 0x0403;
  usbpid     = 0x6010;
  usbdev     = "A";
  reset      = 4;
  sck        = 0;
  sdo        = 1;
  sdi        = 2;
  buff       = 5, 9;           # RST_OE, TPI_EN (U7: TPIDATA out over 1k, in direct)
  pgmled     = 15;
;
```

UPDI over channel B: `avrdude -c serialupdi -p <part> -P COMx`.
- The UPDI driver is on while RTS# is low, which pyserial and avrdude normally do when they open the port.
- If the target does not answer, try `-x rtsdtr=low` or `-x rtsdtr=high`.
- DTR# (BD4) may go high in UART mode. That is harmless: the LA translator stays off while UPDI_EN is high.

### ADC and logic analyzer (channel B, needs your own software)

Both need channel B on the D2XX or libftdi driver instead of the VCP COM port. Switch the driver or use the FTDI combined driver.

- ADC: set MPSSE mode with BD0, BD1, BD3 as outputs and BD4 as an output held low. BC1 (GPIOH1) selects the range: high = 1:1, low = 1:3; wait for the relay to settle (a few ms, see the G6K data) before sampling. After power-up the ADS8661W talks SPI-00 (CPOL 0, CPHA 0, SBASB35 section on SDI_CTL_REG). Keep CS high between frames. The MPSSE clock tops out at 30 MHz, and USB and command overhead limit the sample rate well below 1.25 MSPS.
- Logic analyzer: async bitbang (`FT_SetBitMode(0x10, 0x01)`), BD4 as the only output, set high. Every read gives one byte; bit 1 = LA0 and bits 5..7 = LA1..LA3. The bitbang rate is set by the baud rate and is limited by USB; I have not measured it.

### OpenOCD

Common part:

```
adapter driver ftdi
ftdi vid_pid 0x0403 0x6010
ftdi channel 0
adapter speed 1000
ftdi layout_signal nSRST -data 0x0010 -oe 0x0020
ftdi layout_signal LED -data 0x8000
reset_config srst_only srst_open_drain
```

JTAG:

```
ftdi layout_init 0x0058 0xBF7B      ;# JTAG_EN (U5) on, TMS high, reset released
transport select jtag
```

SWD:

```
ftdi layout_init 0x0110 0xBF7B      ;# SWD_EN (U6) on, U5 off, reset released
ftdi layout_signal SWD_EN -data 0x0100
transport select swd
# SWDIO: AD1 drives it over 1k, AD2 reads it (resistor wiring, no SWDIO_OE)
```

## Not covered

- PDI (XMEGA): there is no PDI clock on the RESET pin from the MPSSE clock.
- debugWIRE: there is no UART path on RESET.
- aWire.
- High-voltage UPDI (12 V).

## Status

- ERC 0 / 0. The netlist was checked net by net.
- PCB routed (see below). Nothing has been built or tested.

## PCB

`FtdiDebugger.kicad_pcb`, 100 × 86 mm, 4 layers, all parts on the top side. Placed and routed again on 2026-12-27.
- **Outline:** a 100 × 86 mm rectangle with a concave quarter circle R5.5 cut out of every corner (centred on the corner).
- **Mounting:** 4 × M3 (H1–H4), plated, with 2 mm copper clearance around each hole. All four are 9 mm from the back or front edge and 4.5 mm from the side (x 9 / 91, y 4.5 / 81.5), so they are symmetric around the centre of the board.
- **Layers:** F.Cu signals. In1.Cu is a solid ground plane. In2.Cu and B.Cu carry signals and supplies. Free copper on F, In2 and B is filled with ground.
- **Case:** planned with 3 mm walls. J1, J7 and J8 reach into the wall; the figures below assume that the wall touches the board edge. The case in `Mechanical` has 0.3 mm of play there, so everything sits 0.3 mm deeper.
- **Back edge (x = 0):** USB-C J1 in the middle (y 43), mouth 1 mm past the edge. With a 3 mm wall it is 2 mm behind the outside, so the opening must be large enough for the body of the plug. LEDs at the edge: D1 (+3V3) and D2 (activity) above it, D3 (VTG), D9 (RX) and D10 (TX) below it.
- **Front edge (x = 100):**
  - ADC terminal J8 near the top corner. The wire side is 1.6 mm past the edge; that is the limit, because its front pads are 0.3 mm from the edge. The case wall is thinner around it. + is the lower pin, − the upper one; both are marked.
  - LA header J7 at y 37 (moved 9 mm up on 2026-12-27), about 10 mm from the ADC terminal; the only right-angle pin header. Its pins end 2.5 mm past the edge, 0.5 mm inside the outer face of a 3 mm wall, so the plug goes through the wall opening. R39–R42 sit between J3 and J7; keep the board between J7's body and the edge free for the plug.
- **Target headers:** upright, all below the analog corner, so no target signal crosses it: J3 ISP and J2 JTAG in one line at x 84, to the right of them J5 UPDI and J4 Cortex below the LA header. J5 moved there from above J3 on 2026-12-27: its data pin is on T_TDO, so the branch is shorter, and VTG and T_TDO no longer run towards the analog corner.
- **Analog input:** J8, C56 / C57, D5, D4, JP3, R34 / R35, K1 and U21 sit in line. Both tracks run from pad to pad on F.Cu, without branches or vias, and side by side (0.25 mm) from K1 on. They are laid by hand (`ANALOG_PATHS` in `gen_pcb.py`), and no other F.Cu track crosses them.
- **USB pair:** U2 to U1 side by side on F.Cu without vias, D+ around C61. No 90 Ω impedance control.
- **Decoupling:** every 100n sits 0.55 to 0.8 mm from its supply pin. The supply reaches the capacitor pad first, then the pin.
- **Bottom side edge (y = 86):** the right-angle slide switches, from left to right:
  - SW1, target supply: left 5 V, right 3.3 V
  - SW3, target supply: left on, right off
  - SW2, logic analyzer level: left VTG, right 3.3 V
  - These sides assume the lever closes the contact on its own side. The C&K data sheet drawing for the SK series (SW1) suggests that. The OS data sheet (SW2, SW3) could not be downloaded, so check with a meter.
  - All three bodies are flush with the edge, and all three levers stand 4 mm past it.
- **Rules** (general design rules, also in `FtdiDebugger.kicad_dru`):
  - Spacing 0.2 mm, signals 0.2 mm, copper 0.2 mm from the outline, vias 0.6 / 0.3 mm. GND vias connect fully, GND pads through thermal spokes.
  - Supplies are up to 1 mm wide. They get narrower at small pads and where neighbours leave no room (0.2 mm at the FT2232HL's pins).
- **3D models and footprints made for this project** (`FtdiDebugger.3dshapes`, `FtdiDebugger.pretty`), because KiCad has none or a wrong one:
  - J8: body modelled from the dimensional drawing and photo in Phoenix Contact's data sheet for 1770885 (`tools/ptsm_model.py`), 5.5 × 10 × 5 mm. It is not Phoenix Contact's own CAD file. Openings and springs have no dimensions in the drawing and are measured from it.
  - J8's footprint has KiCad's pads, except that the two front pads are 1.8 mm long instead of 3 mm, to keep 0.3 mm to the board edge. It has the outline from that drawing: KiCad's own outline is 7.2 mm wide, the real housing 5.5 mm.
  - J4: simple body from the data sheet dimensions, footprint from Samtec's land pattern.
  - SW1 shows KiCad's model of the OS102011, which has the same dimensions.
- **How it was routed:** `tools/gen_pcb.py`: hand-placed parts, analog and USB pairs and capacitor-to-pin tracks first, then Freerouting 2.1 for the rest and `tools/close_open.py` for the connections it leaves open. After that every track is made to leave its pad straight (`tools/pad_exits.py`), the supplies are widened, the ground is filled and the reference texts are moved to free places (`tools/silk_labels.py`). Running it again does not give this exact board.
- **DRC:** 0 errors, 0 unconnected, schematic parity clean. The silkscreen warnings left are connector outlines at the board edge and over J4's locating holes.
- `FtdiDebugger.kicad_pcb.bak-before-case`: the board with R10 corners, the holes at x 15 / 75, and J1, J7 and J8 not yet moved out for the case wall.
- `FtdiDebugger.kicad_pcb.bak-before-updi`: the board with the UPDI header above the ISP header.
- `FtdiDebugger.kicad_pcb.bak-before-la`: the board with the LA header 9 mm further down.
- `*.bak-before-sw1`: schematic, board and project file with the JS202011 as SW1.
- `FtdiDebugger.kicad_pcb.bak-before-outline`, `FtdiDebugger.kicad_pro.bak-before-outline`: the board (eleven TXU0101, square corners) and project file before 2026-12-08.
- `FtdiDebugger.kicad_sch.bak-before-quad`, `FtdiDebugger.kicad_sym.bak-before-quad`: schematic and symbols with the eleven TXU0101.
- `FtdiDebugger.kicad_pcb.bak-before-angled`: an older board with straight headers.
- `FtdiDebugger.kicad_pro.bak-before-pcb`: the project file before the board's rules and net classes were merged in.

## Case

`Mechanical/FtdiDebugger_case.obj` is a SimpleCAD project with two printed parts, case and lid, lying side by side, and the assembly "FtdiDebugger" with the board in it. Closed it measures 106.6 × 92.6 × 18.1 mm; walls, floor and lid are 3 mm thick. Not printed yet.

- **Assembly:** the board drops in from above onto four standoffs (4 × M3 × 6, screwed into 2.5 mm holes in the plastic). The lid is held by 4 × M3 × 12 countersunk screws in the corner posts, which stand in the corner cut-outs of the board.
- **Lid:** openings for J2, J3, J4, J5 and JP3, and five 3.6 mm holes for the LEDs. The box headers J2 and J3 end 0.4 mm below the top of the lid.
- **USB-C:** 13 × 7 mm opening for the body of the plug.
- **ADC terminal:** the wall has a pocket around J8 and is 1.3 mm thick there, so the terminal is flush with the bottom of the pocket.
- **Logic analyzer:** 14 × 3.9 mm opening for a 5-pin plug. The pin tips are 0.8 mm inside the outer face.
- **Switches:** each lever stands in a pocket where the wall is 1 mm thick, so 2.7 mm of the lever can be reached.
- **Printing:** no supports needed. Case with the floor on the bed, lid with its outside on the bed (the STL files are already turned that way).
- **Files:** `case.stl` / `.step`, `lid.stl` / `.step`, `FtdiDebugger_board.step` (3D model of the board, exported from KiCad). `make_case.py` builds everything again from the dimensions at its top (Python 3.13 and SimpleCAD). An existing project file is renamed, not overwritten. After a change of the board, export the STEP file again first.

## Files

- `tools/gen_pcb.py`: places and routes the board (KiCad's Python, Freerouting).
- `tools/pad_exits.py`: straightens the pad exits after routing; `gen_pcb.py` runs it.
- `tools/close_open.py`: routes what Freerouting leaves open, moving other tracks if needed; `gen_pcb.py` runs it.
- `tools/silk_labels.py`: moves the reference texts to free places; `gen_pcb.py` runs it.
- `FtdiDebugger.pretty`, `FtdiDebugger.3dshapes`, `fp-lib-table`: footprints and 3D bodies of J4 and J8.
- `tools/ptsm_model.py`: builds the 3D body of J8 (needs cadquery).
- `tools/gen_library.py`: writes `FtdiDebugger.kicad_sym` (TXU0101, TXU0104 / TXU0204 / TXU0304, TPS2553, ADS8661W and the VTG / +5VA power symbols).
- `tools/gen_schematic.py`: writes the schematic. The core `tools/sch_core.py` and `tools/sexpr.py` are copied from PowerControl.
- Running the generators overwrites the KiCad files, so edits made in KiCad are lost.
- Since 2026-12-06 the schematic is also edited in KiCad. The generator has been brought level with those edits (the netlists match), but the drawing differs in places. Don't regenerate over the KiCad file; edit it in place.
- `FtdiDebugger.kicad_sch.bak-before-REF5040`: the KiCad-saved file from just before the REF5040 was added.
- `FtdiDebugger.kicad_sch.bak-1559`: the KiCad-saved file of 2026-12-06 15:59 (20k / 10k divider, C45 removed). It was saved from a copy opened before the REF5040 went in, so it has no U22 / C58. The current file is this one with the ADC block put back.
