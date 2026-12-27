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
| PIC ICSP, LVP only (J9) | PIC16F1, PIC18 Q/K, PIC24/dsPIC33, PIC32 with LVP on | A, MPSSE | own software (programming only, no debugging) |
| ADC, 1 channel (BNC, ±12.3 V or ±37 V by relay) | ADS8661W, 12 bit, 1.25 MSPS | B, MPSSE | own software (SPI) |
| Logic analyzer, 4 bit | VTG or 3.3 V logic | B, async bitbang | own software / sigrok `ftdi-la` (untried) |

Channel B does one of the three (UPDI, ADC, logic analyzer) at a time; the software picks the mode.

## Circuit

- **Parts**: single 0603 resistors only, no resistor networks. Every 100n is a 0603, 100 nF 50 V ceramic (hidden symbol field `Voltage` = 50V, so it shows up in the BOM). Other ceramics are 50 V as well (title block).
- **USB-C**: 5k1 CC pull-downs, USBLC6-2SC6 ESD protection, VBUS through a ferrite to +5V.
- **Power**: an LP38690DT-3.3 makes +3V3 (TO-252, 1 A, 0.45 V dropout, so it holds 3.3 V at USB's lowest voltage). The tab is GND: give it a copper area. The FT2232H's internal regulator makes +1V8 for VCORE.
- **FT2232HL**: 12 MHz crystal and a 93LC56B EEPROM, for names and serial numbers via FT_PROG. VPHY and VPLL are fed through ferrites with 4u7 + 100n.
- **Target side**: one 4-channel fixed-direction translator per mode (changed 2026-12-08 from eleven TXU0101). The FTDI side (VCCA) runs at 3.3 V; the target side (VCCB) runs from **VTG** (1.65 to 5.5 V).
  - A TXU0x04 has one OE for all four channels, so the chips are split by mode, not by signal:

    | Chip | Mode | Enable | To the target | From the target |
    |---|---|---|---|---|
    | U5 TXU0304 | JTAG, ISP | JTAG_EN (AD6) | TCK, TDI, TMS (22R each) | TDO / MISO → AD2 |
    | U6 TXU0204 | SWD | SWD_EN (AC0) | SWCLK (22R); SWDIO = AD1 over 1k | SWDIO → AD2 |
    | U7 TXU0204 | TPI, PIC ICSP | TPI_EN (AC1) | TPICLK / PGC (22R); TPIDATA / PGD = AD1 over 1k onto the MISO pin | TPIDATA / PGD → AD2 |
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
  - J3: AVR ISP 6-pin
  - J4: Cortex Debug 10-pin, 1.27 mm (SAM)
  - J5: UPDI 3-pin (1 VTG, 2 UPDI, 3 GND)
  - J9: Microchip 8-pin SIL, 2.54 mm, the pinout of PICkit 4/5, MPLAB Snap and ICD 5 (PICkit 5 user guide DS50003525, section 3.3.1). Targets made for those tools plug in directly.
    - Pins: 1 MCLR (PIC) / reset (SAM SWD), 2 VTG, 3 GND, 4 PGD / TDO / SWO / MISO / UPDI / TPIDATA, 5 PGC / TCK / SWCLK / SCK, 6 AVR RESET, 7 TDI / MOSI, 8 TMS / SWDIO.
    - Pins 1 and 6 are both T_RST, so the right reset pin is driven whichever one the target uses.
    - PIC programming works through the existing drivers: PGC on T_TCK, PGD out and in over U7 (like TPIDATA), MCLR from U9. It is low-voltage programming only (LVP, no VPP). Parts with LVP turned off, and older PICs that need high voltage, can't be programmed.
    - PIC programming needs our own software; nothing ready-made drives an FT2232H for ICSP. PIC debugging is not possible, because Microchip has not published the protocol.
    - Old PICkit 3-style targets that use pin 6 as PGM (LVP enable) would see the reset signal there. Those parts aren't supported.
    - I took the AVR JTAG and SAM SWD pins from their own tables in the guide. The others (UPDI, ISP, TPI, PDI, debugWIRE) come from the combined table, which could only be read partly; check them against the guide before the layout.
- **Target supply** (slide switches since 2026-12-08):
  - SW1 (C&K JS202011CQN, DPDT, both poles in parallel) picks 5 V or 3.3 V for U17's input. Its rating is 0.3 A at 6 V DC, above U17's 0.24 A limit. The small OS-series slide switches are only rated 0.1 A, which is why a single 3-position switch was not used.
  - SW3 (C&K OS102011, SPDT) switches U17's EN pin (net TGT_ON): +3V3 = target supply on, GND = off. It carries no load current. With SW3 off, the target supplies itself and VTG is only sensed.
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
- **ADC input** (J8 BNC, the "ADC input protection" and "Range" blocks):
  - BNC centre → R34 20k → AIN_P. BNC shield → R35 20k → AIN_M. The ADS8661W samples AIN_P − AIN_M, and TI asks for equal source resistance on both inputs, so the shield path gets the same 20k.
  - The shield is not hard-wired to GND. Fit JP3 to ground it (normal single-ended use). With JP3 open the input is differential; keep the shield within a few volts of GND.
  - D4 SMBJ36CA from the centre to GND, D5 SMBJ36CA from the shield to GND, and C56 / C57 10p from centre / shield to GND (user's change, 2026-12-06).
  - There are no clamps at the ADC pins any more. The ADS8661W's internal protection holds ±20 V on each pin. In the 1:3 range a 36 V input gives 12 V at the pins, and even the D4 clamp voltage stays below 20 V there. **In the 1:1 range the input must stay within ±20 V.** Above that the ADC can be damaged (SBASB35, Table 6-1).
  - Range relay K1 (Omron G6K-2F-Y, 5 V, DPDT). Off (default): its NC contacts connect R36 / R37 10k from AIN_P / AIN_M to GND → 1:3. On: divider open → 1:1.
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
  - Slide switch SW2 (C&K OS102011) sets the input side of U20 (VCCA): A = VTG (target logic), C = 3.3 V.
  - U20 OE = LA_REQ (BD4) AND NOT UPDI_EN (U19, U11B). R33 pulls LA_REQ low, so the LA outputs are off by default.
  - R43 limits the current if U20 and the FT2232H ever drive BD1 at the same time.
- **Channel B interlock**:
  - UPDI_EN = NOT RTS# (BD2) AND CS (BD3); U11A, U18. It switches on U8 (UPDI driver and receiver).
  - R32 pulls BD2 up and R31 pulls BD3 up. In MPSSE (ADC) and bitbang (LA) mode both are high or idle high, so UPDI_EN stays low.
  - In UART mode BD3 is the CTS# input, which R31 holds high, and RTS# goes low when the port is opened.

### Pin use

| FT2232H | Net | Function |
|---|---|---|
| AD0 | TCK_O | TCK / SCK / SWCLK / TPICLK / PGC |
| AD1 | TDI_O | TDI / MOSI (U5); SWDIO out over 1k (U6); TPIDATA / PGD out over 1k (U7) |
| AD2 | TDO_I | TDO / MISO (U5), SWDIO in (U6) or TPIDATA / PGD in (U7): enable only one chip |
| AD3 | TMS_O | TMS |
| AD4 | RST_O | RESET level |
| AD5 | RST_OE | RESET driver on (low = released, high-Z) |
| AD6 | JTAG_EN | U5 on: JTAG / ISP (10k pull-down) |
| AD7 | VTG_OK | target voltage present (input) |
| AC0 | SWD_EN | U6 on: SWD (10k pull-down) |
| AC1 | TPI_EN | U7 on: TPI / PIC ICSP (10k pull-down) |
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

`FtdiDebugger.kicad_pcb`, 100 × 86 mm, 4 layers, all parts on the top side. Rebuilt from the schematic on 2026-12-08 (per-mode translators, single 0603 resistors, slide switches, 3 mm THT LEDs, new outline).
- **Outline:** a 100 × 86 mm rectangle with a concave quarter circle R10 cut out of every corner (centred on the corner).
- **Mounting:** 4 × M3 (H1–H4), plated, with 2 mm copper clearance around each hole. Back holes at x 15, front holes at x 80, so they are 20 mm from the front edge; all at y 4.5 / 81.5.
- **Layers:** F.Cu signals. In1.Cu is a solid ground plane. In2.Cu and B.Cu carry signals and supplies. Free copper on F, In2 and B is filled with ground.
- **Back edge (x = 0):**
  - USB-C J1 in the middle (y 43), mouth flush with the edge. The USBLC6 and the FT2232HL sit right behind it.
  - D1 (green, +3V3) and D2 (red, activity) above the USB-C, at the edge.
  - D3 (yellow, VTG), D9 (RX) and D10 (TX) below the USB-C, at the edge. They were moved there from the middle because their THT pads blocked the FT2232HL's fan-out.
  - The LP38690 is below the LEDs.
- **Front edge (x = 100), top to bottom:**
  - BNC J8 at y 21.5, moved towards the middle. The body front is on the edge; the nut and barrel stick out.
  - LA header J7, the only right-angle header (KiCad `PinHeader_1x05_P2.54mm_Horizontal`). The plastic body sits on the edge and the pins stick out about 6 mm.
  - Outer column: J9 Microchip and J5 UPDI, both upright.
  - Inner column: J2 AVR JTAG, J3 ISP and J4 Cortex, all upright.
- **Middle:**
  - The ADC, reference and range relay are at the top.
  - The four TSSOP-14 translators U5–U8 (TXU0304 / TXU0204) are in a 2 × 2 grid. U9, U16 and the LA translator U20 sit next to them.
- **Switches (placed by the placer, not at an edge):** SW1 5V / 3V3 at about (56, 73), SW3 target supply on / off at about (66, 78), SW2 LA VTG / 3V3 at about (73, 39). Move them in KiCad if the housing needs them at an edge.
- **Rules:** clearance 0.15 mm (the FT2232HL has 0.5 mm pitch). Tracks 0.2 mm for signals, 0.3 mm for +3V3 / +1V8 / GND, 0.4 mm for +5V / VBUS / VTG / +5VA. Vias 0.6 / 0.3 mm.
- **Ground vias:** most ground pads have a short track and a via into the In1 plane. The ADC's thermal pad has 4 vias in the pad.
- **How it was routed:**
  - Freerouting 2.1 (`tools/gen_pcb.py`, 12 min), then a second 5 min Freerouting run (scratch script) on the 4 connections left open.
  - J1's two shield pads have a solid zone connection. With thermal spokes, one of them only reached an isolated F.Cu island. The pads are plated through and on the In1 plane either way.
  - Running `tools/gen_pcb.py` again does not give this exact board.
  - DRC: 0 errors, 0 unconnected, schematic parity clean. Only silkscreen warnings remain (reference texts overlapping); tidy them in KiCad if you want them readable.
- **Not checked:**
  - The USB pair is routed as two ordinary tracks, with no 90 Ω impedance control. It is short (J1 → U2 → U1, about 13 mm). Its lengths were not measured again after the reroute.
  - Freerouting leaves some tracks at 45° from pads.
- `FtdiDebugger.kicad_pcb.bak-before-outline`, `FtdiDebugger.kicad_pro.bak-before-outline`: the board (eleven TXU0101, square corners) and project file before 2026-12-08.
- `FtdiDebugger.kicad_sch.bak-before-quad`, `FtdiDebugger.kicad_sym.bak-before-quad`: schematic and symbols with the eleven TXU0101.
- `FtdiDebugger.kicad_pcb.bak-before-angled`: an older board with straight headers.
- `FtdiDebugger.kicad_pro.bak-before-pcb`: the project file before the board's rules and net classes were merged in.

## Files

- `tools/gen_library.py`: writes `FtdiDebugger.kicad_sym` (TXU0101, TXU0104 / TXU0204 / TXU0304, TPS2553, ADS8661W and the VTG / +5VA power symbols).
- `tools/gen_schematic.py`: writes the schematic. The core `tools/sch_core.py` and `tools/sexpr.py` are copied from PowerControl.
- Running the generators overwrites the KiCad files, so edits made in KiCad are lost.
- Since 2026-12-06 the schematic is also edited in KiCad. The generator has been brought level with those edits (the netlists match), but the drawing differs in places. Don't regenerate over the KiCad file; edit it in place.
- `FtdiDebugger.kicad_sch.bak-before-REF5040`: the KiCad-saved file from just before the REF5040 was added.
- `FtdiDebugger.kicad_sch.bak-1559`: the KiCad-saved file of 2026-12-06 15:59 (20k / 10k divider, C45 removed). It was saved from a copy opened before the REF5040 went in, so it has no U22 / C58. The current file is this one with the ADC block put back.
