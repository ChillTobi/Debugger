"""Generates FtdiDebugger.kicad_sch (2026-12-06): FT2232HL USB debugger / programmer for AVR and SAM.

Channel A (MPSSE): JTAG (AVR, SAM), SWD (SAM), ISP and TPI (AVR).  Channel B (UART): UPDI.
Target side (VTG, 1.65 ... 5.5 V) over one 4-channel translator per mode (user's request 2026-12-08):
U5 TXU0304 JTAG / ISP, U6 TXU0204 SWD, U7 TXU0204 TPI, U8 TXU0204 UPDI; reset (U9) and VTG detect
(U16) keep a TXU0101.  Each mode chip has one OE; only one of JTAG_EN / SWD_EN / TPI_EN may be high.

Drawing style (user's rule from PowerControl): the parts of a block are joined by wires, net labels only
between blocks; power symbols everywhere.  Parts (user's rules): single 0603 resistors, no networks;
100n capacitors 0603, 50 V (hidden field Voltage).

Run:   python tools/gen_library.py      (project symbols TXU0101, TXU0x04, VTG)
       python tools/gen_schematic.py
"""
import os, sys, json

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sch_core as gs
from sexpr import S

ROOT = gs.ROOT
PROJECT = gs.PROJECT


class Part(gs.Part):
    mirror = False

    def pin(self, number):
        """KiCad rotates first, then mirrors (mirror y: x -> -x, mirror x: y -> -y, around the symbol origin)."""
        px, py, _ = self._pins[str(number)]
        dx, dy = {0: (px, -py), 90: (-py, -px), 180: (-px, py), 270: (py, px)}[self.rot]
        if self.mirror == 'y':
            dx = -dx
        elif self.mirror == 'x':
            dy = -dy
        return (gs.r(self.x + dx), gs.r(self.y + dy))


s = gs.Schematic()
G = 2.54

# footprints
R0603 = 'Resistor_SMD:R_0603_1608Metric'
C0603 = 'Capacitor_SMD:C_0603_1608Metric'
C0805 = 'Capacitor_SMD:C_0805_2012Metric'
FB0603 = 'Inductor_SMD:L_0603_1608Metric'
LED0603 = 'LED_SMD:LED_0603_1608Metric'
LED3MM = 'LED_THT:LED_D3.0mm'          # wired 3 mm LEDs (user, 2026-12-08)
# right-angle slide switches at the board's side edge (user, 2026-12-27)
SW_SPDT_FP = 'Button_Switch_THT:SW_Slide_SPDT_Angled_CK_OS102011MA1Q'
SW_DPDT_FP = 'Button_Switch_THT:SW_CK_JS202011AQN_DPDT_Angled'
IDC6 = 'Connector_IDC:IDC-Header_2x03_P2.54mm_Vertical'
CORTEX_FP = PROJECT + ':Samtec_SHF-105-01-L-D-SM-LC_2x05_P1.27mm_Vertical'
PTSM2_FP = 'TerminalBlock_Phoenix:TerminalBlock_Phoenix_PTSM-0,5-2-2.5-H-THR_1x02_P2.50mm_Horizontal'
SOT236 = 'Package_TO_SOT_SMD:SOT-23-6'
SOT235 = 'Package_TO_SOT_SMD:SOT-23-5'


def snap(v):
    return gs.r(round(v / 1.27) * 1.27)


def place(lib_id, ref, value, x, y, rot=0, fp='', mirror=False, **kw):
    if lib_id == 'Device:C' and value == '100n':
        kw['extra'] = dict(kw.get('extra') or {}, Voltage='50V')     # user's rule: 100n = 0603, 100 nF 50 V
    part = s.place(lib_id, ref, value, x, y, rot, fp=fp, **kw)
    fixed = Part(ref, lib_id, part.x, part.y, rot, part._pins, part.unit)
    if mirror:
        node = s.items[-1]
        k = next(i for i, it in enumerate(node) if isinstance(it, list) and it and it[0] == S('at'))
        node.insert(k + 1, [S('mirror'), S(mirror)])
        fixed.mirror = mirror
        n = len([1 for (_, _, u) in part._pins.values() if u in (0, part.unit)])
        del s.pin_points[-n:]
        for number, (_, _, u) in part._pins.items():
            if u in (0, part.unit):
                s.pin_points.append(fixed.pin(number))
    s.parts[(ref, part.unit)] = fixed
    return fixed


def two(lib_id, ref, value, a, b, fp, fields=None, **kw):
    """Two-pin part between the points a (pin 1 side) and b (pin 2 side) on one line; wires fill the rest."""
    pins = s.lib.pins(lib_id)
    vertical = abs(a[0] - b[0]) < 1e-6
    assert vertical or abs(a[1] - b[1]) < 1e-6, (ref, a, b)
    for rot in (0, 90, 180, 270):
        p = Part('', lib_id, 0, 0, rot, pins, 1)
        p1, p2 = p.pin('1'), p.pin('2')
        if vertical and p1[0] == p2[0] and (p2[1] > p1[1]) == (b[1] > a[1]):
            break
        if not vertical and p1[1] == p2[1] and (p2[0] > p1[0]) == (b[0] > a[0]):
            break
    else:
        raise AssertionError(ref)
    span = abs(p2[0] - p1[0]) + abs(p2[1] - p1[1])
    assert abs(b[0] - a[0]) + abs(b[1] - a[1]) >= span - 1e-6, (ref, 'too short')
    mx, my = (a[0] + b[0]) / 2 - (p1[0] + p2[0]) / 2, (a[1] + b[1]) / 2 - (p1[1] + p2[1]) / 2
    cx, cy = (a[0], snap(my)) if vertical else (snap(mx), a[1])
    if fields is None:
        fields = 'right' if vertical else 'top'
    part = place(lib_id, ref, value, cx, cy, rot, fp, fields=fields, **kw)
    W(a, part.pin('1'))
    W(part.pin('2'), b)
    return part


def W(*points):
    return s.wire(*points)


def pwr(name, pos, direction=None):
    """Power symbol at pos; direction: where the symbol points (default down for GND, up otherwise)."""
    if direction is None:
        direction = 'down' if name == 'GND' else 'up'
    base = 'down' if name == 'GND' else 'up'
    order = ['up', 'left', 'down', 'right']
    rot = ((order.index(direction) - order.index(base)) % 4) * 90
    text = {'up': (0, -3.6), 'down': (0, 4.2), 'left': (-5.0, 0), 'right': (5.0, 0)}[direction]
    s.power_count += 1
    lib = PROJECT + ':' if name in ('VTG', '+5VA') else 'power:'
    return place(lib + name, '#PWR%03d' % s.power_count, name, pos[0], pos[1], rot, fields='none', bom=False,
                 val_at=text)


def lab(name, pos, direction='right'):
    s.label(name, pos, {'right': 0, 'left': 180, 'up': 90, 'down': 270}[direction])


def nc(pos):
    s.nc(pos)


def flag(pos, direction='up'):
    s.flag_count += 1
    rot = {'up': 0, 'down': 180}[direction]
    place('power:PWR_FLAG', '#FLG%02d' % s.flag_count, 'PWR_FLAG', pos[0], pos[1], rot, fields='none', bom=False,
          val_at=(0, -4.9) if direction == 'up' else (0, 4.9))


def cap_down(ref, value, top, fp=C0603, **kw):
    part = two('Device:C', ref, value, top, (top[0], top[1] + 7.62), fp, **kw)
    pwr('GND', part.pin('2'))
    return part


class Counter:
    def __init__(self, prefix, start):
        self.prefix, self.n = prefix, start

    def __call__(self):
        ref = '%s%d' % (self.prefix, self.n)
        self.n += 1
        return ref


Rn, Cn, Dn = Counter('R', 1), Counter('C', 1), Counter('D', 1)


# ====================================================================== 1  3.3 V regulator
def block_power():
    s.frame(15, 10, 215, 62, 'Supply: USB 5 V -> 3.3 V')
    # LP38690DT-3.3 (TI SNVS322M): TO-252, 1 OUT, tab GND, 3 IN; same pinout as KiCad's LP38693DT symbol
    u = place('Regulator_Linear:LP38693DT-3.3', 'U3', 'LP38690DT-3.3', 76.2, 35.56,
              fp='Package_TO_SOT_SMD:TO-252-2', fields='none', ref_at=(-3.0, -6.0), val_at=(13.0, 13.0),
              extra={'MPN': 'LP38690DT-3.3/NOPB'})
    pwr('+5V', (30.48, 33.02))
    W((30.48, 33.02), u.pin('3'))
    cap_down(Cn(), '1u', (45.72, 33.02), C0805)
    pwr('GND', u.pin('2'))
    W(u.pin('1'), (129.54, 33.02))
    cap_down(Cn(), '1u', (93.98, 33.02), C0805)
    pwr('+3V3', (129.54, 33.02))
    two('Device:R', Rn(), '1k', (111.76, 33.02), (111.76, 43.18), R0603)
    d = two('Device:LED', Dn(), 'green', (111.76, 55.88), (111.76, 45.72), LED3MM)
    W((111.76, 43.18), (111.76, 45.72))
    pwr('GND', (111.76, 55.88))
    s.text('LP38690: 1 A, 0.45 V dropout, TO-252 tab = GND (copper area);\n'
           'FT2232H about 70 mA, the rest is for a target supplied over SW1 / U17',
           140.0, 40.0, size=1.0)


# ====================================================================== 2  USB-C and FT2232HL
def block_ftdi():
    dy = -76.2
    T = lambda x, y: (gs.r(x), gs.r(y + dy))
    s.frame(15, 66, 215, 300, 'USB-C, FT2232HL')
    # ---- USB-C receptacle (same arrangement as PowerControl rev 3)
    j = place('Connector:USB_C_Receptacle_USB2.0_16P', 'J1', 'USB-C', *T(33.02, 231.14),
              fp='Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal', fields='none',
              ref_at=(-7.6, -27.5), val_at=(-1.5, -27.5))
    nc(j.pin('A8')); nc(j.pin('B8'))
    pwr('GND', j.pin('A1')); pwr('GND', j.pin('SH'))
    u = place('Power_Protection:USBLC6-2SC6', 'U2', 'USBLC6-2SC6', *T(81.28, 228.6), fp=SOT236,
              fields='none', ref_at=(-3.0, -9.0), val_at=(-11.0, 12.0))
    W(j.pin('A7'), u.pin('1'))                                           # D-
    W(j.pin('B7'), T(50.8, 231.14), T(50.8, 228.6))
    W(T(55.88, 231.14), u.pin('3'))                                      # D+
    W(j.pin('A6'), T(55.88, 233.68))
    W(j.pin('B6'), T(55.88, 236.22), T(55.88, 233.68), T(55.88, 231.14))
    pwr('GND', u.pin('2'))
    # VBUS: 10n, ferrite, +5V
    W(j.pin('A4'), T(50.8, 215.9), T(50.8, 200.66))
    cap_down(Cn(), '10n', T(53.34, 200.66))
    W(T(50.8, 200.66), T(53.34, 200.66))
    two('Device:FerriteBead', 'FB1', '600R', T(58.42, 200.66), T(68.58, 200.66), FB0603)
    W(T(53.34, 200.66), T(58.42, 200.66))
    W(T(68.58, 200.66), T(81.28, 200.66), u.pin('5'))
    pwr('+5V', T(81.28, 200.66))
    W((81.28, 129.54), (73.66, 129.54)); cap_down('C61', '100n', (73.66, 129.54))      # user, 2026-12-27
    flag(T(73.66, 200.66))
    # CC pull-downs
    two('Device:R', Rn(), '5k1', T(55.88, 220.98), T(66.04, 220.98), R0603, ref_at=(-2.0, -2.4), val_at=(2.6, -2.4))
    W(j.pin('A5'), T(55.88, 220.98)); pwr('GND', T(66.04, 220.98), 'right')
    two('Device:R', Rn(), '5k1', T(50.8, 223.52), T(58.42, 223.52), R0603, ref_at=(-2.0, 2.6), val_at=(2.6, 2.6))
    W(j.pin('B5'), T(50.8, 223.52)); pwr('GND', T(58.42, 223.52), 'right')

    # ---- FT2232HL
    f = place('Interface_USB:FT2232HL', 'U1', 'FT2232HL', *T(134.62, 251.46), fp='Package_QFP:LQFP-64_10x10mm_P0.5mm',
              fields='none', ref_at=(-26.0, 59.0), val_at=(-17.0, 59.0))
    W(u.pin('6'), f.pin('7'))                                            # DM
    W(u.pin('4'), f.pin('8'))                                            # DP
    # VREGIN = +3V3 (internal 1.8 V regulator), VREGOUT = +1V8 -> VCORE
    W(f.pin('50'), T(99.06, 203.2), T(99.06, 198.12)); pwr('+3V3', T(99.06, 198.12))
    W(f.pin('49'), T(99.06, 208.28), T(99.06, 213.36))
    # their capacitors drawn at the pins (user, 2026-12-27); the numbers C14 / C15 come from the row below
    W((99.06, 124.46), (91.44, 124.46)); cap_down('C14', '100n', (91.44, 124.46))
    W((99.06, 137.16), (93.98, 137.16)); pwr('+1V8', (93.98, 137.16), 'down'); cap_down('C15', '4u7', (99.06, 137.16), C0805)
    for n in ('12', '37', '64'):
        W(f.pin(n), (f.pin(n)[0], T(0, 190.5)[1]))
    W(T(129.54, 190.5), T(134.62, 190.5)); pwr('+1V8', T(132.08, 190.5))
    for n in ('20', '31', '42', '56'):
        W(f.pin(n), (f.pin(n)[0], T(0, 190.5)[1]))
    W(T(139.7, 190.5), T(147.32, 190.5)); pwr('+3V3', T(142.24, 190.5))
    # VPLL (higher) and VPHY: ferrite from +3V3, 4u7 + 100n
    for pin_no, y, name in (('9', 160.02, 'VPLL'), ('4', 175.26, 'VPHY')):
        W(f.pin(pin_no), (f.pin(pin_no)[0], T(0, y)[1]), T(91.44, y))
        cap_down(Cn(), '100n', T(111.76, y))
        cap_down(Cn(), '4u7', T(104.14, y), C0805)
        flag(T(96.52, y))
        two('Device:FerriteBead', 'FB%d' % (2 if name == 'VPLL' else 3), '600R', T(91.44, y), T(81.28, y), FB0603)
        W(T(81.28, y), T(76.2, y)); pwr('+3V3', T(76.2, y))
        s.text(name, *T(113.0, y - 1.0), size=1.0)
    # REF 12k to GND, RESET# 10k to +3V3
    two('Device:R', Rn(), '12k', f.pin('6'), T(93.98, 236.22), R0603, ref_at=(-2.0, -2.4), val_at=(2.6, -2.4))
    pwr('GND', T(93.98, 236.22), 'left')
    two('Device:R', Rn(), '10k', f.pin('14'), T(93.98, 241.3), R0603, ref_at=(-2.0, 2.6), val_at=(2.6, 2.6))
    pwr('+3V3', T(93.98, 241.3), 'left')
    # TEST to GND
    W(f.pin('13'), T(101.6, 297.18)); pwr('GND', T(101.6, 297.18))
    # crystal 12 MHz
    W(f.pin('2'), T(88.9, 281.94), T(88.9, 309.88))
    W(f.pin('3'), T(96.52, 292.1), T(96.52, 309.88))
    y = place('Device:Crystal_GND24', 'Y1', '12MHz', *T(92.71, 309.88), fp='Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm',
              fields='none', ref_at=(-3.5, 15.5), val_at=(3.5, 15.5), extra={'Note': '12 MHz, 30 ppm, CL 18 pF'})
    pwr('GND', y.pin('2'))
    W(T(88.9, 309.88), T(83.82, 309.88)); cap_down(Cn(), '27p', T(83.82, 309.88), fields='left')
    W(T(96.52, 309.88), T(101.6, 309.88)); cap_down(Cn(), '27p', T(101.6, 309.88))
    # EEPROM 93LC56B
    e = place('Memory_EEPROM:93LCxxBxxOT', 'U4', '93LC56BT-I/OT', *T(55.88, 274.32), fp=SOT236,
              fields='none', ref_at=(-14.0, 9.5), val_at=(-14.0, 12.5))
    W(e.pin('4'), f.pin('62'))                                           # EECLK
    W(e.pin('3'), f.pin('61'))                                           # EEDATA - DI
    W(f.pin('63'), T(101.6, 269.24), T(101.6, 254.0), T(40.64, 254.0), T(40.64, 271.78), e.pin('5'))   # EECS
    two('Device:R', Rn(), '10k', T(40.64, 264.16), T(30.48, 264.16), R0603, ref_at=(-2.0, -2.4), val_at=(2.6, -2.4))
    pwr('+3V3', T(30.48, 264.16), 'left')
    two('Device:R', Rn(), '10k', T(91.44, 271.78), T(91.44, 261.62), R0603)       # EECLK pull-up
    pwr('+3V3', T(91.44, 261.62))
    W(e.pin('1'), T(76.2, 276.86), T(76.2, 287.02), T(86.36, 287.02))           # DO
    two('Device:R', Rn(), '2k2', T(86.36, 274.32), T(86.36, 287.02), R0603, fields='none',
        ref_at=(-4.2, -1.0), val_at=(-4.4, 1.2))
    two('Device:R', Rn(), '10k', T(76.2, 287.02), T(66.04, 287.02), R0603, ref_at=(-2.0, 2.6), val_at=(2.6, 2.6))
    pwr('+3V3', T(66.04, 287.02), 'left')
    W(e.pin('6'), T(55.88, 264.16)); pwr('+3V3', T(55.88, 264.16))
    pwr('GND', e.pin('2'))
    # ground pins
    gnd = ('10', '1', '5', '11', '15', '25', '35', '47', '51')
    for n in gnd:
        W(f.pin(n), (f.pin(n)[0], T(0, 312.42)[1]))
    W(T(119.38, 312.42), T(142.24, 312.42))
    pwr('GND', T(132.08, 312.42))
    flag(T(124.46, 312.42), 'down')
    # I/O
    io = {'16': 'TCK_O', '17': 'TDI_O', '18': 'TDO_I', '19': 'TMS_O', '21': 'RST_O', '22': 'RST_OE',
          '23': 'JTAG_EN', '24': 'VTG_OK', '26': 'SWD_EN', '27': 'TPI_EN',
          '33': 'VTG_FAULT', '38': 'B_TXD_SCLK', '39': 'B_RXD_SDI', '40': 'B_RTS_SDO',
          '41': 'ADC_CS', '43': 'LA_REQ', '44': 'LA1', '45': 'LA2', '46': 'LA3', '52': 'RANGE'}
    for n in ('28', '29', '30', '32'):      # AC2 .. AC5: free since the per-mode translators (2026-12-08)
        nc(f.pin(n))
    for n, name in io.items():
        p = f.pin(n)
        W(p, (p[0] + 5.08, p[1]))
        lab(name, (p[0] + 5.08, p[1]))
    # AC7: activity LED
    p = f.pin('34')
    two('Device:R', Rn(), '1k', p, (p[0] + 12.7, p[1]), R0603, ref_at=(-2.0, -2.4), val_at=(2.4, -2.4))
    two('Device:LED', Dn(), 'red', (p[0] + 25.4, p[1]), (p[0] + 12.7, p[1]), LED3MM,
        ref_at=(-2.0, -2.4), val_at=(2.6, -2.4))
    pwr('GND', (p[0] + 25.4, p[1]), 'right')
    # BC3 = RXLED#, BC4 = TXLED# in UART mode (DS_FT2232H table 3.4): pulse low, here during UPDI traffic.
    # RANGE moved from BC0 to BC1, since BC0 is TXDEN in UART mode (user, 2026-12-08).
    p = f.pin('54')                                              # RX: straight
    W(p, (p[0] + 5.08, p[1]))
    two('Device:LED', 'D9', 'green RX', (p[0] + 5.08, p[1]), (p[0] + 15.24, p[1]), LED3MM,
        ref_at=(0, -2.6), val_at=(0, 2.8))
    two('Device:R', 'R47', '1k', (p[0] + 15.24, p[1]), (p[0] + 25.4, p[1]), R0603, ref_at=(0, -2.4), val_at=(0, 2.6))
    pwr('+3V3', (p[0] + 25.4, p[1]), 'right')
    p = f.pin('55')                                              # TX: one row lower
    y = p[1] + 6.35
    W(p, (p[0] + 2.54, p[1]), (p[0] + 2.54, y), (p[0] + 5.08, y))
    two('Device:LED', 'D10', 'red TX', (p[0] + 5.08, y), (p[0] + 15.24, y), LED3MM,
        ref_at=(0, -2.6), val_at=(0, 2.8))
    two('Device:R', 'R48', '1k', (p[0] + 15.24, y), (p[0] + 25.4, y), R0603, ref_at=(0, -2.4), val_at=(0, 2.6))
    pwr('+3V3', (p[0] + 25.4, y), 'right')
    for n in ('48', '53', '57', '58', '59', '60', '36'):
        nc(f.pin(n))
    # decoupling, one 100n at every supply pin
    x0, yt = 30.48, T(0, 330.2)[1]
    caps = [('+3V3', '100n', 'VCCIO 20')], [('+3V3', '100n', '31')], [('+3V3', '100n', '42')], \
           [('+3V3', '100n', '56')], [('+3V3', '100n', 'VREGIN')], [('+1V8', '4u7', 'VREGOUT')], \
           [('+1V8', '100n', 'VCORE 12')], [('+1V8', '100n', '37')], [('+1V8', '100n', '64')], \
           [('+3V3', '100n', 'U4')]
    for k, ((net, value, note),) in enumerate(caps):
        x, ref = x0 + 12.7 * k, Cn()
        if ref in ('C14', 'C15'):                       # drawn at pins 50 / 49
            continue
        two('Device:C', ref, value, (x, yt), (x, yt + 10.16), C0805 if value == '4u7' else C0603)
        pwr(net, (x, yt))
        pwr('GND', (x, yt + 10.16))
        s.text(note, x - 2.0, yt + 17.0, size=1.0)
    s.text('Decoupling, next to the pins', x0 - 4.0, yt - 6.5, size=1.27)


# ====================================================================== 3 / 4  translator cells
def cell(ref, cx, cy, direction, a, b, oe, r_value=None, oe_pulldown=True):
    """TXU0101 at (cx, cy).
    direction 'out': VCCA +3V3 (FTDI side), VCCB VTG; B through r_value to the target net b.
    direction 'in' : VCCA VTG (target side),  VCCB +3V3; B straight to the FTDI net b.
    a: net label at A ('VTG' ties A to VTG); oe: label name, '+3V3' (always on) or None (wired by the caller)."""
    u = place(PROJECT + ':TXU0101', ref, 'TXU0101DBV', cx, cy, fp=SOT236, fields='none',
              ref_at=(-9.0, -9.0), val_at=(9.5, 9.0))
    va, vb = ('+3V3', 'VTG') if direction == 'out' else ('VTG', '+3V3')
    # supplies with their 100n
    W(u.pin('1'), (cx - 2.54, cy - 17.78)); pwr(va, (cx - 2.54, cy - 17.78))
    two('Device:C', Cn(), '100n', (cx - 2.54, cy - 15.24), (cx - 12.7, cy - 15.24), C0603,
        ref_at=(-1.0, -2.4), val_at=(-1.0, 2.6))
    pwr('GND', (cx - 12.7, cy - 15.24), 'left')
    W(u.pin('6'), (cx + 2.54, cy - 20.32)); pwr(vb, (cx + 2.54, cy - 20.32))
    two('Device:C', Cn(), '100n', (cx + 2.54, cy - 15.24), (cx + 12.7, cy - 15.24), C0603,
        ref_at=(1.0, -2.4), val_at=(1.0, 2.6))
    pwr('GND', (cx + 12.7, cy - 15.24), 'right')
    pwr('GND', u.pin('2'))
    # A
    if a == 'VTG':
        W(u.pin('3'), (cx - 15.24, cy)); pwr('VTG', (cx - 15.24, cy))
    else:
        W(u.pin('3'), (cx - 17.78, cy)); lab(a, (cx - 17.78, cy), 'left')
    # B
    if r_value:
        two('Device:R', Rn(), r_value, u.pin('4'), (cx + 20.32, cy), R0603, ref_at=(-2.8, -2.4), val_at=(3.2, -2.4))
        W((cx + 20.32, cy), (cx + 22.86, cy)); lab(b, (cx + 22.86, cy))
    else:
        W(u.pin('4'), (cx + 17.78, cy)); lab(b, (cx + 17.78, cy))
    # OE
    node = (cx - 2.54, cy + 15.24)
    if oe == '+3V3':
        W(u.pin('5'), node, (cx - 10.16, cy + 15.24)); pwr('+3V3', (cx - 10.16, cy + 15.24), 'left')
    elif oe:
        W(u.pin('5'), node, (cx - 15.24, cy + 15.24)); lab(oe, (cx - 15.24, cy + 15.24), 'left')
        if oe_pulldown:
            two('Device:R', Rn(), '10k', node, (cx - 2.54, cy + 25.4), R0603, fields='none',
                ref_at=(3.8, -1.0), val_at=(3.8, 1.2))
            pwr('GND', (cx - 2.54, cy + 25.4))
    return u


TSSOP14 = 'Package_SO:TSSOP-14_4.4x5mm_P0.65mm'


def fan(pins, xb, d):
    """Spread four pins on a 2.54 pitch (top to bottom) to rows on a 5.08 pitch, so single 0603 resistors with
    their texts fit.  Row k = pin k + (-2.54, 0, 2.54, 5.08); the bends sit at xb (+ d * 2.54 for row 2), which
    keeps the wires from touching.  d = +1: wires run to the right, -1: to the left.  None skips a pin.
    Returns the row ends at x = xb + d * 5.08 (None for skipped pins)."""
    offs, bend = (-2.54, 0.0, 2.54, 5.08), (0.0, 0.0, 2.54, 0.0)
    ends = []
    for k, p in enumerate(pins):
        if p is None:
            ends.append(None)
            continue
        y2 = p[1] + offs[k]
        end = (xb + d * 5.08, y2)
        if offs[k] == 0:
            W(p, end)
        else:
            xk = xb + d * bend[k]
            W(p, (xk, p[1]), (xk, y2), end)
        ends.append(end)
    return ends


def quad(ref, n_ab, cx, cy, chans, oe, oe_pulldown=True):
    """TXU0x04 at (cx, cy): VCCA +3V3 (FTDI side, left), VCCB VTG (target side, right).
    chans: four (ftdi_net, target_net, r_value) or None.  Channels 1..n_ab drive the target (through r_value
    when given), the others receive from it.  Unused inputs are left open (static pull-downs inside)."""
    name = {3: 'TXU0304PW', 2: 'TXU0204PW'}[n_ab]
    u = place(PROJECT + ':' + name, ref, name, cx, cy, fp=TSSOP14, fields='none',
              ref_at=(-6.0, -8.9), val_at=(3.5, 21.5))
    W(u.pin('1'), (cx - 2.54, cy - 17.78)); pwr('+3V3', (cx - 2.54, cy - 17.78))
    two('Device:C', Cn(), '100n', (cx - 2.54, cy - 15.24), (cx - 12.7, cy - 15.24), C0603,
        ref_at=(-1.0, -2.4), val_at=(-1.0, 2.6))
    pwr('GND', (cx - 12.7, cy - 15.24), 'left')
    W(u.pin('14'), (cx + 2.54, cy - 20.32)); pwr('VTG', (cx + 2.54, cy - 20.32))
    two('Device:C', Cn(), '100n', (cx + 2.54, cy - 15.24), (cx + 12.7, cy - 15.24), C0603,
        ref_at=(1.0, -2.4), val_at=(1.0, 2.6))
    pwr('GND', (cx + 12.7, cy - 15.24), 'right')
    pwr('GND', u.pin('7')); nc(u.pin('6')); nc(u.pin('9'))
    right = []
    for k, ch in enumerate(chans):
        pa, pb = u.pin(str(2 + k)), u.pin(str(13 - k))
        if ch is None:
            nc(pa if k < n_ab else pb)
            nc(pb if k < n_ab else pa)
            right.append(None)
            continue
        W(pa, (cx - 22.86, pa[1])); lab(ch[0], (cx - 22.86, pa[1]), 'left')
        right.append(pb)
    for k, end in enumerate(fan(right, cx + 12.7, +1)):
        if end is None:
            continue
        ftdi, target, r_value = chans[k]
        if k < n_ab and r_value:
            two('Device:R', Rn(), r_value, end, (end[0] + 10.16, end[1]), R0603,
                ref_at=(-2.8, -2.4), val_at=(3.2, -2.4))
            W((end[0] + 10.16, end[1]), (cx + 30.48, end[1]))
        else:
            W(end, (cx + 30.48, end[1]))
        lab(target, (cx + 30.48, end[1]))
    p = u.pin('8')
    if oe_pulldown:
        W(p, (cx - 15.24, p[1]), (cx - 22.86, p[1]))
        two('Device:R', Rn(), '10k', (cx - 15.24, p[1]), (cx - 15.24, p[1] + 10.16), R0603, fields='none',
            ref_at=(-3.8, -1.0), val_at=(-3.8, 1.2))
        pwr('GND', (cx - 15.24, p[1] + 10.16))
    else:
        W(p, (cx - 22.86, p[1]))
    lab(oe, (cx - 22.86, p[1]), 'left')
    return u


def block_drivers():
    """User's request 2026-12-08: 4-channel translators instead of eleven TXU0101.  One chip per mode, since a
    TXU0x04 has one OE for all four channels (TI SCES935A / SCES936A pin tables checked)."""
    s.frame(220, 10, 420, 300, 'Target translators, one per mode (FTDI side 3.3 V, target side VTG)')
    c1, c2 = 264.16, 363.22
    r1, r2 = 50.8, 124.46
    quad('U5', 3, c1, r1, [('TCK_O', 'T_TCK', '22R'), ('TDI_O', 'T_TDI', '22R'), ('TMS_O', 'T_TMS', '22R'),
                           ('TDO_I', 'T_TDO', None)], 'JTAG_EN')
    quad('U6', 2, c2, r1, [('TCK_O', 'T_TCK', '22R'), ('TDI_O', 'T_TMS', '1k'), ('TDO_I', 'T_TMS', None),
                           None], 'SWD_EN')
    quad('U7', 2, c1, r2, [('TCK_O', 'T_TCK', '22R'), ('TDI_O', 'T_TDO', '1k'), ('TDO_I', 'T_TDO', None),
                           None], 'TPI_EN')
    quad('U8', 2, c2, r2, [('B_TXD_SCLK', 'T_TDO', '1k'), None, ('B_RXD_SDI', 'T_TDO', None), None],
         'UPDI_EN', oe_pulldown=False)
    cell('U9', c1, 187.96, 'out', 'RST_O', 'T_RST', 'RST_OE', '100R')
    # UPDI_EN = RTS# low AND CS high: U8 only while channel B is the UPDI UART
    # (in MPSSE mode BD2 is the ADC's SDO and CS goes low during every transfer)
    g = place('74xGxx:74LVC1G08', 'U18', '74LVC1G08', 330.2, 228.6, fp=SOT235, fields='none',
              ref_at=(-6.0, -12.0), val_at=(6.5, 9.5))
    W(g.pin('4'), (355.6, 228.6)); lab('UPDI_EN', (355.6, 228.6))
    W(g.pin('5'), (330.2, 215.9), (330.2, 213.36)); pwr('+3V3', (330.2, 213.36))
    two('Device:C', Cn(), '100n', (330.2, 215.9), (340.36, 215.9), C0603, ref_at=(1.0, -2.4), val_at=(1.0, 2.6))
    pwr('GND', (340.36, 215.9), 'right')
    pwr('GND', g.pin('3'))
    inv = place('74xGxx:74LVC2G04', 'U11', '74LVC2G04', 299.72, 226.06, fp=SOT236, fields='none', unit=1,
                ref_at=(-6.0, -7.5), val_at=(2.0, 6.5))
    W(inv.pin('6'), g.pin('1'))
    W(inv.pin('1'), (281.94, 226.06)); lab('B_RTS_SDO', (281.94, 226.06), 'left')
    W(g.pin('2'), (312.42, 231.14), (312.42, 236.22)); lab('ADC_CS', (312.42, 236.22), 'left')
    s.text('JTAG / ISP (AD6 = JTAG_EN):\nTCK / SCK, TDI / MOSI, TMS out; TDO / MISO in', c1 - 22.0, r1 + 28.0, size=1.0)
    s.text('SWD (AC0 = SWD_EN): SWCLK out; SWDIO out = AD1\nover 1k, in = AD2 (OpenOCD ftdi SWD wiring)',
           c2 - 22.0, r1 + 28.0, size=1.0)
    s.text('TPI (AC1 = TPI_EN): TPICLK out;\nTPIDATA on the MISO pin: out = AD1 over 1k, in = AD2',
           c1 - 22.0, r2 + 28.0, size=1.0)
    s.text('UPDI on the MISO / TDO pin; U8 on while\nRTS# is low and CS is high (U11A, U18)',
           c2 - 22.0, r2 + 28.0, size=1.0)
    s.text('Only one of JTAG_EN / SWD_EN / TPI_EN high at a time:\nU5, U6 and U7 all drive T_TCK and TDO_I (AD2).\n'
           'OE pull-downs: off while the FT2232H is in reset\nor the channel is closed (I/O pull-ups 75k)',
           c1 - 40.0, 286.0, size=1.0)


def block_receivers():
    s.frame(425, 10, 578, 150, 'Target voltage detect')
    c2, r2 = 530.86, 119.38
    u = cell('U16', c2, r2, 'in', 'VTG', 'VTG_OK', '+3V3')
    # VTG LED and pull-down (output is high-Z without VTG)
    W((c2 + 17.78, r2), (c2 + 25.4, r2))
    two('Device:R', Rn(), '1k', (c2 + 25.4, r2), (c2 + 25.4, r2 + 10.16), R0603, fields='none',
        ref_at=(3.6, -1.0), val_at=(3.6, 1.2))
    two('Device:LED', Dn(), 'yellow', (c2 + 25.4, r2 + 22.86), (c2 + 25.4, r2 + 12.7), LED3MM, fields='none',
        ref_at=(3.6, -1.0), val_at=(5.6, 1.2))
    W((c2 + 25.4, r2 + 10.16), (c2 + 25.4, r2 + 12.7))
    pwr('GND', (c2 + 25.4, r2 + 22.86))
    two('Device:R', Rn(), '100k', (c2 + 15.24, r2), (c2 + 15.24, r2 + 10.16), R0603, fields='none',
        ref_at=(3.6, -1.0), val_at=(4.2, 1.2))
    pwr('GND', (c2 + 15.24, r2 + 10.16))
    s.text('VTG_OK (AD7) high and the yellow LED on\nwhile the target supplies 1.65 ... 5.5 V', c2 - 40.0, r2 + 30.0,
           size=1.0)


# ====================================================================== 5  target connectors
def sig(pin, name, length=7.62, side='right'):
    x, y = pin
    end = (x + length, y) if side == 'right' else (x - length, y)
    W(pin, end)
    lab(name, end, side)


def block_connectors():
    s.frame(425, 155, 578, 345, 'Target connectors, target supply')
    # AVR JTAG 10-pin 2.54 mm (Atmel-ICE "AVR" pinout: also ISP, PDI, UPDI, aWire on it)
    j = place('Connector:AVR-JTAG-10', 'J2', 'AVR JTAG', 449.58, 193.04,
              fp='Connector_IDC:IDC-Header_2x05_P2.54mm_Vertical', fields='none', ref_at=(-9.0, -19.0),
              val_at=(9.5, -19.0))
    sig(j.pin('1'), 'T_TCK'); sig(j.pin('5'), 'T_TMS'); sig(j.pin('3'), 'T_TDO'); sig(j.pin('9'), 'T_TDI')
    sig(j.pin('6'), 'T_RST')
    nc(j.pin('8')); nc(j.pin('7'))
    pwr('VTG', j.pin('4')); pwr('GND', j.pin('2'))
    s.text('7, 8 open (Atmel-ICE)', 438.0, 216.0, size=1.0)
    # AVR ISP 6-pin 2.54 mm (also TPI, PDI, UPDI: data on pin 1)
    j = place('Connector:AVR-ISP-6', 'J3', 'AVR ISP', 449.58, 248.92,
              fp=IDC6, fields='none', ref_at=(-9.0, -16.0),
              val_at=(8.0, -16.0))
    sig(j.pin('1'), 'T_TDO'); sig(j.pin('4'), 'T_TDI'); sig(j.pin('3'), 'T_TCK'); sig(j.pin('5'), 'T_RST')
    pwr('VTG', j.pin('2')); pwr('GND', j.pin('6'))
    # Cortex debug 10-pin, 1.27 mm IDC box header (SAM: SWD / JTAG)
    j = place('Connector:Conn_ARM_JTAG_SWD_10', 'J4', 'Cortex Debug', 523.24, 193.04,
              fp=CORTEX_FP, fields='none',
              ref_at=(-9.0, -19.0), val_at=(11.5, -19.0), extra={'MPN': 'SHF-105-01-L-D-SM-LC'})
    sig(j.pin('4'), 'T_TCK'); sig(j.pin('2'), 'T_TMS'); sig(j.pin('6'), 'T_TDO'); sig(j.pin('8'), 'T_TDI')
    sig(j.pin('10'), 'T_RST')
    nc(j.pin('7'))
    pwr('VTG', j.pin('1')); pwr('GND', j.pin('3'))
    W(j.pin('9'), j.pin('3'))
    # UPDI 3-pin
    j = place('Connector_Generic:Conn_01x03', 'J5', 'UPDI', 523.24, 248.92,
              fp='Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical', fields='none', ref_at=(0, -6.0),
              val_at=(0, 6.0))
    W(j.pin('1'), (510.54, j.pin('1')[1])); pwr('VTG', (510.54, j.pin('1')[1]))
    sig(j.pin('2'), 'T_TDO', 10.16, 'left')
    W(j.pin('3'), (510.54, j.pin('3')[1]), (510.54, j.pin('3')[1] + 2.54)); pwr('GND', (510.54, j.pin('3')[1] + 2.54))
    s.text('1 VTG, 2 UPDI, 3 GND', 525.0, 258.0, size=1.0)
    # J9 (Microchip 8-pin) removed 2026-12-27 (user)
    # target supply (user, 2026-12-08: switches instead of JP1): SW1 C&K JS202011 DPDT, both poles in parallel
    # (0.3 A at 6 V DC), selects 5 V or 3.3 V for U17; SW3 C&K OS102011 switches U17 EN (signal only)
    j = place('Switch:SW_DPDT_x2', 'SW1', '5V / 3V3', 459.74, 302.26, fp=SW_DPDT_FP, fields='none', unit=1,
              ref_at=(0, -5.5), val_at=(0, 5.5), mirror='y')
    W(j.pin('1'), (452.12, j.pin('1')[1]), (452.12, 292.1)); pwr('+5V', (452.12, 292.1))
    W(j.pin('3'), (447.04, j.pin('3')[1]), (447.04, 292.1)); pwr('+3V3', (447.04, 292.1))
    j2 = place('Switch:SW_DPDT_x2', 'SW1', '5V / 3V3', 459.74, 325.12, fp=SW_DPDT_FP, fields='none', unit=2,
               ref_at=(0, -5.5), val_at=(0, 5.5), mirror='y')
    # the terminals run 1 2 3 / 6 5 4 around the switch: 6 is closed together with 1, 4 together with 3
    # (fixed 2026-12-27: 4 was on +5V and 6 on +3V3, which shorted the two supplies)
    W(j2.pin('4'), (452.12, j2.pin('4')[1]), (452.12, 317.5)); pwr('+3V3', (452.12, 317.5))
    W(j2.pin('6'), (447.04, j2.pin('6')[1]), (447.04, 317.5)); pwr('+5V', (447.04, 317.5))
    W(j2.pin('5'), (467.36, j2.pin('5')[1]), (467.36, 312.42))
    sw3 = place('Switch:SW_SPDT', 'SW3', 'Target on / off', 436.88, 332.74, fp=SW_SPDT_FP, fields='none',
                ref_at=(0, -9.0), val_at=(0, -6.5), mirror='y')
    W(sw3.pin('1'), (429.26, sw3.pin('1')[1]), (429.26, 325.12)); pwr('+3V3', (429.26, 325.12))
    pwr('GND', sw3.pin('3'))
    W(sw3.pin('2'), (444.5, sw3.pin('2')[1])); lab('TGT_ON', (444.5, sw3.pin('2')[1]))
    # electronic fuse TPS2553 (auto retry, reverse-voltage protection), 130k -> 0.18 ... 0.24 A
    e = place(PROJECT + ':TPS2553DBV', 'U17', 'TPS2553DBV', 492.76, 314.96, fp=SOT236, fields='none',
              ref_at=(-7.6, -7.6), val_at=(2.5, -7.6), extra={'MPN': 'TPS2553DBVR'})
    W(j.pin('2'), (467.36, j.pin('2')[1]), (467.36, 312.42), e.pin('1'))
    cap_down(Cn(), '100n', (474.98, 312.42), fields='left')
    W(e.pin('3'), (480.06, 317.5), (480.06, 322.58)); lab('TGT_ON', (480.06, 322.58), 'down')   # EN from SW3
    pwr('GND', e.pin('2'))
    two('Device:R', Rn(), '130k', e.pin('5'), (497.84, 335.28), R0603, fields='none',
        ref_at=(3.6, -1.0), val_at=(4.2, 1.2))
    pwr('GND', (497.84, 335.28))
    W(e.pin('6'), (518.16, 312.42)); pwr('VTG', (518.16, 312.42))
    flag((469.9, 312.42))                                             # SW1 side, fed through the switch
    W(e.pin('4'), (508.0, 317.5), (508.0, 325.12)); lab('VTG_FAULT', (508.0, 325.12))
    two('Device:R', Rn(), '10k', (508.0, 317.5), (518.16, 317.5), R0603, ref_at=(-1.0, -2.4), val_at=(-1.0, 2.6))
    pwr('+3V3', (518.16, 317.5), 'right')
    s.text('SW1: target supply 5 V or 3.3 V\nSW3: target supply on / off (U17 EN);\n'
           'off: the target supplies itself (VTG is sensed)\n'
           'U17 limits to 0.18 ... 0.24 A and retries;\nFAULT -> AC6 (low = overload)',
           503.0, 343.0, size=1.0)


# ====================================================================== notes
NOTES_A = """Channel A, MPSSE (JTAG, SWD, ISP, TPI)
  AD0 TCK / SCK / SWCLK   AD1 TDI / MOSI / data out
  AD2 TDO / MISO / data in   AD3 TMS   AD4 RESET
  AD5 RESET enable   AD6 JTAG / ISP enable   AD7 VTG ok
  AC0 SWD enable   AC1 TPI enable  (one at a time)
  AC2 .. AC5 free   AC6 supply fault   AC7 LED
All drivers high-Z without VTG (1.65 ... 5.5 V)"""
NOTES_B = """Channel B, one mode at a time
  UART (UPDI): BD0 TXD, BD1 RXD, BD2 RTS# low,
     BD3 high -> UPDI_EN
  MPSSE (ADC): BD0 SCLK, BD1 SDI, BD2 SDO, BD3 CS,
     BD4 low, BC1 RANGE (high = 1:1)
  bitbang (LA): BD1, BD5 .. BD7 in, BD4 out high
Target nets: T_TCK, T_TDI, T_TMS (= SWDIO),
  T_TDO (= MISO, SWO, UPDI, TPIDATA), T_RST"""


def block_notes():
    s.frame(15, 305, 153, 325, 'Notes')
    s.text(NOTES_A, 18.0, 323.0, size=1.0)
    s.text(NOTES_B, 85.0, 323.0, size=1.0)


# ====================================================================== 6  ADC channel (ADS8661W)
def block_adc():
    s.frame(155, 305, 275, 406, 'ADC channel: ADS8661W (12 bit, 1.25 MSPS)')
    # +5V -> ferrite -> +5VA
    W((162.56, 320.04), (167.64, 320.04)); pwr('+5V', (162.56, 320.04))
    two('Device:FerriteBead', 'FB4', '600R', (167.64, 320.04), (177.8, 320.04), FB0603)
    W((177.8, 320.04), (205.74, 320.04)); pwr('+5VA', (205.74, 320.04))
    cap_down(Cn(), '10u', (182.88, 320.04), C0805)
    Cn()                                    # C45 (1u) removed by the user in KiCad 2026-12-06; keeps the numbering
    flag((198.12, 320.04))
    # decoupling next to the pins
    for k, (net, value) in enumerate((('+5VA', '100n'), ('+3V3', '1u'), ('+3V3', '100n'))):
        x = 160.02 + 10.16 * k
        two('Device:C', Cn(), value, (x, 337.82), (x, 347.98), C0805 if value == '1u' else C0603)
        pwr(net, (x, 337.82)); pwr('GND', (x, 347.98))
    u = place(PROJECT + ':ADS8661W', 'U21', 'ADS8661W', 210.82, 365.76,
              fp='Package_DFN_QFN:QFN-16-1EP_4x4mm_P0.65mm_EP2.7x2.7mm', fields='none',
              ref_at=(10.0, 19.0), val_at=(10.0, 21.5), extra={'MPN': 'ADS8661WRUMR'})
    W(u.pin('16'), (208.28, 345.44), (198.12, 345.44)); pwr('+5VA', (198.12, 345.44))      # AVDD
    W(u.pin('14'), (210.82, 337.82), (205.74, 337.82)); pwr('+3V3', (205.74, 337.82))      # DVDD
    # REFIO: external 4.096 V from U22 REF5040 (TI SBOS410: VIN >= VOUT + 0.2 V, CL 1 ... 50 uF on VOUT;
    # ADS8661W SBASB35 6.3.7.2: INTREF_DIS = 1, REFIO is then an input).  C49 10u is the REF5040 load capacitor.
    W(u.pin('2'), (215.9, 332.74), (236.22, 332.74))
    cap_down(Cn(), '10u', (223.52, 332.74), C0805)
    W(u.pin('4'), (213.36, 317.5), (228.6, 317.5))                                           # REFCAP
    Cn()                                     # C50 1u removed (user, 2026-12-08): REFCAP keeps C51 10u
    cap_down(Cn(), '10u', (228.6, 317.5), C0805)
    ref = place('Reference_Voltage:REF5040ID', 'U22', 'REF5040ID', 246.38, 335.28, mirror='y',
                fp='Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', fields='none', ref_at=(14.0, 4.0), val_at=(14.0, 6.5),
                extra={'MPN': 'REF5040IDR'})
    assert ref.pin('6') == (236.22, 332.74), ref.pin('6')
    W(ref.pin('2'), (248.92, 322.58)); pwr('+5VA', (248.92, 322.58))
    two('Device:C', 'C58', '100n', (248.92, 325.12), (259.08, 325.12), C0603, ref_at=(1.0, -2.4), val_at=(1.0, 2.6))
    pwr('GND', (259.08, 325.12), 'right')
    pwr('GND', ref.pin('4'))
    nc(ref.pin('5')); nc(ref.pin('3'))
    # grounds
    W(u.pin('1'), (208.28, 383.54), (218.44, 383.54), u.pin('17'))
    W(u.pin('15'), (210.82, 383.54)); W(u.pin('3'), (215.9, 383.54))
    pwr('GND', (213.36, 383.54))
    # inputs from the front end (block 8: J8, TVS, divider, range relay)
    W(u.pin('5'), (180.34, 363.22)); lab('AIN_P', (180.34, 363.22), 'left')
    W(u.pin('6'), (180.34, 368.3)); lab('AIN_N', (180.34, 368.3), 'left')
    # digital side
    nc(u.pin('13')); nc(u.pin('12'))
    two('Device:R', Rn(), '10k', u.pin('7'), (241.3, 360.68), R0603, ref_at=(-1.0, -2.4), val_at=(4.0, -2.4))
    pwr('+3V3', (241.3, 360.68), 'right')
    for pin, name in (('9', 'ADC_CS'), ('10', 'B_TXD_SCLK'), ('8', 'B_RXD_SDI'), ('11', 'B_RTS_SDO')):
        p = u.pin(pin)
        W(p, (256.54, p[1])); lab(name, (256.54, p[1]))
    two('Device:R', Rn(), '10k', (251.46, 363.22), (251.46, 353.06), R0603, fields='none',
        ref_at=(-3.8, -1.0), val_at=(-3.8, 1.2))
    pwr('+3V3', (251.46, 353.06))
    two('Device:R', Rn(), '10k', (246.38, 370.84), (246.38, 381.0), R0603, fields='none',
        ref_at=(3.6, -1.0), val_at=(3.6, 1.2))
    pwr('+3V3', (246.38, 381.0), 'down')
    s.text('Reference U22 REF5040: set INTREF_DIS = 1 (RANGE_SEL_REG bit 6),\n'
           'keep the range at +-3 x VREF (+-12.288 V)\n'
           'inputs from the front end: AIN_P / AIN_N (1:1 or 1:3, relay K1)\n'
           'channel B in MPSSE mode: BD0 SCLK, BD1 SDI, BD2 SDO, BD3 CS\n'
           'pull-ups on CS / SDO: idle high, so UPDI and LA stay off', 158.0, 401.0, size=1.0)


# ====================================================================== 7  logic analyzer (4 bit)
def block_logic():
    s.frame(280, 305, 420, 406, 'Logic analyzer, 4 channels (channel B bitbang)')
    # input connector, 100R series, TXU0104 (A side on the jumper level, B side on 3.3 V), 330R to the FT2232H
    j = place('Connector_Generic:Conn_01x05', 'J7', 'LA', 314.96, 355.6, mirror='y',
              fp='Connector_PinHeader_2.54mm:PinHeader_1x05_P2.54mm_Horizontal', fields='none',
              ref_at=(-1.0, -8.5), val_at=(-1.0, 11.5))
    u = place(PROJECT + ':TXU0104PW', 'U20', 'TXU0104PW', 360.68, 355.6, fp='Package_SO:TSSOP-14_4.4x5mm_P0.65mm',
              fields='none', ref_at=(-8.0, -14.0), val_at=(3.5, 21.5))
    # single 0603 resistors, no networks (user's rule 2026-12-08): R39..R42 100R in, R43..R46 330R out
    left = fan([j.pin(str(1 + k)) for k in range(4)], j.pin('1')[0] + 5.08, +1)
    mid = fan([u.pin(str(2 + k)) for k in range(4)], u.pin('2')[0] - 2.54, -1)
    right = fan([u.pin(str(13 - k)) for k in range(4)], u.pin('13')[0] + 2.54, +1)
    for k, name in enumerate(('B_RXD_SDI', 'LA1', 'LA2', 'LA3')):
        a = left[k]
        two('Device:R', 'R%d' % (39 + k), '100R', a, (a[0] + 10.16, a[1]), R0603, ref_at=(-2.8, -2.4), val_at=(3.2, -2.4))
        W((a[0] + 10.16, a[1]), mid[k])
        b = right[k]
        two('Device:R', 'R%d' % (43 + k), '330R', b, (b[0] + 10.16, b[1]), R0603, ref_at=(-2.8, -2.4), val_at=(3.2, -2.4))
        W((b[0] + 10.16, b[1]), (b[0] + 12.7, b[1])); lab(name, (b[0] + 12.7, b[1]))
    W(j.pin('5'), (322.58, 360.68)); pwr('GND', (322.58, 360.68))      # 5 pins, one GND (user, 2026-12-08)
    pwr('GND', u.pin('7')); nc(u.pin('6')); nc(u.pin('9'))
    # level jumper: 1-2 target (VTG), 2-3 3.3 V
    jp = place('Switch:SW_SPDT', 'SW2', 'LA level', 325.12, 325.12, mirror='y', fp=SW_SPDT_FP, fields='none',
               ref_at=(0, -5.5), val_at=(0, 5.5))
    W(jp.pin('1'), (317.5, 322.58), (317.5, 317.5)); pwr('VTG', (317.5, 317.5))
    W(jp.pin('3'), (312.42, 327.66), (312.42, 332.74)); pwr('+3V3', (312.42, 332.74), 'down')
    W(jp.pin('2'), (342.9, 325.12), (350.52, 325.12), (358.14, 325.12), u.pin('1'))
    flag((342.9, 325.12))
    cap_down(Cn(), '100n', (350.52, 325.12))
    W(u.pin('14'), (363.22, 335.28)); pwr('+3V3', (363.22, 335.28))
    two('Device:C', Cn(), '100n', (363.22, 340.36), (373.38, 340.36), C0603, ref_at=(1.0, -2.4), val_at=(1.0, 2.6))
    pwr('GND', (373.38, 340.36), 'right')
    # LA_EN = LA_REQ (BD4) AND NOT UPDI_EN
    g = place('74xGxx:74LVC1G08', 'U19', '74LVC1G08', 337.82, 383.54, fp=SOT235, fields='none',
              ref_at=(5.0, -9.5), val_at=(6.5, 9.5))
    W(g.pin('4'), (350.52, 383.54), u.pin('8'))
    pwr('+3V3', g.pin('5')); pwr('GND', g.pin('3'))
    W(g.pin('1'), (304.8, 381.0)); lab('LA_REQ', (304.8, 381.0), 'left')
    two('Device:R', Rn(), '10k', (309.88, 381.0), (309.88, 391.16), R0603, fields='none',
        ref_at=(-3.8, -1.0), val_at=(-3.8, 1.2))
    pwr('GND', (309.88, 391.16))
    W(g.pin('2'), (317.5, 386.08), (317.5, 391.16)); lab('LA_ALLOW', (317.5, 391.16), 'down')
    two('Device:C', Cn(), '100n', (375.92, 375.92), (375.92, 386.08), C0603)
    pwr('+3V3', (375.92, 375.92)); pwr('GND', (375.92, 386.08))
    s.text('SW2 A: threshold from the target (VTG), C: 3.3 V logic\n'
           'LA0 = BD1, LA1..3 = BD5..7; on while BD4 is high\n'
           'and UPDI is off (LA_ALLOW = NOT UPDI_EN)', 352.0, 401.0, size=1.0)


# ====================================================================== 8  ADC input: protection, divider, range relay
def block_adc_input():
    """J8 (Phoenix PTSM 2.5 mm, was a BNC until 2026-12-27: pin 1 = centre, 2 = shield) -> TVS -> 20k series (= divider top) -> AIN_P; shield -> the same on AIN_N (TI: match the source
    impedance on both inputs).  Relay K1 off (default): 10k from each node to GND -> 1:3 (about +-37 V).
    20k / 10k are the user's values, set in KiCad 2026-12-06 (were 10k / 4k99).
    K1 on (RANGE high): divider open -> 1:1 (+-12.288 V)."""
    s.frame(15, 328, 87, 406, 'ADC input protection')
    yp, ym = 342.9, 363.22
    j = place('Connector:Screw_Terminal_01x02', 'J8', 'ADC IN', 17.78, yp, mirror='y', fp=PTSM2_FP, fields='none',
              ref_at=(3.0, -6.5), val_at=(3.0, -4.0), extra={'MPN': 'PTSM 0,5/ 2-2,5-H THR'})
    assert j.pin('1') == (22.86, yp), j.pin('1')
    W(j.pin('1'), (55.88, yp))
    W(j.pin('2'), (22.86, ym), (55.88, ym))                        # pin 2 = negative input
    # user's change 2026-12-06 (made in KiCad, ported here): TVS and 10p from centre and shield to GND each,
    # no clamps at the ADC pins
    # D4 hangs down from the centre line (user's placement 2026-12-06: upwards its GND hit the frame title)
    two('Device:D_TVS', 'D4', 'SMBJ36CA', (33.02, yp + 7.62), (33.02, yp), 'Diode_SMD:D_SMB')
    W((33.02, yp + 7.62), (33.02, yp + 8.89))
    pwr('GND', (33.02, yp + 8.89))
    cap_down('C56', '10p', (48.26, yp))
    cap_down('C57', '10p', (22.86, ym), fields='left')
    two('Device:D_TVS', 'D5', 'SMBJ36CA', (38.1, ym), (38.1, ym + 10.16), 'Diode_SMD:D_SMB', fields='left')
    pwr('GND', (38.1, ym + 10.16))
    jp = place('Connector_Generic:Conn_01x02', 'JP3', 'link', 45.72, ym + 2.54, mirror='y',
               fp='Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical', fields='none',
               ref_at=(-2.0, 9.0), val_at=(-2.0, 11.5))
    W((50.8, ym), jp.pin('1'))
    W(jp.pin('2'), (50.8, ym + 10.16)); pwr('GND', (50.8, ym + 10.16))
    two('Device:R', Rn(), '20k', (55.88, yp), (66.04, yp), R0603)
    two('Device:R', Rn(), '20k', (55.88, ym), (66.04, ym), R0603)
    W((66.04, yp), (76.2, yp)); lab('AIN_P', (76.2, yp))
    W((66.04, ym), (76.2, ym)); lab('AIN_N', (76.2, ym))
    cap_down('C59', '1n', (73.66, yp)); cap_down('C60', '1n', (73.66, ym))     # user, 2026-12-27: at the ADC pins
    # differential pair (user, 2026-12-27): KiCad pairs the names by _P / _N; the marks set the net class
    lab('ADC_IN_P', (35.56, yp)); lab('ADC_IN_N', (25.4, ym))
    for x in (50.8, 71.12):
        for y in (yp, ym):
            s.net_class('DIFF', (x, y))
    s.text('J8: 1 = AIN+, 2 = AIN-\n'
           'D4 / D5: J8 pin 1 / 2 to GND (SMBJ36CA)\n'
           'C56 / C57 10p: J8 pin 1 / 2 to GND\n'
           'C59 / C60 1n: AIN_P / AIN_N to GND, at the ADC pins\n'
           '20k / 10k: 0.1 % thin film, 0603\n'
           'JP3 fitted: pin 2 on GND (single-ended);\n'
           'open: differential, pin 2 near GND', 18.0, 404.0, size=1.0)


def block_range_relay():
    s.frame(90, 328, 153, 406, 'Range 1:1 / 1:3')
    x, y = 118.11, 355.6
    k = place('Relay:G6K-2', 'K1', 'G6K-2F-Y 5V', x, y, 90, fp='Relay_SMD:Relay_DPDT_Omron_G6K-2F-Y',
              fields='none', ref_at=(-4.0, -20.3), val_at=(-4.0, -17.8))
    # NC contacts (closed while the coil is off): AIN_P / AIN_N -> 10k -> GND = 1:3
    W(k.pin('7'), (100.33, y - 7.62)); lab('AIN_N', (100.33, y - 7.62), 'left')
    W(k.pin('2'), (100.33, y + 2.54)); lab('AIN_P', (100.33, y + 2.54), 'left')
    nc(k.pin('4')); nc(k.pin('5'))
    for pin in ('6', '3'):
        p = k.pin(pin)
        two('Device:R', Rn(), '10k', p, (p[0] + 10.16, p[1]), R0603)
        pwr('GND', (p[0] + 10.16, p[1]), 'right')
    # coil from +5V, flyback diode, BSS138 low-side switch on BCBUS1 (RANGE high = relay on = 1:1)
    W(k.pin('1'), (x - 12.7, y + 10.16), (x - 12.7, y + 17.78), (x - 5.08, y + 17.78))
    pwr('+5V', (x - 12.7, y + 10.16))
    two('Diode:1N4148W', 'D8', '1N4148W', (x - 5.08, y + 17.78), (x + 5.08, y + 17.78), 'Diode_SMD:D_SOD-123',
        fields='bottom')
    W((x + 5.08, y + 17.78), (x + 22.86, y + 17.78))
    W(k.pin('8'), (x + 22.86, y + 10.16), (x + 22.86, y + 17.78))
    q = place('Transistor_FET:BSS138', 'Q1', 'BSS138', x + 20.32, y + 25.4, fp='Package_TO_SOT_SMD:SOT-23',
              fields='none', ref_at=(7.0, -1.5), val_at=(9.0, 1.0))
    W((x + 22.86, y + 17.78), q.pin('3'))
    pwr('GND', q.pin('2'))
    W(q.pin('1'), (x - 10.16, y + 25.4)); lab('RANGE', (x - 10.16, y + 25.4), 'left')
    two('Device:R', Rn(), '10k', (x - 2.54, y + 25.4), (x - 2.54, y + 35.56), R0603, fields='none',
        ref_at=(-3.8, -1.0), val_at=(-3.8, 1.2))
    pwr('GND', (x - 2.54, y + 35.56))
    s.text('K1 off (default): 1:3, about +-37 V\nRANGE high: K1 on, 1:1, +-12.3 V', 93.0, 403.0, size=1.0)


def block_u11_rest():
    """74LVC2G04 unit 2 (LA_ALLOW = NOT UPDI_EN) and unit 3 (VCC / GND) in the free corner of the driver frame."""
    inv = place('74xGxx:74LVC2G04', 'U11', '74LVC2G04', 365.76, 281.94, fp=SOT236, fields='none', unit=2,
                ref_at=(-3.0, -7.5), val_at=(-3.0, 8.5))
    W(inv.pin('3'), (345.44, 281.94)); lab('UPDI_EN', (345.44, 281.94), 'left')
    W(inv.pin('4'), (383.54, 281.94)); lab('LA_ALLOW', (383.54, 281.94))
    v = place('74xGxx:74LVC2G04', 'U11', '74LVC2G04', 309.88, 266.7, fp=SOT236, fields='none', unit=3,
              ref_at=(10.5, -1.0), val_at=(10.5, 1.5))
    pwr('+3V3', v.pin('5')); pwr('GND', v.pin('2'))
    two('Device:C', Cn(), '100n', (340.36, 259.08), (340.36, 269.24), C0603)
    pwr('+3V3', (340.36, 259.08)); pwr('GND', (340.36, 269.24))


block_power()
block_ftdi()
_start = (Rn.n, Cn.n, Dn.n)
assert _start == (11, 20, 3), _start
block_drivers()
block_receivers()
# the eleven TXU0101 used R11..R27, C20..C42, D3: keep every later reference as it was (gaps are fine)
assert Rn.n <= 28 and Cn.n <= 43 and Dn.n <= 4, (Rn.n, Cn.n, Dn.n)
Rn.n, Cn.n, Dn.n = 28, 43, 4
block_connectors()
block_adc()
block_logic()
block_adc_input()
block_range_relay()
block_u11_rest()
block_notes()


def write():
    title_block = [S('title_block'), [S('title'), 'FtdiDebugger'], [S('date'), '2026-12-06'], [S('rev'), '1.0'],
                   [S('comment'), 1, 'FT2232HL USB-C: JTAG / SWD (SAM), JTAG / ISP / TPI / UPDI (AVR)'],
                   [S('comment'), 2, 'Target side 1.65 ... 5.5 V (VTG) over TXU0304 / TXU0204 / TXU0101 translators'],
                   [S('comment'), 3, 'Ceramic capacitors 50 V, resistors 1 % unless noted']]
    s.write(os.path.join(ROOT, PROJECT + '.kicad_sch'), title_block, paper='A2')
    pro = os.path.join(ROOT, PROJECT + '.kicad_pro')
    if not os.path.exists(pro):
        with open(pro, 'w', encoding='utf-8') as h:
            json.dump({"meta": {"filename": PROJECT + ".kicad_pro", "version": 3}, "board": {}, "schematic": {},
                       "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []},
                       "sheets": [], "text_variables": {}}, h, indent=2)
    with open(os.path.join(ROOT, 'sym-lib-table'), 'w', encoding='utf-8') as h:
        h.write('(sym_lib_table\n\t(version 7)\n\t(lib (name "%s")(type "KiCad")'
                '(uri "${KIPRJMOD}/%s.kicad_sym")(options "")(descr "FtdiDebugger project symbols"))\n)\n'
                % (PROJECT, PROJECT))


if __name__ == '__main__':
    write()
    print('schematic written')
