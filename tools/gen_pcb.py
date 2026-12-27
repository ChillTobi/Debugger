"""Builds FtdiDebugger.kicad_pcb from the schematic: placement, Freerouting, ground fills, silk screen.

Run with KiCad's Python (pcbnew + numpy):
    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" tools/gen_pcb.py [--place-only] [--minutes N]
    ... gen_pcb.py --finish routed.kicad_pcb     only the last step: widen the supplies, fill the ground, rule file
Environment:
    PCB_OUT          write the board there instead of FtdiDebugger.kicad_pcb (experiments)
    FREEROUTING_JAR  freerouting-2.1.0.jar        JAVA  java.exe (21 or newer)

Board coordinates in mm from the top left corner (x to the right, y down).
Left edge:  USB-C (the input).  Right edge: target connectors, logic analyzer header, ADC terminal; bottom edge: slide switches.
4 layers: F.Cu signals, In1.Cu ground plane, In2.Cu and B.Cu signals / supplies; free copper is ground.
All parts on the top side.  Connectors, ICs and the driver grid are placed by hand (PLACE), the small parts
next to the pins they belong to (Placer, HINT).
"""
import os, sys, math, json, re, shutil, subprocess, time

import numpy as np
import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sexpr import parse, S
from silk_labels import tidy
from close_open import close
from pad_exits import straighten

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROJECT = 'FtdiDebugger'
KICAD = os.path.join('C:' + os.sep, 'Program Files', 'KiCad', '10.0')
KICAD_CLI = os.path.join(KICAD, 'bin', 'kicad-cli.exe')
KICAD_FP = os.path.join(KICAD, 'share', 'kicad', 'footprints')
JAVA = os.environ.get('JAVA', os.path.join('C:' + os.sep, 'Program Files', 'Eclipse Adoptium',
                                           'jdk-21.0.13.10002-hotspot', 'bin', 'java.exe'))
JAR = os.environ.get('FREEROUTING_JAR', '')

W, H = 100.0, 86.0                       # user: at most 100 x 100 mm
OX, OY = 50.0, 50.0                      # position of the board on the sheet
CORNER_R = 10.0                          # user, 2026-12-08: a quarter circle R10 cut out of every corner
# user, 2026-12-08: the front (target side, x = W) holes at least 20 mm from the front edge;
# the back holes just past the corner cut-outs.  25 mm since 2026-12-27: the line of target headers runs past them
HOLES = {'H1': (15.0, 4.5), 'H2': (W - 25.0, 4.5), 'H3': (15.0, H - 4.5), 'H4': (W - 25.0, H - 4.5)}
CORNERS = ((0.0, 0.0), (W, 0.0), (W, H), (0.0, H))
HOLE_FP = 'MountingHole:MountingHole_3.2mm_M3_Pad'
HOLE_KEEP = 3.6                          # copper of other nets: 2 mm from the edge of the 3.2 mm hole
EDGE_CLEARANCE = 0.4                     # parts and vias; copper fills go to 0.2 mm (user's general rules)
COPPER_EDGE = 0.2

# ref: (x, y, rotation)   rotation in degrees counter-clockwise, as in KiCad
PLACE = {
    # back edge (x = 0): USB-C in the middle (mouth flush with the edge: its "PCB Edge" mark lies 3.67 mm in
    # front of the origin), D1 / D2 (3 mm THT) above it at the edge (user, 2026-12-08)
    'J1': (3.67, 43.0, 270),
    'D1': (2.6, 33.0, 90), 'D2': (2.6, 27.5, 90),
    # the other 3 mm THT LEDs below the USB-C at the back edge (D3 VTG, D9 RX, D10 TX): visible from the back,
    # and their through-hole pads stay out of the FT2232H's fan-out
    'D3': (2.6, 53.0, 90), 'D9': (2.6, 58.5, 90), 'D10': (2.6, 64.0, 90),
    'U2': (11.6, 43.0, 0),               # USBLC6 between the receptacle and the FT2232H
    'U1': (25.0, 36.0, 0),               # FT2232HL: USB on its left side, ADBUS / ACBUS below, BDBUS right
    'Y1': (13.0, 28.0, 0),
    'U4': (21.0, 23.0, 90),              # 93LC56B next to pins 61 ... 63
    'U3': (12.0, 62.0, 0),               # LP38690 (TO-252)
    # front edge: ADC terminal (replaces the BNC, user 2026-12-27): wire side flush with the edge (2.8 mm in front of
    # the pins); LA header 14 mm away from it, plastic body flush with the edge, pins outside
    'J8': (W - 2.8, 17.9, 90),
    # the analog input is a differential pair laid out in line (user 2026-12-27): J8, 10p, TVS, JP3, 20k, relay, ADC; both
    # tracks run through the pads, no side branches (ANALOG_PATHS). C56 / C57 face each other with their GND pads; D5 and
    # D4 side by side, GND pads down on the same level, the plus track passes under D5 (ANALOG_GND joins the GND pads)
    'C57': (88.4, 14.575, 270), 'C56': (88.4, 17.725, 90), 'D5': (85.0, 16.45, 270), 'D4': (80.3, 16.45, 90),
    'JP3': (76.15, 12.7, 180), 'R35': (72.75, 12.7, 180), 'R34': (72.75, 14.3, 180),
    # 1n at the ADC pins 5 / 6 (user 2026-12-27): signal pads facing each other, the pair runs through them
    'C59': (52.2, 9.0, 0), 'C60': (49.1, 9.0, 180),
    # supplies of the ADC: 100n directly at pins 16 / 14, 10u behind them
    'C46': (51.6, 17.4, 270), 'C48': (49.2, 17.4, 270), 'C44': (53.75, 17.9, 270), 'C47': (47.1, 17.9, 270),
    'J7': (W - 4.04, 40.9, 0),
    # target headers, upright, all in the lower half so that the JTAG lines stay away from the analog input: UPDI, ISP and
    # AVR JTAG in one line (axis x = 84), Cortex to the right of AVR JTAG below the LA header (user 2026-12-27)
    'J5': (84.0, 27.5, 0), 'J4': (94.5, 68.2, 0), 'J3': (82.73, 44.1, 0), 'J2': (82.73, 67.2, 0),
    # right-angle slide switches at the bottom side edge, lever outside (user 2026-12-27): SW2, SW3 flush with the
    # edge, SW1 0.75 mm behind it (its second pin row lies 0.35 mm behind its front)
    'SW1': (34.5, H - 4.4, 0), 'SW3': (48.5, H - 2.2, 0), 'SW2': (63.0, H - 2.2, 0),
    # ADC (AIN towards the front end on the right, SPI towards the FT2232H on the left)
    'U21': (50.0, 13.0, 180),
    'U22': (58.6, 23.0, 90),              # reference: output side (pins 5 ... 8) towards U21, not across the pair
    'C51': (55.1, 11.5, 0), 'C49': (55.1, 13.7, 0),      # REFCAP / REFIO: at the pins, on their side of the pair
    'U19': (74.0, 24.25, 270),
    'K1': (65.6, 13.3, 0),
    # logic analyzer: A side towards J7, B side towards the FT2232H
    'U20': (72.0, 33.0, 180),
    # translators, one TSSOP-14 per mode (2026-12-08), A side (FTDI) left, B side (target) right:
    # U5 JTAG / ISP, U6 SWD, U7 TPI / PIC, U8 UPDI; U9 reset driver, U16 VTG detect (turned: A side right)
    'U5': (42.0, 46.0, 0), 'U6': (56.0, 46.0, 0), 'U9': (69.0, 46.0, 0),
    'U7': (42.0, 58.0, 0), 'U8': (56.0, 58.0, 0), 'U16': (69.0, 58.0, 180),
    'U11': (38.0, 69.0, 0), 'U18': (47.0, 69.0, 0), 'U17': (65.0, 69.0, 0),
}
# decoupling (user, 2026-12-27): every capacitor as close as possible to its supply pin, and the supply reaches the
# capacitor pad first, then the pin.  cap: (IC, pin, side of the pin, direction signal pad -> GND pad, sideways shift);
# side None: the capacitor is in PLACE already, only its track is laid
UP, DOWN, LEFT, RIGHT = (0, -1), (0, 1), (-1, 0), (1, 0)
DECAPS = {
    'C6': ('U1', '4', LEFT, LEFT, -0.3), 'C4': ('U1', '9', LEFT, LEFT, 0.3), 'C16': ('U1', '12', LEFT, LEFT, 0.8),
    'C10': ('U1', '20', DOWN, DOWN, 0), 'C11': ('U1', '31', DOWN, DOWN, 0),
    'C17': ('U1', '37', RIGHT, RIGHT, 0), 'C12': ('U1', '42', RIGHT, RIGHT, 0),
    'C14': ('U1', '50', UP, UP, -0.35), 'C15': ('U1', '49', UP, UP, 0.95), 'C13': ('U1', '56', UP, UP, 0),
    'C18': ('U1', '64', UP, UP, 0), 'C19': ('U4', '6', UP, UP, -0.2),
    'C61': ('U2', '5', RIGHT, RIGHT, 0),
    'C1': ('U3', '3', DOWN, DOWN, 0), 'C2': ('U3', '1', UP, UP, 0),
    'C20': ('U5', '1', LEFT, UP, 0), 'C21': ('U5', '14', RIGHT, UP, 0),
    'C22': ('U6', '1', LEFT, UP, 0), 'C23': ('U6', '14', RIGHT, UP, 0),
    'C24': ('U7', '1', LEFT, UP, 0), 'C25': ('U7', '14', RIGHT, UP, 0),
    'C26': ('U8', '1', LEFT, UP, 0), 'C27': ('U8', '14', RIGHT, UP, 0),
    'C28': ('U9', '1', LEFT, UP, 0), 'C29': ('U9', '6', RIGHT, UP, 0),
    'C55': ('U11', '5', RIGHT, RIGHT, 0), 'C30': ('U18', '5', RIGHT, RIGHT, 0), 'C43': ('U17', '1', LEFT, UP, 0),
    'C31': ('U16', '1', RIGHT, DOWN, 0), 'C32': ('U16', '5', LEFT, LEFT, 0),
    'C54': ('U19', '5', DOWN, DOWN, 0), 'C52': ('U20', '1', RIGHT, DOWN, 0), 'C53': ('U20', '14', LEFT, DOWN, 0),
    'C58': ('U22', '2', DOWN, DOWN, 0),
    'C46': ('U21', '16', None, DOWN, 0), 'C48': ('U21', '14', None, DOWN, 0),
    'C49': ('U21', '2', None, RIGHT, 0), 'C51': ('U21', '4', None, RIGHT, 0),
}
# capacitor to pin where the plain way would leave the pad slanted
DECAP_PATHS = {'C16': [(19.33, 37.75), (18.15, 37.75), (17.85, 38.05), (17.85, 38.55)]}
# small parts that belong to a particular pin (otherwise: the nearest part in the schematic that shares a net)
HINT = {
    'C10': ('U1', '20'), 'C11': ('U1', '31'), 'C12': ('U1', '42'), 'C13': ('U1', '56'), 'C14': ('U1', '50'),
    'C19': ('U1', '31'), 'C15': ('U1', '49'), 'C16': ('U1', '12'), 'C17': ('U1', '37'), 'C18': ('U1', '64'),
    'C5': ('C4', '1'), 'C7': ('C6', '1'),
    'FB2': ('C5', '1'), 'FB3': ('C7', '1'), 'R4': ('U1', '6'), 'R5': ('U1', '14'),
    'C8': ('Y1', '1'), 'C9': ('Y1', '3'),
    'R6': ('U1', '63'), 'R7': ('U1', '62'), 'R8': ('U1', '61'), 'R9': ('U4', '1'),
    'C1': ('U3', '3'), 'C2': ('U3', '1'), 'FB1': ('J1', 'A4'), 'C3': ('J1', 'A4'),
    'R2': ('J1', 'A5'), 'R3': ('J1', 'B5'),
    'C44': ('U21', '16'), 'C46': ('U21', '16'), 'C47': ('U21', '14'), 'C48': ('U21', '14'), 'FB4': ('U21', '16'),
    'C49': ('U21', '2'), 'C50': ('U21', '4'), 'C51': ('U21', '4'), 'U22': ('U21', '2'), 'C58': ('U22', '2'),
    'R30': ('U21', '7'), 'R31': ('U21', '9'), 'R32': ('U21', '11'),
    'C43': ('U17', '1'), 'R28': ('U17', '5'), 'R29': ('U17', '4'),
    'R39': ('J7', '1'), 'R40': ('J7', '2'), 'R41': ('J7', '3'), 'R42': ('J7', '4'),
    'R43': ('U20', '13'), 'R44': ('U20', '12'), 'R45': ('U20', '11'), 'R46': ('U20', '10'), 'C52': ('U20', '1'), 'C53': ('U20', '14'),
    'U19': ('U20', '8'), 'C54': ('U19', '5'), 'R33': ('U19', '1'),
    'D4': ('J8', '1'), 'C56': ('J8', '1'), 'R34': ('J8', '1'), 'D5': ('J8', '2'), 'C57': ('J8', '2'),
    'R35': ('J8', '2'), 'JP3': ('J8', '2'),
    'R36': ('K1', '6'), 'R37': ('K1', '3'), 'D8': ('K1', '8'), 'Q1': ('K1', '8'), 'R38': ('K1', '8'),
}
# no small parts here: the line of target headers (room for the plugs), the texts at J8 and J7
RESERVED = ((13.9, 35.0, 15.5, 42.4), (13.4, 43.5, 17.6, 44.6), (14.4, 40.5, 17.6, 43.4), (70.3, 11.8, 77.0, 15.2), (77.0, 11.8, 92.0, 20.4), (54.9, 6.6, 61.0, 13.4), (47.0, 6.6, 56.5, 10.4), (78.8, 23.5, 89.2, H), (89.2, 57.5, W, 76.5), (89.5, 20.8, W, 22.9), (93.5, 36.8, 99.6, 38.9))
# the analog pair, F.Cu 0.2 mm, laid by hand and locked: from pad to pad in line, 0.25 mm apart from K1 to U21
ANALOG_PATHS = {
    '/ADC_IN_N': [(97.2, 15.4), (92.2, 15.4), (90.6, 15.4), (89.0, 13.8), (88.4, 13.8), (85.0, 13.8), (83.5, 13.8),
                  (82.4, 12.7), (76.15, 12.7), (73.575, 12.7)],
    '/ADC_IN_P': [(97.2, 17.9), (92.2, 17.9), (90.2, 17.9), (89.6, 18.5), (88.4, 18.5), (87.8, 18.5), (85.75, 16.45),
                  (83.7, 16.45), (81.55, 14.3), (80.3, 14.3), (73.575, 14.3)],
    '/AIN_N': [(71.925, 12.7), (69.1, 12.7), (67.1, 12.7), (66.65, 12.25), (63.6, 12.25), (63.35, 12.0), (60.836, 12.0),
               (55.986, 7.15), (50.45, 7.15), (50.1, 7.5), (50.1, 9.0), (50.1, 9.85), (50.325, 10.075), (50.325, 11.04)],
    '/AIN_P': [(71.925, 14.3), (71.5, 14.3), (71.0, 13.8), (67.6, 13.8), (66.5, 12.7), (62.1, 12.7), (60.9, 12.7),
               (55.8, 7.6), (51.55, 7.6), (51.2, 7.95), (51.2, 9.0), (51.2, 9.85), (50.975, 10.075), (50.975, 11.04)],
}
ANALOG_GND = (((88.4, 15.35), (88.4, 16.95), 0.8), ((85.0, 18.6), (80.3, 18.6), 1.0))      # C57 - C56, D5 - D4
# USB D+ / D- between U2 and U1, side by side on F.Cu without a via; D+ goes round C61.  With them the two supplies
# they would lock in: C4 and C61 get theirs through a via of their own.
USB_PATHS = {
    'Net-(U1-DM)': [(12.74, 42.05), (14.0, 42.05), (14.5, 41.55), (14.5, 35.75), (15.0, 35.25), (19.33, 35.25)],
    'Net-(U1-DP)': [(12.74, 43.95), (16.3, 43.95), (16.95, 43.3), (16.95, 41.5), (16.4, 40.95), (15.5, 40.95),
                    (14.95, 40.4), (14.95, 36.0), (15.2, 35.75), (19.33, 35.75)],
}
FEEDS = (('Net-(U1-VPLL)', [(17.2, 36.55), (17.2, 37.55)], 0.3), ('+5V', [(14.6, 43.0), (14.6, 42.3), (15.15, 41.75)], 0.4),
         ('GND', [(15.95, 43.0), (15.95, 41.95)], 0.3))
# no other track on F.Cu: the gap under R34 / R35
ANALOG_KEEPOUT = ((72.4, 12.2, 73.1, 14.8),)
ORDER_FIRST = ('C10', 'C11', 'C12', 'C13', 'C14', 'C15', 'C16', 'C17', 'C18', 'C19', 'C4', 'C6', 'C5', 'C7',
               'FB2', 'FB3', 'C8', 'C9', 'R4', 'R5')

POWER_MAX = 1.0                          # user's general rule: supplies 1 mm wide, where there is room (widen_power)
POWER_04 = ('+5V', 'VTG', '+5VA', 'Net-(C3-Pad1)', 'Net-(SW1A-B)')          # 0.4 mm
POWER_03 = ('+3V3', '+1V8', 'Net-(U1-VPLL)', 'Net-(U1-VPHY)', 'Net-(SW2-B)', 'GND')   # 0.3 mm
CLEARANCE = 0.2                          # user's general rule (2026-12-23)
VIA = (0.6, 0.3)

SILK = {'J2': 'AVR JTAG', 'J3': 'ISP', 'J4': 'Cortex', 'J5': 'UPDI', 'J7': 'LA',
        'SW1': '5V | 3V3', 'SW2': 'VTG | 3V3', 'SW3': 'on | off', 'JP3': 'GND'}


def mm(v):
    return pcbnew.FromMM(float(v))


def pt(x, y):
    return pcbnew.VECTOR2I(mm(x + OX), mm(y + OY))


def to_board(p):
    return pcbnew.ToMM(p.x) - OX, pcbnew.ToMM(p.y) - OY


def find(node, name):
    return [c for c in node if isinstance(c, list) and c and c[0] == S(name)]


# ============================================================================ netlist
def read_netlist():
    os.makedirs(os.path.join(ROOT, 'out'), exist_ok=True)
    path = os.path.join(ROOT, 'out', PROJECT + '.net')
    subprocess.run([KICAD_CLI, 'sch', 'export', 'netlist', '-o', path, os.path.join(ROOT, PROJECT + '.kicad_sch')],
                   check=True, capture_output=True)
    tree = parse(open(path, encoding='utf-8').read())
    comps = {}
    for c in find(find(tree, 'components')[0], 'comp'):
        ref = find(c, 'ref')[0][1]
        fields = {}
        for key in ('description', 'datasheet'):            # the schematic parity check compares them too
            node = find(c, key)
            if node and len(node[0]) > 1:
                fields[key.capitalize()] = node[0][1]
        for holder in find(c, 'fields'):
            for field in find(holder, 'field'):
                if len(field) > 2:
                    fields[find(field, 'name')[0][1]] = field[2]
        tstamps = find(c, 'tstamps')
        comps[ref] = {'value': find(c, 'value')[0][1], 'footprint': find(c, 'footprint')[0][1], 'fields': fields,
                      'tstamp': tstamps[0][1] if tstamps else None}
    nets = {}
    for net in find(find(tree, 'nets')[0], 'net'):
        name = find(net, 'name')[0][1]
        nets[name] = [(find(n, 'ref')[0][1], find(n, 'pin')[0][1]) for n in find(net, 'node')]
    return comps, nets


def schematic_positions():
    tree = parse(open(os.path.join(ROOT, PROJECT + '.kicad_sch'), encoding='utf-8').read())
    pos = {}
    for it in tree:
        if isinstance(it, list) and it and it[0] == S('symbol'):
            ref = [p[2] for p in find(it, 'property') if p[1] == 'Reference'][0]
            if not ref.startswith('#'):
                pos.setdefault(ref, tuple(float(v) for v in find(it, 'at')[0][1:3]))
    return pos


def width_of(name):
    if name in POWER_04:
        return 0.4
    return 0.2          # also POWER_03: 0.3 mm does not fit between the FT2232H's pins; widen_power does the rest


PLANE_3V3 = os.environ.get('PLANE_3V3', '0') == '1'       # try In2.Cu as a +3V3 plane; signals on two layers left 12 open


# ============================================================================ footprints
def load_footprint(lib_id):
    lib, name = lib_id.split(':')
    fp = pcbnew.FootprintLoad(os.path.join(ROOT if lib == PROJECT else KICAD_FP, lib + '.pretty'), name)
    if fp is None:
        raise RuntimeError('footprint not found: ' + lib_id)
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    return fp


def put(fp, x, y, rot):
    fp.SetOrientationDegrees(rot)
    fp.SetPosition(pt(x, y))


def courtyard(fp):
    xs, ys = [], []
    for item in fp.GraphicalItems():
        if item.GetLayer() == pcbnew.F_CrtYd:
            b = item.GetBoundingBox()
            xs += [b.GetLeft(), b.GetRight()]
            ys += [b.GetTop(), b.GetBottom()]
    if not xs:
        for pad in fp.Pads():
            b = pad.GetBoundingBox()
            xs += [b.GetLeft(), b.GetRight()]
            ys += [b.GetTop(), b.GetBottom()]
    return (pcbnew.ToMM(min(xs)) - OX, pcbnew.ToMM(min(ys)) - OY, pcbnew.ToMM(max(xs)) - OX, pcbnew.ToMM(max(ys)) - OY)


def fine_pitch(fp):
    pads = [p for p in fp.Pads() if p.IsOnCopperLayer()]
    return len(pads) >= 6 and any(pcbnew.ToMM(min(p.GetSize().x, p.GetSize().y)) <= 0.65 for p in pads)


def pad_xy(fp, number):
    for pad in fp.Pads():
        if pad.GetNumber() == number:
            return to_board(pad.GetPosition())
    raise KeyError((fp.GetReference(), number))


class Placer:
    """Greedy placement of small parts: each as near to its target as free space allows."""
    STEP = 0.25

    def __init__(self):
        s = self.STEP
        self.nx, self.ny = int(round(W / s)) + 1, int(round(H / s)) + 1
        self.xs = np.arange(self.nx) * s
        self.ys = np.arange(self.ny) * s
        X, Y = np.meshgrid(self.xs, self.ys)
        self.occ = (X < EDGE_CLEARANCE) | (X > W - EDGE_CLEARANCE) | (Y < EDGE_CLEARANCE) | (Y > H - EDGE_CLEARANCE)
        for cx, cy in CORNERS:
            self.occ |= (X - cx) ** 2 + (Y - cy) ** 2 < (CORNER_R + EDGE_CLEARANCE) ** 2

    def cells(self, x0, y0, x1, y1):
        s = self.STEP
        return (max(0, int(math.floor(y0 / s))), min(self.ny, int(math.ceil(y1 / s)) + 1),
                max(0, int(math.floor(x0 / s))), min(self.nx, int(math.ceil(x1 / s)) + 1))

    def mark(self, rect, pad=0.0):
        j0, j1, i0, i1 = self.cells(rect[0] - pad, rect[1] - pad, rect[2] + pad, rect[3] + pad)
        self.occ[j0:j1, i0:i1] = True

    def mark_circle(self, x, y, r):
        X, Y = np.meshgrid(self.xs, self.ys)
        self.occ |= (X - x) ** 2 + (Y - y) ** 2 < r * r

    def best(self, rel, target, margin):
        """Origin nearest to target where rect rel (relative to the origin) plus margin is free."""
        s = self.STEP
        S_ = np.zeros((self.ny + 1, self.nx + 1), dtype=np.int32)
        S_[1:, 1:] = self.occ.cumsum(0).cumsum(1)
        a0 = int(math.floor((rel[0] - margin) / s)); a1 = int(math.ceil((rel[2] + margin) / s))
        b0 = int(math.floor((rel[1] - margin) / s)); b1 = int(math.ceil((rel[3] + margin) / s))
        i = np.arange(max(0, -a0), min(self.nx, self.nx - 1 - a1))
        j = np.arange(max(0, -b0), min(self.ny, self.ny - 1 - b1))
        if len(i) == 0 or len(j) == 0:
            return None
        I, J = np.meshgrid(i, j)
        count = S_[J + b1 + 1, I + a1 + 1] - S_[J + b0, I + a1 + 1] - S_[J + b1 + 1, I + a0] + S_[J + b0, I + a0]
        free = count == 0
        if not free.any():
            return None
        cx = (rel[0] + rel[2]) / 2; cy = (rel[1] + rel[3]) / 2
        d = (I * s + cx - target[0]) ** 2 + (J * s + cy - target[1]) ** 2
        d[~free] = np.inf
        k = np.unravel_index(np.argmin(d), d.shape)
        return float(I[k] * s), float(J[k] * s)


# ============================================================================ build
def build_board(comps, nets):
    board = pcbnew.BOARD()
    board.SetFileName(os.path.join(ROOT, PROJECT + '.kicad_pcb'))
    settings = board.GetDesignSettings()
    settings.SetCopperLayerCount(4)
    settings.m_CopperEdgeClearance = mm(COPPER_EDGE)
    settings.m_MinClearance = mm(CLEARANCE)
    settings.m_TrackMinWidth = mm(0.2)
    settings.m_ViasMinSize = mm(VIA[0])
    settings.m_MinThroughDrill = mm(VIA[1])
    ns = settings.m_NetSettings
    default = ns.GetDefaultNetclass()
    default.SetClearance(mm(CLEARANCE)); default.SetTrackWidth(mm(0.2))
    default.SetViaDiameter(mm(VIA[0])); default.SetViaDrill(mm(VIA[1]))
    for cname, width in (('Power04', 0.4), ('Power03', 0.3)):
        nc = pcbnew.NETCLASS(cname)
        nc.SetClearance(mm(CLEARANCE)); nc.SetTrackWidth(mm(width))
        nc.SetViaDiameter(mm(VIA[0])); nc.SetViaDrill(mm(VIA[1]))
        ns.SetNetclass(cname, nc)
    nc = pcbnew.NETCLASS('DIFF')
    nc.SetClearance(mm(CLEARANCE)); nc.SetTrackWidth(mm(0.2)); nc.SetDiffPairWidth(mm(0.2)); nc.SetDiffPairGap(mm(0.25))
    nc.SetViaDiameter(mm(VIA[0])); nc.SetViaDrill(mm(VIA[1]))
    ns.SetNetclass('DIFF', nc)
    for name in ANALOG_PATHS:
        ns.SetNetclassPatternAssignment(name, 'DIFF')
    for name in POWER_04:
        ns.SetNetclassPatternAssignment(name, 'Power04')
    for name in POWER_03:
        ns.SetNetclassPatternAssignment(name, 'Power03')

    net_items, pad_net, part_nets = {}, {}, {}
    for name, nodes in nets.items():
        item = pcbnew.NETINFO_ITEM(board, name)
        board.Add(item)
        net_items[name] = item
        for ref, pin in nodes:
            pad_net[(ref, pin)] = name
            part_nets.setdefault(ref, set()).add(name)

    footprints = {}
    for ref, info in sorted(comps.items()):
        fp = load_footprint(info['footprint'])
        fp.SetReference(ref)
        fp.SetValue(info['value'])
        if info['tstamp']:
            fp.SetPath(pcbnew.KIID_PATH('/' + info['tstamp']))
        board.Add(fp)
        for key, value in info['fields'].items():
            if key in ('Footprint', 'Reference', 'Value'):
                continue
            if not fp.HasField(key):
                fp.SetField(key, value)
            fp.GetField(key).SetText(value)
            fp.GetField(key).SetVisible(False)
        for pad in fp.Pads():
            pad.SetThermalSpokeAngleDegrees(90.0)
            name = pad_net.get((ref, pad.GetNumber()))
            if name:
                pad.SetNet(net_items[name])
        footprints[ref] = fp
    for ref, (x, y) in HOLES.items():
        fp = load_footprint(HOLE_FP)
        fp.SetReference(ref); fp.SetValue('M3')
        fp.SetBoardOnly(True)
        fp.Reference().SetVisible(False)
        board.Add(fp)
        put(fp, x, y, 0)
        footprints[ref] = fp
    return board, footprints, net_items, pad_net, part_nets


def pad_box(fp, number):
    """Copper of a pad: (x0, y0, x1, y1) in board coordinates."""
    b = next(p for p in fp.Pads() if p.GetNumber() == number).GetBoundingBox()
    (x0, y0), (x1, y1) = to_board(pcbnew.VECTOR2I(b.GetLeft(), b.GetTop())), to_board(pcbnew.VECTOR2I(b.GetRight(), b.GetBottom()))
    return x0, y0, x1, y1


def place_decaps(footprints):
    """DECAPS: every capacitor at its pin, moved outwards only as far as the courtyards demand."""
    fixed = [courtyard(footprints[r]) for r in list(PLACE) + list(HOLES)]
    done = []
    for cap, (ic, pin, side, gnd, shift) in DECAPS.items():
        if side is None:
            continue
        fp, box = footprints[cap], pad_box(footprints[ic], pin)
        cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
        put(fp, 0.0, 0.0, {RIGHT: 0, UP: 90, LEFT: 180, DOWN: 270}[gnd])
        s = pad_box(fp, '1')                                     # pad 1 is the supply side of every capacitor
        sx, sy = (s[0] + s[2]) / 2, (s[1] + s[3]) / 2
        gap = 0.3 if ic != 'U1' else 0.55                        # FT2232H: room for the neighbours to turn away
        while True:
            if side[0]:
                x = (box[2] if side[0] > 0 else box[0]) + side[0] * (gap + (s[2] - s[0]) / 2) - sx
                y = cy + shift - sy
            else:
                y = (box[3] if side[1] > 0 else box[1]) + side[1] * (gap + (s[3] - s[1]) / 2) - sy
                x = cx + shift - sx
            put(fp, x, y, {RIGHT: 0, UP: 90, LEFT: 180, DOWN: 270}[gnd])
            c = courtyard(fp)
            hit = [f for f in fixed if c[0] < f[2] - 0.01 and c[2] > f[0] + 0.01 and c[1] < f[3] - 0.01 and c[3] > f[1] + 0.01]
            if not hit:
                break
            gap += 0.05
            if gap > 2.5:
                raise RuntimeError('no room for %s at %s.%s' % (cap, ic, pin))
        fixed.append(c)
        done.append(cap)
    return done


def decap_tracks(board, footprints, net_items, pad_net, wide=False):
    """The last piece of every supply: capacitor pad -> IC pin, straight out of both pads."""
    for cap, (ic, pin, side, gnd, shift) in DECAPS.items():
        a, c = pad_box(footprints[ic], pin), pad_box(footprints[cap], '1')
        net = pad_net[(ic, pin)]
        assert net == pad_net[(cap, '1')], (cap, ic, pin, net, pad_net[(cap, '1')])
        if side is None:
            dx = max(c[0] - a[2], a[0] - c[2]); dy = max(c[1] - a[3], a[1] - c[3])
            side = (math.copysign(1, c[0] - a[0]), 0) if dx > dy else (0, math.copysign(1, c[1] - a[1]))
        w = 0.2 if min(a[2] - a[0], a[3] - a[1]) < 0.35 else 0.3
        k = 1 if side[0] else 0                                  # the sideways axis
        if wide:                                                 # as wide as the pin, where the way is straight
            m = (a[k] + a[k + 2]) / 2
            w2 = math.floor(min(1.0, a[k + 2] - a[k], 2 * (m - c[k]), 2 * (c[k + 2] - m)) * 20 + 1e-6) / 20 - 0.0
            w = max(w, w2 if c[k] + w2 / 2 <= m <= c[k + 2] - w2 / 2 else 0)
        p = [(a[0] + a[2]) / 2, (a[1] + a[3]) / 2]
        e = 0.0 if wide and w > 0.3 else 0.05
        lo, hi = c[k] + w / 2 + e, c[k + 2] - w / 2 - e
        q = list(p)
        q[k] = min(max(p[k], lo), hi)
        d, s = abs(q[k] - p[k]), side[1 - k]
        q[1 - k] = (c[1 - k] + c[3 - k]) / 2
        path = [tuple(p)]
        if d > 1e-6:
            e = a[3 - k] if s > 0 else a[1 - k]                  # pin edge, then 0.1 mm straight, then 45 degrees
            m1, m2 = list(p), list(q)
            m1[1 - k] = e + s * 0.1
            m2[1 - k] = e + s * (0.1 + d)
            path += [tuple(m1), tuple(m2)]
        path.append(tuple(q))
        path = DECAP_PATHS.get(cap, path)
        for u, v in zip(path, path[1:]):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(pt(*u)); t.SetEnd(pt(*v)); t.SetWidth(mm(w)); t.SetLayer(pcbnew.F_Cu)
            t.SetNet(net_items[net]); t.SetLocked(True)
            board.Add(t)


def hide_pins(board, footprints, net_items):
    """The router must reach the capacitor, not the IC pin: the pins of DECAPS lose their net while it runs, and their
    tracks become keep-outs.  show_pins puts both back."""
    rules = []
    for x0, y0, x1, y1 in ANALOG_KEEPOUT:
        z = pcbnew.ZONE(board)
        z.SetIsRuleArea(True); z.SetLayer(pcbnew.F_Cu)
        z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True); z.SetDoNotAllowPads(False)
        z.SetDoNotAllowFootprints(False); z.SetDoNotAllowZoneFills(False)
        o = z.Outline(); o.NewOutline()
        for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            o.Append(mm(x + OX), mm(y + OY))
        board.Add(z)
        rules.append(z)
    for cap, (ic, pin, *_) in DECAPS.items():
        a, c = pad_box(footprints[ic], pin), pad_box(footprints[cap], '1')
        name = next(p for p in footprints[ic].Pads() if p.GetNumber() == pin).GetNetname()

        def inside(p, b):
            return b[0] - 0.01 <= p[0] <= b[2] + 0.01 and b[1] - 0.01 <= p[1] <= b[3] + 0.01
        lo = [min(a[k], c[k]) - 0.01 for k in (0, 1)]
        hi = [max(a[k], c[k]) + 0.01 for k in (2, 3)]
        gone = [t for t in board.GetTracks() if t.Type() == pcbnew.PCB_TRACE_T and t.IsLocked() and t.GetNetname() == name
                and all(inside(to_board(q), (*lo, *hi)) for q in (t.GetStart(), t.GetEnd()))]
        assert gone, (cap, ic, pin)
        # no other track between capacitor and pin: a gap up to 0.6 mm is too narrow for one anyway; a keep-out must stay
        # clear of the pads, a pad that touches one cannot be routed at all
        k = 0 if max(c[0] - a[2], a[0] - c[2]) > max(c[1] - a[3], a[1] - c[3]) else 1
        g0, g1 = min(a[k + 2], c[k + 2]), max(a[k], c[k])
        if g1 - g0 > 0.6:
            q = [to_board(v) for u in gone for v in (u.GetStart(), u.GetEnd())]
            side = (a[1 - k] + a[3 - k]) / 2 if len(gone) == 1 else sum(v[1 - k] for v in q) / len(q)
            lo2, hi2 = [0, 0], [0, 0]
            lo2[k], hi2[k] = (g0 + g1) / 2 - 0.05, (g0 + g1) / 2 + 0.05
            lo2[1 - k], hi2[1 - k] = side - 0.1, side + 0.1
            z = pcbnew.ZONE(board)
            z.SetIsRuleArea(True); z.SetLayer(pcbnew.F_Cu)
            z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True); z.SetDoNotAllowPads(False)
            z.SetDoNotAllowFootprints(False); z.SetDoNotAllowZoneFills(False)
            o = z.Outline(); o.NewOutline()
            for x, y in ((lo2[0], lo2[1]), (hi2[0], lo2[1]), (hi2[0], hi2[1]), (lo2[0], hi2[1])):
                o.Append(mm(x + OX), mm(y + OY))
            board.Add(z)
            rules.append(z)
        for t in gone:
            board.Delete(t)
        for p in footprints[ic].Pads():
            if p.GetNumber() == pin:
                p.SetNetCode(0)
    return rules


def show_pins(board, footprints, net_items, pad_net, rules, wide=False):
    for z in rules:
        board.Delete(z)
    for cap, (ic, pin, *_) in DECAPS.items():
        for p in footprints[ic].Pads():
            if p.GetNumber() == pin:
                p.SetNet(net_items[pad_net[(ic, pin)]])
    decap_tracks(board, footprints, net_items, pad_net, wide)


def place(board, footprints, nets, pad_net, part_nets):
    for ref, (x, y, rot) in PLACE.items():
        put(footprints[ref], x, y, rot)
    placer = Placer()
    for ref in PLACE:
        fp = footprints[ref]
        ring = 1.2 if fine_pitch(fp) else 0.0
        if ref == 'U1':
            ring = 1.8
        x0, y0, x1, y1 = courtyard(fp)
        placer.mark((x0 - ring, y0 - ring, x1 + ring, y1 + ring), 0.1)
    for ref, (x, y) in HOLES.items():
        placer.mark_circle(x, y, HOLE_KEEP + 0.4)
    # in front of the USB-C pin row: room for the pins to fan out
    usb = [to_board(p.GetPosition()) for p in footprints['J1'].Pads() if p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD]
    ux = max(x for x, y in usb)
    placer.mark((ux, min(y for x, y in usb) - 0.5, ux + 1.6, max(y for x, y in usb) + 0.5))

    for rect in RESERVED:
        placer.mark(rect)
    for ref in place_decaps(footprints):
        PLACE[ref] = (*to_board(footprints[ref].GetPosition()), footprints[ref].GetOrientationDegrees())
        placer.mark(courtyard(footprints[ref]), 0.1)

    spos = schematic_positions()
    placed = set(PLACE)
    todo = [r for r in footprints if r not in placed and not r.startswith('H')]

    def owner(ref):
        """(ref, pin) of the placed part this one belongs to."""
        if ref in HINT:
            return HINT[ref]
        best = None
        for name in sorted(part_nets.get(ref, ())):
            if name == 'GND':
                continue
            for r, p in nets[name]:
                if r == ref or r not in placed or r[0] in 'RC' and not r.startswith('RN'):
                    continue
                d = math.dist(spos.get(ref, (0, 0)), spos.get(r, (1e4, 1e4)))
                if best is None or d < best[0]:
                    best = (d, r, p)
        return (best[1], best[2]) if best else None

    def order_key(ref):
        o = owner(ref)
        return (0 if ref in ORDER_FIRST else 1 if o and o[0] in placed else 2,
                ORDER_FIRST.index(ref) if ref in ORDER_FIRST else 0, ref)

    while todo:
        todo.sort(key=order_key)
        ref = todo.pop(0)
        fp = footprints[ref]
        o = owner(ref)
        if o and o[0] in placed:
            tx, ty = pad_xy(footprints[o[0]], o[1])
            anchor_net = pad_net.get(o)
        else:
            tx, ty, anchor_net = W / 2, H / 2, None
        npads = len(list(fp.Pads()))
        margin = 0.35 if npads <= 3 else 0.6
        options = []
        for rot in (0, 90, 180, 270):
            put(fp, 0.0, 0.0, rot)
            rel = courtyard(fp)
            spot = placer.best(rel, (tx, ty), margin)
            if spot is None:
                continue
            put(fp, spot[0], spot[1], rot)
            # the pad on the owner's net as close as possible to the owner's pin, the others pointing away
            cost = math.dist(((rel[0] + rel[2]) / 2 + spot[0], (rel[1] + rel[3]) / 2 + spot[1]), (tx, ty))
            for pad in fp.Pads():
                if anchor_net and pad_net.get((ref, pad.GetNumber())) == anchor_net:
                    cost += 0.5 * math.dist(to_board(pad.GetPosition()), (tx, ty))
            options.append((cost, rot, spot))
        if not options:
            raise RuntimeError('no room for ' + ref)
        cost, rot, spot = min(options)
        put(fp, spot[0], spot[1], rot)
        x0, y0, x1, y1 = courtyard(fp)
        placer.mark((x0, y0, x1, y1), margin)
        placed.add(ref)
        PLACE[ref] = (round(spot[0], 3), round(spot[1], 3), rot)


def analog_pair(board, net_items):
    pieces = [(net, a, b, 0.2) for paths in (ANALOG_PATHS, USB_PATHS) for net, path in paths.items()
              for a, b in zip(path, path[1:])]
    for net, path, w in FEEDS:
        pieces += [(net, a, b, w) for a, b in zip(path, path[1:])]
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(pt(*path[-1])); via.SetViaType(pcbnew.VIATYPE_THROUGH)
        via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        via.SetWidth(pcbnew.F_Cu, mm(VIA[0])); via.SetDrill(mm(VIA[1]))
        via.SetNet(net_items[net]); via.SetLocked(True)
        board.Add(via)
    for net, a, b, width in pieces + [('GND', a, b, w) for a, b, w in ANALOG_GND]:
        t = pcbnew.PCB_TRACK(board)
        t.SetStart(pt(*a)); t.SetEnd(pt(*b)); t.SetWidth(mm(width)); t.SetLayer(pcbnew.F_Cu)
        t.SetNet(net_items[net]); t.SetLocked(True)
        board.Add(t)


def ground_vias(board, footprints, pad_net, net_items):
    """A short stub and a via into the In1 plane next to the ground pads of the simple parts (locked, so
    Freerouting keeps them); the fine pitch QFP pins are left to Freerouting.  Returns the number of vias."""
    gnd = net_items['GND']
    boxes = []                                       # copper of every pad: (x0, y0, x1, y1, net)
    for ref, fp in footprints.items():
        for pad in fp.Pads():
            b = pad.GetBoundingBox()
            boxes.append((pcbnew.ToMM(b.GetLeft()) - OX, pcbnew.ToMM(b.GetTop()) - OY,
                          pcbnew.ToMM(b.GetRight()) - OX, pcbnew.ToMM(b.GetBottom()) - OY,
                          pad_net.get((ref, pad.GetNumber()))))
    vias = [path[-1] for _, path, _ in FEEDS]
    hand = [(n, q, 0.1) for paths in (ANALOG_PATHS, USB_PATHS) for n, q in paths.items()] + [(n, q, w / 2) for n, q, w in FEEDS]
    for n, path, r in hand:                          # the tracks laid by hand, as a chain of small boxes
        for a, c in zip(path, path[1:]):
            k = max(1, int(math.dist(a, c) / 0.1))
            for i in range(k + 1):
                x, y = a[0] + (c[0] - a[0]) * i / k, a[1] + (c[1] - a[1]) * i / k
                boxes.append((x - r, y - r, x + r, y + r, n))

    def box_dist(px, py, b):
        dx = max(b[0] - px, 0, px - b[2]); dy = max(b[1] - py, 0, py - b[3])
        return math.hypot(dx, dy)

    def seg_box_dist(a, c, b):
        return min(box_dist(a[0] + (c[0] - a[0]) * t / 8, a[1] + (c[1] - a[1]) * t / 8, b) for t in range(9))

    def free(v, stub_from):
        if not (EDGE_CLEARANCE + 0.5 < v[0] < W - EDGE_CLEARANCE - 0.5 and EDGE_CLEARANCE + 0.5 < v[1] < H - EDGE_CLEARANCE - 0.5):
            return False
        if any(math.dist(v, h) < HOLE_KEEP + 0.4 for h in HOLES.values()):
            return False
        if any(math.dist(v, c) < CORNER_R + EDGE_CLEARANCE + 0.5 for c in CORNERS):
            return False
        for b in boxes:
            if b[4] == 'GND':
                if box_dist(v[0], v[1], b) < 0.05 and not (b[0] <= stub_from[0] <= b[2] and b[1] <= stub_from[1] <= b[3]):
                    return False                     # not on top of another ground pad either
                continue
            if box_dist(v[0], v[1], b) < VIA[0] / 2 + CLEARANCE + 0.1:
                return False
            if seg_box_dist(stub_from, v, b) < 0.15 + CLEARANCE + 0.05:
                return False
        return all(math.dist(v, (x, y)) >= VIA[0] + CLEARANCE + 0.05 for x, y in vias)

    def add_via(x, y):
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(pt(x, y))
        via.SetViaType(pcbnew.VIATYPE_THROUGH)
        via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        try:
            via.SetWidth(pcbnew.F_Cu, mm(VIA[0]))
        except TypeError:
            via.SetWidth(mm(VIA[0]))
        via.SetDrill(mm(VIA[1]))
        via.SetNet(gnd)
        via.SetLocked(True)
        board.Add(via)
        vias.append((x, y))

    for ref, fp in sorted(footprints.items()):
        if ref == 'U1' or ref.startswith('H'):
            continue
        cx, cy = to_board(fp.GetPosition())
        for pad in fp.Pads():
            if pad_net.get((ref, pad.GetNumber())) != 'GND' or pad.GetAttribute() != pcbnew.PAD_ATTRIB_SMD:
                continue
            if ref == 'U21' and pad.GetNumber() == '17':           # exposed pad: four vias in the pad
                for dx in (-0.68, 0.68):
                    for dy in (-0.68, 0.68):
                        add_via(cx + dx, cy + dy)
                continue
            px, py = to_board(pad.GetPosition())
            b = pad.GetBoundingBox()
            hx = pcbnew.ToMM(b.GetWidth()) / 2; hy = pcbnew.ToMM(b.GetHeight()) / 2
            ox, oy = px - cx, py - cy                                # outward from the part
            if abs(ox) >= abs(oy):
                dirs = [(math.copysign(1, ox or 1), 0), (0, 1), (0, -1)]
            else:
                dirs = [(0, math.copysign(1, oy or 1)), (1, 0), (-1, 0)]
            done = False
            for dx, dy in dirs:
                half = hx if dx else hy
                for extra in (0.55, 0.8, 1.1, 1.5):
                    v = (round(px + dx * (half + extra), 3), round(py + dy * (half + extra), 3))
                    if free(v, (px, py)):
                        track = pcbnew.PCB_TRACK(board)
                        track.SetStart(pt(px, py)); track.SetEnd(pt(*v))
                        track.SetWidth(mm(0.3)); track.SetLayer(pcbnew.F_Cu)
                        track.SetNet(gnd); track.SetLocked(True)
                        board.Add(track)
                        add_via(*v)
                        done = True
                        break
                if done:
                    break
    return len(vias) - len(FEEDS)


def outline_points(n=24):
    """Board outline as a polygon: rectangle W x H with a concave quarter circle R = CORNER_R at every corner."""
    r = CORNER_R
    pts = []
    # corner centre, start angle, end angle (degrees, y down): walk clockwise on the sheet
    for (cx, cy), a0, a1 in (((0.0, 0.0), 90.0, 0.0), ((W, 0.0), 180.0, 90.0), ((W, H), 270.0, 180.0),
                             ((0.0, H), 0.0, -90.0)):
        for k in range(n + 1):
            a = math.radians(a0 + (a1 - a0) * k / n)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def add_edge_cuts(board):
    r = CORNER_R
    arcs = (((0.0, 0.0), 90.0, 0.0), ((W, 0.0), 180.0, 90.0), ((W, H), 270.0, 180.0), ((0.0, H), 0.0, -90.0))
    ends = []
    for (cx, cy), a0, a1 in arcs:
        p = [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))) for a in (a0, (a0 + a1) / 2, a1)]
        arc = pcbnew.PCB_SHAPE(board)
        arc.SetShape(pcbnew.SHAPE_T_ARC)
        arc.SetArcGeometry(pt(*p[0]), pt(*p[1]), pt(*p[2]))
        arc.SetLayer(pcbnew.Edge_Cuts); arc.SetWidth(mm(0.1))
        board.Add(arc)
        ends.append((p[0], p[2]))
    for k in range(4):                       # straight edges between the arcs
        line = pcbnew.PCB_SHAPE(board)
        line.SetShape(pcbnew.SHAPE_T_SEGMENT)
        line.SetStart(pt(*ends[k][1])); line.SetEnd(pt(*ends[(k + 1) % 4][0]))
        line.SetLayer(pcbnew.Edge_Cuts); line.SetWidth(mm(0.1))
        board.Add(line)


def add_outline_and_zones(board, net_items, layers):
    add_edge_cuts(board)
    for layer, priority in layers:
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        poly = z.Outline()
        poly.NewOutline()
        for x, y in outline_points():
            poly.Append(mm(x + OX), mm(y + OY))
        name = '+3V3' if layer == pcbnew.In2_Cu else 'GND'
        z.SetNet(net_items[name])
        z.SetZoneName(name + ' ' + board.GetLayerName(layer))
        z.SetAssignedPriority(priority)
        z.SetLocalClearance(mm(CLEARANCE))
        z.SetMinThickness(mm(0.2))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(mm(0.3)); z.SetThermalReliefSpokeWidth(mm(0.4))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        board.Add(z)
    for ref, (x, y) in HOLES.items():          # 2 mm copper-free around each screw hole (the plated ring stays)
        z = pcbnew.ZONE(board)
        z.SetIsRuleArea(True)
        ls = pcbnew.LSET()
        for layer in (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu):
            ls.AddLayer(layer)
        z.SetLayerSet(ls)
        poly = z.Outline()
        poly.NewOutline()
        for k in range(32):
            a = 2 * math.pi * k / 32
            poly.Append(mm(x + OX + HOLE_KEEP * math.cos(a)), mm(y + OY + HOLE_KEEP * math.sin(a)))
        z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True); z.SetDoNotAllowZoneFills(True)
        z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False)
        z.SetZoneName('keep-out ' + ref)
        board.Add(z)


def text(board, string, x, y, size=1.0, angle=0):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(string)
    t.SetPosition(pt(x, y))
    t.SetLayer(pcbnew.F_SilkS)
    t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
    t.SetTextThickness(mm(size * 0.15))
    t.SetTextAngleDegrees(angle)
    board.Add(t)


def silk(board, footprints):
    for ref, label in SILK.items():
        x0, y0, x1, y1 = courtyard(footprints[ref])
        if ref == 'J7':
            text(board, label, 96.0, 38.0, 1.0)
            footprints[ref].Reference().SetVisible(False)
        elif ref == 'JP3':                      # above it is the screw hole
            text(board, label, x1 + 1.7, 10.2, 0.9)
        elif ref == 'J5':
            text(board, label, (x0 + x1) / 2, y0 - 0.9, 0.9)
            footprints[ref].Reference().SetPosition(pt(x0 - 1.4, (y0 + y1) / 2))
        else:                                   # above the reference
            up = footprints[ref].Reference().GetBoundingBox()
            text(board, label, (x0 + x1) / 2, min(y0, pcbnew.ToMM(up.GetTop()) - OY) - 0.7, 0.9)
    text(board, 'FtdiDebugger  2026-12-27', 38.0, 2.0, 1.2)
    text(board, 'USB', 2.4, 36.6, 0.9)
    text(board, 'ADC 12 / 37 V', 94.5, 21.9, 0.9)
    text(board, '+', 89.1, 19.9, 0.8)
    text(board, '-', 89.1, 12.6, 0.8)


# ============================================================================ Freerouting
def block_end(s, start):
    depth = 0
    for k in range(start, len(s)):
        if s[k] == '(':
            depth += 1
        elif s[k] == ')':
            depth -= 1
            if depth == 0:
                return k + 1
    raise ValueError('unbalanced')


def adapt_dsn(src, dst, nets):
    s = open(src, encoding='utf-8').read()
    s = re.sub(r'(\(layer In1\.Cu\s+\(type )signal\)', lambda m: m.group(1) + 'power)', s)
    if PLANE_3V3:
        s = re.sub(r'(\(layer In2\.Cu\s+\(type )signal\)', lambda m: m.group(1) + 'power)', s)
    s = s.replace('(via "Via[0-3]_600:300_um")', '(via "Via[0-3]_600:300_um")')
    while True:                                   # KiCad's classes out, ours in
        m = re.search(r'\n    \(class ', s)
        if not m:
            break
        k0 = m.start() + 1
        s = s[:k0] + s[block_end(s, k0 + 4):].lstrip('\n')
    c0 = s.rindex('  )', 0, s.index('  (wiring'))
    groups = {}
    for name in sorted(nets):
        if name.startswith('unconnected') or len(nets[name]) < 2:
            continue
        raw = '"%s"' % name if re.search(r'[\s()"{}]', name) or name != name.strip() else name
        layers = ('F.Cu', 'B.Cu') if PLANE_3V3 else ('F.Cu', 'In2.Cu', 'B.Cu')
        if name == 'GND':
            layers += ('In1.Cu',)
        elif name == '+3V3' and PLANE_3V3:
            layers += ('In2.Cu',)
        groups.setdefault((width_of(name), layers), []).append(raw)
    text_ = []
    for k, ((w, layers), members) in enumerate(sorted(groups.items())):
        text_.append('    (class c%d %s\n      (circuit\n        (use_via "Via[0-3]_600:300_um")\n'
                     '        (use_layer %s)\n      )\n      (rule\n        (width %d)\n        (clearance %d)\n'
                     '      )\n    )\n' % (k, ' '.join(members), ' '.join(layers), int(round(w * 1000)),
                                         int(round(CLEARANCE * 1000)) + int(os.environ.get('ROUTE_EXTRA', '10'))))
    s = s[:c0] + ''.join(text_) + s[c0:]
    open(dst, 'w', encoding='utf-8').write(s)


def freeroute(board, work, nets, minutes):
    """One Freerouting run on what is still open; returns the number of open connections it reports."""
    if not JAR or not os.path.exists(JAR):
        sys.exit('set FREEROUTING_JAR to freerouting-2.1.0.jar')
    dsn0, dsn, ses = (os.path.join(work, n) for n in ('kicad.dsn', PROJECT + '.dsn', PROJECT + '.ses'))
    pcbnew.ExportSpecctraDSN(board, dsn0)
    adapt_dsn(dsn0, dsn, nets)
    if os.path.exists(ses):
        os.remove(ses)
    started = time.time()
    # only the time limit works (pass limits are overridden by freerouting.json); no telemetry
    cmd = [JAVA, '-jar', JAR, '-de', dsn, '-do', ses, '--gui.enabled=false',
           '--router.job_timeout=00:%02d:00' % minutes,
           '--usage_and_diagnostic_data.disable_analytics=true', '--profile.allow_telemetry=false',
           '--profile.allow_contact=false']
    log = subprocess.run(cmd, cwd=work, check=True, capture_output=True, text=True, encoding='utf-8', errors='replace')
    open(os.path.join(work, 'freerouting.log'), 'a', encoding='utf-8').write(log.stdout + log.stderr)
    counts = re.findall(r'\((\d+) unrouted\)', log.stdout)
    unrouted = int(counts[-1]) if counts else 0
    print('Freerouting: %.0f s, %d open' % (time.time() - started, unrouted), flush=True)
    if not pcbnew.ImportSpecctraSES(board, ses):
        sys.exit('session import failed')
    return unrouted


def on_board(p, r):
    """Is a round spot (centre and radius in nanometres, board file coordinates) clear of the outline and the screw holes?"""
    x, y, r = pcbnew.ToMM(int(p[0])) - OX, pcbnew.ToMM(int(p[1])) - OY, r / 1e6
    return min(x, W - x, y, H - y) >= r + COPPER_EDGE + 0.005 \
        and all(math.dist((x, y), c) >= CORNER_R + r + COPPER_EDGE + 0.005 for c in CORNERS) \
        and all(math.dist((x, y), h) >= HOLE_KEEP + r for h in HOLES.values())


# ============================================================================ supplies: as wide as the room allows
def widen_power(board):
    """Supply tracks up to POWER_MAX: every straight track is cut into 0.5 mm steps, each step gets the largest
    width that keeps CLEARANCE to foreign copper; on a pad not wider than the pad."""
    names = set(POWER_04) | set(POWER_03)
    levels = (1.0, 0.8, 0.6, 0.5, 0.4)
    T = pcbnew.ToMM
    obstacles = {}                                    # layer -> list of [x0, y0, x1, y1, kind, geometry, net]

    def add(layer, bb, geo, net):
        obstacles.setdefault(layer, []).append((bb, geo, net))

    layers = (pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)
    pads = []
    for pad in board.GetPads():
        b = pad.GetBoundingBox()
        box = (T(b.GetLeft()), T(b.GetTop()), T(b.GetRight()), T(b.GetBottom()))
        hole = T(pad.GetDrillSizeX()) / 2
        c = pad.GetPosition()
        for layer in layers:
            if pad.IsOnLayer(layer):
                add(layer, box, ('box', box, 0.0), pad.GetNetname() or '(pad)')
                pads.append((layer, box, pad.GetNetname(), min(T(pad.GetSize().x), T(pad.GetSize().y))))
            if hole:
                x, y = T(c.x), T(c.y)
                add(layer, (x - hole, y - hole, x + hole, y + hole), ('seg', (x, y, x, y), hole + 0.08), '(hole)')
    tracks = list(board.GetTracks())
    for tr in tracks:
        x0, y0, x1, y1 = T(tr.GetStart().x), T(tr.GetStart().y), T(tr.GetEnd().x), T(tr.GetEnd().y)
        via = tr.Type() == pcbnew.PCB_VIA_T
        r = T(tr.GetWidth(pcbnew.F_Cu) if via else tr.GetWidth()) / 2
        for layer in (layers if via else (tr.GetLayer(),)):
            add(layer, (min(x0, x1) - r, min(y0, y1) - r, max(x0, x1) + r, max(y0, y1) + r),
                ('seg', (x0, y0, x1, y1), r), tr.GetNetname())
    for x, y in HOLES.values():
        for layer in layers:
            r = HOLE_KEEP - CLEARANCE
            add(layer, (x + OX - r, y + OY - r, x + OX + r, y + OY + r), ('seg', (x + OX, y + OY) * 2, r), '(keep-out)')
    boxes = {k: np.array([o[0] for o in v]) for k, v in obstacles.items()}

    def seg_dist(p, seg):
        x0, y0, x1, y1 = seg
        dx, dy = x1 - x0, y1 - y0
        n = dx * dx + dy * dy
        u = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - x0) * dx + (p[1] - y0) * dy) / n))
        return math.hypot(p[0] - x0 - u * dx, p[1] - y0 - u * dy)

    def room(layer, p, net):
        """Largest half width of a round spot at p."""
        R = POWER_MAX / 2 + CLEARANCE + 0.02
        bb = boxes[layer]
        near = np.nonzero((bb[:, 0] < p[0] + R) & (bb[:, 2] > p[0] - R) & (bb[:, 1] < p[1] + R) & (bb[:, 3] > p[1] - R))[0]
        d = R
        for k in near:
            _, geo, n = obstacles[layer][k]
            if n == net:
                continue
            if geo[0] == 'box':
                b = geo[1]
                dd = math.hypot(max(b[0] - p[0], 0, p[0] - b[2]), max(b[1] - p[1], 0, p[1] - b[3]))
            else:
                dd = seg_dist(p, geo[1]) - geo[2]
            d = min(d, dd)
        bx, by = p[0] - OX, p[1] - OY
        d = min(d, bx, W - bx, by, H - by)
        for cx, cy in CORNERS:
            d = min(d, math.dist((bx, by), (cx, cy)) - CORNER_R)
        return d - CLEARANCE - 0.005

    def pad_cap(layer, p, net):
        cap = POWER_MAX
        for l, b, n, size in pads:
            if l == layer and n == net and b[0] - 0.05 <= p[0] <= b[2] + 0.05 and b[1] - 0.05 <= p[1] <= b[3] + 0.05:
                cap = min(cap, size)
        return cap

    before = after = 0.0
    wide = 0.0
    changes = 0
    for tr in tracks:
        if tr.Type() != pcbnew.PCB_TRACE_T or tr.GetNetname() not in names:
            continue
        layer, net, w0 = tr.GetLayer(), tr.GetNetname(), T(tr.GetWidth())
        a, b = (T(tr.GetStart().x), T(tr.GetStart().y)), (T(tr.GetEnd().x), T(tr.GetEnd().y))
        length = math.dist(a, b)
        n = max(1, int(math.ceil(length / 0.5)))
        width = []
        for k in range(n):
            w = POWER_MAX
            for u in (0.0, 0.25, 0.5, 0.75, 1.0):
                f = (k + u) / n
                p = (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
                w = min(w, 2 * room(layer, p, net), pad_cap(layer, p, net))
            width.append(next((v for v in levels if v <= w + 1e-6), w0) if w > w0 else w0)
            width[-1] = max(width[-1], w0)
        # a wide piece shorter than 1 mm is not worth a step: take the lower neighbour
        for _ in range(3):
            k = 0
            while k < n:
                e = k
                while e < n and width[e] == width[k]:
                    e += 1
                side = [width[k - 1]] if k else []
                side += [width[e]] if e < n else []
                if side and (e - k) * length / n < 1.0 and max(side) < width[k]:
                    width[k:e] = [max(side)] * (e - k)
                k = e
        before += length * w0
        after += sum(width) * length / n
        wide += sum(length / n for w in width if w >= 0.99)
        k, first, pieces = 0, True, []
        while k < n:
            e = k
            while e < n and width[e] == width[k]:
                e += 1
            pieces.append((k / n, e / n, width[k]))
            k = e
        start, end = tr.GetStart(), tr.GetEnd()

        def at(f):
            return pcbnew.VECTOR2I(int(start.x + (end.x - start.x) * f), int(start.y + (end.y - start.y) * f)) if 0 < f < 1 \
                else pcbnew.VECTOR2I(start if f == 0 else end)
        ends = [(at(f0), at(f1), w) for f0, f1, w in pieces]
        for p0, p1, w in ends:
            if first:
                item, first = tr, False
            else:
                item = pcbnew.PCB_TRACK(board)
                item.SetLayer(layer); item.SetNet(tr.GetNet())
                board.Add(item)
            item.SetStart(p0); item.SetEnd(p1); item.SetWidth(mm(w))
            r = w / 2
            q = (T(p0.x), T(p0.y), T(p1.x), T(p1.y))
            bb = (min(q[0], q[2]) - r, min(q[1], q[3]) - r, max(q[0], q[2]) + r, max(q[1], q[3]) + r)
            obstacles[layer].append((bb, ('seg', q, r), net))
            boxes[layer] = np.vstack([boxes[layer], bb])
            changes += w > w0
    print('supplies: %d pieces widened, mean width x %.2f, %.0f mm of track at 1 mm'
          % (changes, after / before if before else 0, wide), flush=True)


RULES = """(version 1)
# user's general PCB rules (2026-12-23) and the JLCPCB limits
(rule "Signal tracks 0.2 mm"
	(condition "A.Type == 'Track'")
	(constraint track_width (min 0.2mm) (opt 0.2mm)))
(rule "Spacing 0.2 mm"
	(constraint clearance (min 0.2mm)))
(rule "Copper to board edge 0.2 mm"
	(constraint edge_clearance (min 0.2mm)))
(rule "Vias 0.6 / 0.3 mm"
	(condition "A.Type == 'Via'")
	(constraint via_diameter (min 0.6mm) (opt 0.6mm))
	(constraint hole_size (min 0.3mm) (opt 0.3mm) (max 0.4mm)))
(rule "GND vias without thermal"
	(condition "A.Type == 'Via'")
	(constraint zone_connection solid))
# through-hole GND pads reach the ground on four layers, so one spoke per layer is enough
(rule "Thermal spokes"
	(condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole'")
	(constraint min_resolved_spokes 1))
(rule "JLCPCB: pad hole to other copper"
	(condition "A.Type == 'Pad'")
	(constraint hole_clearance (min 0.28mm)))
(rule "JLCPCB: pad hole to pad hole"
	(condition "A.Type == 'Pad' && B.Type == 'Pad'")
	(constraint hole_to_hole (min 0.45mm)))
"""


def finish(board, out):
    """Widen the supplies, ground fills on F / In2 / B, rule file next to the board."""
    j8 = board.FindFootprintByReference('J8')              # KiCad has no 3D body for the PTSM
    model = pcbnew.FP_3DMODEL()
    model.m_Filename = '${KIPRJMOD}/FtdiDebugger.3dshapes/Phoenix_PTSM-0,5-2-2.5-H-THR.step'
    j8.Models().clear(); j8.Models().push_back(model)
    # the pins behind a capacitor stay foreign copper here too, else a widened supply touches them past the capacitor
    footprints = {f.GetReference(): f for f in board.GetFootprints()}
    pad_net = {(r, p.GetNumber()): p.GetNetname() for r, f in footprints.items() for p in f.Pads()}
    net_items = {n: board.FindNet(n) for n in set(pad_net.values()) if n}
    hidden = hide_pins(board, footprints, net_items)
    straighten(board, CLEARANCE + 0.002, on_board, set(POWER_04) | set(POWER_03))
    widen_power(board)
    show_pins(board, footprints, net_items, pad_net, hidden, True)
    net = board.FindNet('GND')
    planes = {z.GetLayer() for z in board.Zones() if not z.GetIsRuleArea()}
    for layer in (pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu):
        if layer in planes:
            continue
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        poly = z.Outline(); poly.NewOutline()
        for x, y in outline_points():
            poly.Append(mm(x + OX), mm(y + OY))
        z.SetNet(net)
        z.SetZoneName('GND ' + board.GetLayerName(layer))
        z.SetAssignedPriority(0)
        z.SetLocalClearance(mm(CLEARANCE)); z.SetMinThickness(mm(0.2))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(mm(0.3)); z.SetThermalReliefSpokeWidth(mm(0.4))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        board.Add(z)
    for tr in list(board.GetTracks()):                     # Freerouting leaves crumbs of a few micrometres (last: removing invalidates the pad list)
        if tr.Type() == pcbnew.PCB_TRACE_T and tr.GetLength() < mm(0.01):
            board.Remove(tr)
    lost = tidy(board, lambda x, y: 0.3 < x - OX < W - 0.3 and 0.3 < y - OY < H - 0.3
                and all(math.dist((x - OX, y - OY), c) > CORNER_R + 0.3 for c in CORNERS))
    print('reference texts without a free place:', lost or 'none')
    pcbnew.SaveBoard(out, board)
    with open(os.path.splitext(out)[0] + '.kicad_dru', 'w', encoding='utf-8', newline='\n') as h:
        h.write(RULES)
    print('board written:', out)


def main():
    out = os.path.abspath(os.environ.get('PCB_OUT') or os.path.join(ROOT, PROJECT + '.kicad_pcb'))
    if '--finish' in sys.argv:
        return finish(pcbnew.LoadBoard(sys.argv[sys.argv.index('--finish') + 1]), out)
    minutes = int(sys.argv[sys.argv.index('--minutes') + 1]) if '--minutes' in sys.argv else 7
    work = os.path.join(os.path.dirname(out), 'route')
    os.makedirs(work, exist_ok=True)
    comps, nets = read_netlist()
    board, footprints, net_items, pad_net, part_nets = build_board(comps, nets)
    place(board, footprints, nets, pad_net, part_nets)
    # the In1 ground plane goes into the DSN (as Freerouting's plane), the other fills come after routing
    add_outline_and_zones(board, net_items, [(pcbnew.In1_Cu, 1)] + ([(pcbnew.In2_Cu, 1)] if PLANE_3V3 else []))
    print('ground vias:', ground_vias(board, footprints, pad_net, net_items), flush=True)
    analog_pair(board, net_items)
    decap_tracks(board, footprints, net_items, pad_net)
    silk(board, footprints)
    with open(os.path.splitext(out)[0] + '_placement.json', 'w') as h:
        json.dump({'board': [W, H], 'place': PLACE}, h, indent=1)
    if '--place-only' in sys.argv:
        pcbnew.SaveBoard(out, board)
        return print('placement written:', out)
    hidden = hide_pins(board, footprints, net_items)
    if freeroute(board, work, nets, minutes):
        freeroute(board, work, nets, max(3, minutes // 2))     # a fresh run usually closes the last connections
    show_pins(board, footprints, net_items, pad_net, hidden)
    close(board, sys.modules[__name__])                       # what Freerouting left open
    pcbnew.SaveBoard(os.path.join(work, 'routed.kicad_pcb'), board)
    finish(board, out)


if __name__ == '__main__':
    main()
