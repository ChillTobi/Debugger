"""Builds FtdiDebugger.kicad_pcb from the schematic: placement, Freerouting, ground fills, silk screen.

Run with KiCad's Python (pcbnew + numpy):
    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" tools/gen_pcb.py [--place-only] [--passes N]
Environment:
    PCB_OUT          write the board there instead of FtdiDebugger.kicad_pcb (experiments)
    FREEROUTING_JAR  freerouting-2.1.0.jar        JAVA  java.exe (21 or newer)

Board coordinates in mm from the top left corner (x to the right, y down).
Left edge:  USB-C (the input).  Right edge: target connectors, logic analyzer header, BNC (the outputs).
4 layers: F.Cu signals, In1.Cu ground plane, In2.Cu and B.Cu signals / supplies; free copper is ground.
All parts on the top side.  Connectors, ICs and the driver grid are placed by hand (PLACE), the small parts
next to the pins they belong to (Placer, HINT).
"""
import os, sys, math, json, re, shutil, subprocess, time

import numpy as np
import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sexpr import parse, S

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
# the back holes just past the corner cut-outs
HOLES = {'H1': (15.0, 4.5), 'H2': (W - 20.0, 4.5), 'H3': (15.0, H - 4.5), 'H4': (W - 20.0, H - 4.5)}
CORNERS = ((0.0, 0.0), (W, 0.0), (W, H), (0.0, H))
HOLE_FP = 'MountingHole:MountingHole_3.2mm_M3_Pad'
HOLE_KEEP = 3.6                          # copper of other nets: 2 mm from the edge of the 3.2 mm hole
EDGE_CLEARANCE = 0.4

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
    # right edge, outer column: LA header, Microchip 8-pin, UPDI; inner column: AVR JTAG, ISP, Cortex
    'J8': (W - 12.75, 21.5, 270),        # BNC: front of the body on the edge, nut and barrel outside; moved
                                         # towards the middle (user, 2026-12-08)
    'J7': (W - 4.04, 32.2, 0),          # angled LA header: plastic body flush with the edge, pins outside
    'J9': (97.0, 46.3, 0),              # upright headers (user, 2026-12-08: only the LA header is angled)
    'J5': (97.0, 67.9, 0),
    'J2': (84.5, 43.7, 0),
    'J3': (84.5, 61.7, 0),
    'J4': (87.0, 72.8, 0),
    # ADC (AIN towards the front end on the right, SPI towards the FT2232H on the left)
    'U21': (50.0, 13.0, 180),
    'K1': (70.0, 13.0, 0),
    # logic analyzer: A side towards J7, B side towards the FT2232H
    'U20': (86.0, 34.5, 180),
    # translators, one TSSOP-14 per mode (2026-12-08), A side (FTDI) left, B side (target) right:
    # U5 JTAG / ISP, U6 SWD, U7 TPI / PIC, U8 UPDI; U9 reset driver, U16 VTG detect (turned: A side right)
    'U5': (42.0, 46.0, 0), 'U6': (56.0, 46.0, 0), 'U9': (69.0, 46.0, 0),
    'U7': (42.0, 58.0, 0), 'U8': (56.0, 58.0, 0), 'U16': (69.0, 58.0, 180),
    'U11': (38.0, 69.0, 0), 'U18': (47.0, 69.0, 0), 'U17': (65.0, 69.0, 0),
}
# small parts that belong to a particular pin (otherwise: the nearest part in the schematic that shares a net)
HINT = {
    'C10': ('U1', '20'), 'C11': ('U1', '31'), 'C12': ('U1', '42'), 'C13': ('U1', '56'), 'C14': ('U1', '50'),
    'C19': ('U1', '31'), 'C15': ('U1', '49'), 'C16': ('U1', '12'), 'C17': ('U1', '37'), 'C18': ('U1', '64'),
    'C4': ('U1', '9'), 'C5': ('U1', '9'), 'C6': ('U1', '4'), 'C7': ('U1', '4'),
    'FB2': ('U1', '9'), 'FB3': ('U1', '4'), 'R4': ('U1', '6'), 'R5': ('U1', '14'),
    'C8': ('Y1', '1'), 'C9': ('Y1', '3'),
    'R6': ('U1', '63'), 'R7': ('U1', '62'), 'R8': ('U1', '61'), 'R9': ('U4', '1'),
    'C1': ('U3', '3'), 'C2': ('U3', '1'), 'FB1': ('J1', 'A4'), 'C3': ('J1', 'A4'),
    'R2': ('J1', 'A5'), 'R3': ('J1', 'B5'),
    'C44': ('U21', '16'), 'C46': ('U21', '16'), 'C47': ('U21', '14'), 'C48': ('U21', '14'), 'FB4': ('U21', '16'),
    'C49': ('U21', '2'), 'C50': ('U21', '4'), 'C51': ('U21', '4'), 'U22': ('U21', '2'), 'C58': ('U22', '2'),
    'R30': ('U21', '7'), 'R31': ('U21', '9'), 'R32': ('U21', '11'),
    'SW1': ('U17', '1'), 'SW3': ('U17', '3'), 'C43': ('U17', '1'), 'R28': ('U17', '5'), 'R29': ('U17', '4'),
    'R39': ('J7', '1'), 'R40': ('J7', '2'), 'R41': ('J7', '3'), 'R42': ('J7', '4'),
    'R43': ('U20', '13'), 'R44': ('U20', '12'), 'R45': ('U20', '11'), 'R46': ('U20', '10'), 'SW2': ('U20', '1'), 'C52': ('U20', '1'), 'C53': ('U20', '14'),
    'U19': ('U20', '8'), 'C54': ('U19', '5'), 'R33': ('U19', '1'),
    'D4': ('J8', '1'), 'C56': ('J8', '1'), 'R34': ('J8', '1'), 'D5': ('J8', '2'), 'C57': ('J8', '2'),
    'R35': ('J8', '2'), 'JP3': ('J8', '2'),
    'R36': ('K1', '6'), 'R37': ('K1', '3'), 'D8': ('K1', '8'), 'Q1': ('K1', '8'), 'R38': ('K1', '8'),
}
ORDER_FIRST = ('C10', 'C11', 'C12', 'C13', 'C14', 'C15', 'C16', 'C17', 'C18', 'C19', 'C4', 'C6', 'C5', 'C7',
               'FB2', 'FB3', 'C8', 'C9', 'R4', 'R5')

POWER_04 = ('+5V', 'VTG', '+5VA', 'Net-(C3-Pad1)', 'Net-(SW1A-B)')          # 0.4 mm
POWER_03 = ('+3V3', '+1V8', 'Net-(U1-VPLL)', 'Net-(U1-VPHY)', 'Net-(SW2-B)', 'GND')   # 0.3 mm
CLEARANCE = 0.15
VIA = (0.6, 0.3)

SILK = {'J2': 'AVR JTAG', 'J3': 'ISP', 'J4': 'Cortex', 'J5': 'UPDI', 'J9': 'Microchip', 'J7': 'LA',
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
    if name in POWER_03:
        return 0.3
    return 0.2


# ============================================================================ footprints
def load_footprint(lib_id):
    lib, name = lib_id.split(':')
    fp = pcbnew.FootprintLoad(os.path.join(KICAD_FP, lib + '.pretty'), name)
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
    settings.m_CopperEdgeClearance = mm(EDGE_CLEARANCE)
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
    vias = []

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
    return len(vias)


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
        z.SetNet(net_items['GND'])
        z.SetZoneName('GND ' + board.GetLayerName(layer))
        z.SetAssignedPriority(priority)
        z.SetLocalClearance(mm(0.25))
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
        if ref in ('J7', 'J9', 'J5'):
            text(board, label, x0 - 0.9, (y0 + y1) / 2, 0.9, 90)
        else:
            text(board, label, (x0 + x1) / 2, y0 - 0.8, 0.9)
    text(board, 'FtdiDebugger  2026-12-08', 45.0, H - 2.0, 1.2)
    text(board, 'USB', 1.8, 52.0, 1.0, 90)
    text(board, 'ADC  +-12 / +-37 V', 83.0, 26.0, 0.9)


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
        layers = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu') if name == 'GND' else ('F.Cu', 'In2.Cu', 'B.Cu')
        groups.setdefault((width_of(name), layers), []).append(raw)
    text_ = []
    for k, ((w, layers), members) in enumerate(sorted(groups.items())):
        text_.append('    (class c%d %s\n      (circuit\n        (use_via "Via[0-3]_600:300_um")\n'
                     '        (use_layer %s)\n      )\n      (rule\n        (width %d)\n        (clearance %d)\n'
                     '      )\n    )\n' % (k, ' '.join(members), ' '.join(layers), int(round(w * 1000)),
                                         int(round(CLEARANCE * 1000 + 30))))
    s = s[:c0] + ''.join(text_) + s[c0:]
    open(dst, 'w', encoding='utf-8').write(s)


def freeroute(board, work, nets, passes):
    if not JAR or not os.path.exists(JAR):
        sys.exit('set FREEROUTING_JAR to freerouting-2.1.0.jar')
    dsn0, dsn, ses = (os.path.join(work, n) for n in ('kicad.dsn', PROJECT + '.dsn', PROJECT + '.ses'))
    pcbnew.ExportSpecctraDSN(board, dsn0)
    adapt_dsn(dsn0, dsn, nets)
    if os.path.exists(ses):
        os.remove(ses)
    started = time.time()
    # the pass limit only works as a setting (-mp is overridden by freerouting.json); no telemetry
    cmd = [JAVA, '-jar', JAR, '-de', dsn, '-do', ses, '-mp', str(passes), '--gui.enabled=false',
           '--router.max_passes=%d' % passes, '--router.job_timeout=00:12:00',
           '--usage_and_diagnostic_data.disable_analytics=true', '--profile.allow_telemetry=false',
           '--profile.allow_contact=false']
    print(' '.join(cmd), flush=True)
    subprocess.run(cmd, cwd=work, check=True)
    print('Freerouting: %.0f s' % (time.time() - started), flush=True)
    if not pcbnew.ImportSpecctraSES(board, ses):
        sys.exit('session import failed')


def main():
    place_only = '--place-only' in sys.argv
    passes = int(sys.argv[sys.argv.index('--passes') + 1]) if '--passes' in sys.argv else 60
    out = os.environ.get('PCB_OUT') or os.path.join(ROOT, PROJECT + '.kicad_pcb')
    work = os.path.join(os.path.dirname(out), 'route')
    os.makedirs(work, exist_ok=True)
    comps, nets = read_netlist()
    board, footprints, net_items, pad_net, part_nets = build_board(comps, nets)
    place(board, footprints, nets, pad_net, part_nets)
    # the In1 ground plane goes into the DSN (as Freerouting's plane), the other fills come after routing
    add_outline_and_zones(board, net_items, [(pcbnew.In1_Cu, 1)])
    print('ground vias:', ground_vias(board, footprints, pad_net, net_items), flush=True)
    silk(board, footprints)
    with open(os.path.splitext(out)[0] + '_placement.json', 'w') as h:
        json.dump({'board': [W, H], 'place': PLACE}, h, indent=1)
    if not place_only:
        pcbnew.SaveBoard(os.path.join(work, 'pre.kicad_pcb'), board)
        freeroute(board, work, nets, passes)
        for layer, prio in ((pcbnew.F_Cu, 0), (pcbnew.In2_Cu, 0), (pcbnew.B_Cu, 0)):
            z = pcbnew.ZONE(board)
            z.SetLayer(layer)
            poly = z.Outline(); poly.NewOutline()
            for x, y in outline_points():
                poly.Append(mm(x + OX), mm(y + OY))
            z.SetNet(net_items['GND'])
            z.SetZoneName('GND ' + board.GetLayerName(layer))
            z.SetAssignedPriority(prio)
            z.SetLocalClearance(mm(0.25)); z.SetMinThickness(mm(0.2))
            z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
            z.SetThermalReliefGap(mm(0.3)); z.SetThermalReliefSpokeWidth(mm(0.4))
            z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
            board.Add(z)
    pcbnew.SaveBoard(out, board)
    print('board written:', out)


if __name__ == '__main__':
    main()
