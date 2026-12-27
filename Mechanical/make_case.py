"""Case and lid of the FtdiDebugger, made from stacked extrusions in SimpleCAD (no cut extrusions).

    python make_case.py [folder]   writes FtdiDebugger_case.obj (SimpleCAD project: case and lid side by side,
                                   assembly "FtdiDebugger" with the board), case.stl / .step, lid.stl / .step

Needs Python 3.13 with SimpleCAD's packages (PyQt5, numpy, manifold3d, cadquery).

x, y: the board as seen from above, (0, 0) = its lower left corner (USB-C at x = 0, switches at y = 0);
z = 0 under the floor. The positions in the tables below are those of the KiCad board (y downwards from the
upper left corner), heights are above the upper side of the board.
The board drops in from above: every wall opening is open at the top, tabs on the lid close them again.
"""
import json
import os
import sys

import numpy as np
from manifold3d import CrossSection

HERE = os.path.dirname(os.path.abspath(__file__))
SIMPLECAD = r"D:\Dokumente\Elektronik\Projekte\Python\SimpleCAD"
BOARD_STEP = os.path.join(HERE, "FtdiDebugger_board.step")
STEP_CORNER = (50.0, -136.0)            # lower left corner of the board in that file

BOARD_W, BOARD_H, BOARD_T = 100.0, 86.0, 1.6
WALL = 3.0                              # walls, floor and lid
GAP = 0.3                               # board to the walls, all round
RADIUS = 3.0                            # outer upright edges
UNDER = 4.0                             # room under the board (pins and solder)
LID_LOW = 6.5                           # underside of the lid; the 2.54 mm box headers end 0.4 mm under its top
# screws
HOLES = [(9.0, 4.5), (91.0, 4.5), (9.0, 81.5), (91.0, 81.5)]             # board, M3 x 6
CORNERS = [(0.0, 0.0), (100.0, 0.0), (0.0, 86.0), (100.0, 86.0)]         # middle of the corner posts
LID_SCREWS = [(0.8, 0.8), (99.2, 0.8), (0.8, 85.2), (99.2, 85.2)]        # countersunk M3 x 12; 0.8 mm in, so the heads stay 1 mm off the outer edge
STANDOFF_D, POST_D = 7.0, 10.4          # the corner cut-outs of the board have a radius of 5.5 mm
PILOT, M3_HOLE, M3_HEAD = 2.5, 3.4, 6.2
PILOT_FLOOR = 1.5                       # floor left under the pilot holes of the standoffs
POST_PILOT = 10.5                       # depth of the pilot holes in the corner posts
TAB_PLAY = 0.25                         # tabs of the lid, each side

# wall openings: from, to along the edge, lower and upper end above the board
USB = (43.0 - 6.5, 43.0 + 6.5, -1.75, 5.25)      # 13 x 7 mm for the body of the plug; the socket is 2.3 mm inside
ADC = (17.5 - 3.25, 17.5 + 3.25, -0.3, 5.5)      # terminal J8, 5.5 mm wide
LA = (36.98 - 7.0, 36.98 + 7.0, -0.6, 3.3)       # 5-pin plug on J7
LEVERS = [37.0, 50.5, 65.0]                      # middle of the levers of SW1, SW3, SW2
LEVER = (2.7, 1.1)                               # half width of the slot (lever 2 mm, travel 2 mm), lower end
# pockets on the outside, where the wall is thinner
ADC_POCKET = (17.5 - 6.5, 17.5 + 6.5, -3.0)
ADC_FRONT = 1.6                                  # front of J8 beyond the board edge; the pocket is flush with it
LEVER_POCKET = (5.75, -3.0)                      # half width, lower end
LEVER_WALL = 1.0                                 # wall left there, so 2.7 mm of the lever stand out of it

# lid openings (x0, y0, x1, y1), with play
LID_OPEN = {
    "J2 JTAG": (78.8, 55.4, 89.2, 77.2), "J3 ISP": (78.8, 32.3, 89.2, 49.0),
    "J4 Cortex": (90.3, 60.9, 99.2, 75.5),       # wider than the header, room for the ribbon cable
    "J5 UPDI": (92.9, 47.9, 97.1, 57.2), "JP3": (74.0, 8.1, 78.3, 14.8)}
LEDS = [(2.6, y - 1.27) for y in (27.5, 33.0, 53.0, 58.5, 64.0)]
LED_HOLE = 3.6

Z_BOARD = WALL + UNDER                  # underside of the board
Z_TOP = Z_BOARD + BOARD_T               # upper side of the board
Z_RIM = Z_TOP + LID_LOW                 # upper end of the walls
Z_LID = Z_RIM + WALL
GREY, DARK = (0.45, 0.47, 0.5), (0.3, 0.33, 0.38)
LID_DX = BOARD_W + 2 * (GAP + WALL) + 10


# ------------------------------------------------------------------ plane shapes
def rect(x0, y0, x1, y1):
    return CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0))


def disc(c, dia):
    return CrossSection.circle(dia / 2, 48).translate(tuple(c))


def join(shapes):
    out = CrossSection()
    for one in shapes:
        out += one
    return out


def holes(where, dia):
    return join(disc(c, dia) for c in where)


def at(p):
    """KiCad position -> case."""
    return p[0], BOARD_H - p[1]


def left(y0, y1, x0, x1):
    return rect(x0, BOARD_H - y1, x1, BOARD_H - y0)


# ------------------------------------------------------------------ SimpleCAD project
class Project:
    def __init__(self, round_at=()):
        self.objects, self.children, self.chamfers = [], [], []
        self.round = [tuple(c) for c in round_at]       # outlines around these points become real circles

    def body(self, root, name, shape, z0, z1, colour, dx=0.0):
        """One extrusion of a plane shape; with `root` it is a further layer of that part."""
        loops, circles = [], []
        for ring in shape.simplify(0.001).to_polygons():
            centre, diameter = self.full_circle(ring)
            if centre:
                circles.append(((centre[0] + dx, centre[1]), diameter))
            else:
                loops.append([(x + dx, y) for x, y in ring])
        self.objects.append({"type": "surface", "name": name + " level", "visible": False, "parent": None, "face": None,
                             "offset": [0.0, 0.0, float(z0)], "rotation": [0.0, 0.0, 0.0],
                             "tangent_position": None, "width": 120.0, "height": 120.0})
        level = len(self.objects) - 1
        if root is not None:
            self.children.append((level, root))
        self.objects.append({"type": "sketch", "name": name + " sketch", "visible": False, "parent": level, "face": None,
                             "sketch": self.sketch(name + " sketch", z0, loops, circles), "opacity": 1.0})
        self.objects.append({"type": "extrusion", "name": name, "visible": True, "parent": level + 1, "height": float(z1 - z0),
                             "opacity": 1.0, "direction": "one", "cut": False, "through": False, "to_surface": False,
                             "color": list(colour), "material": "PLA"})
        return len(self.objects) - 1

    @staticmethod
    def sketch(name, z, polygons, circles):
        d = {"name": name, "plane": "Surface", "frame": [[0.0, 0.0, float(z)], [1, 0, 0], [0, 1, 0], [0, 0, 1]],
             "face_rotation": [1.0, 0.0], "vertices": [], "segments": [], "circles": [], "arcs": [],
             "ellipses": [], "points_free": [], "text_groups": [], "groups": [], "constraints": [],
             "reference_boundaries": {"segments": {}, "circles": {}, "arcs": {}}, "reference_generated_levels": [],
             "reference_levels": {"vertices": {}, "segments": {}, "circles": {}, "arcs": {}, "ellipses": {}},
             "reference_sources": {"vertices": {}, "segments": {}, "circles": {}}}
        for poly in polygons:
            first = len(d["vertices"])
            d["vertices"] += [[round(x, 4), round(y, 4), False] for x, y in poly]
            d["segments"] += [[first + i, first + (i + 1) % len(poly), False, False] for i in range(len(poly))]
        for (x, y), diameter in circles:
            d["vertices"].append([round(x, 4), round(y, 4), False])
            d["constraints"].append({"__type__": "CDimension", "target": {"c": len(d["circles"])}, "value": diameter,
                                     "orient": None, "dim_mode": "diameter", "sign": 1.0, "off_mm": None,
                                     "side": None, "t_frac": 0.5, "angle": None})
            d["circles"].append([len(d["vertices"]) - 1, diameter / 2.0, False, False])
        return d

    def full_circle(self, ring):
        for c in self.round:
            r = np.hypot(*(np.asarray(ring, float) - c).T)
            if len(ring) >= 24 and np.ptp(r) < 1e-4:
                return c, round(2 * float(r.mean()), 3)
        return None, None

    def add_chamfers(self, cad, loaded):
        """The edges are found by their place: SimpleCAD's face numbers are only known now."""
        for name, body, centres, length in self.chamfers:
            entry = loaded[body]
            chains = [c for c in cad.mesh_edge_chains(entry["solid"][0], entry["solid"][1], entry["faces"]) if c["closed"]]
            edges = []
            for q in centres:
                c = min(chains, key=lambda c: abs(np.ptp(c["P"][:, 0]) - 2 * q[3]) + 10 * np.linalg.norm(c["mid"] - q[:3]))
                if np.linalg.norm(c["mid"] - q[:3]) > 0.05 or abs(np.ptp(c["P"][:, 0]) - 2 * q[3]) > 0.05:
                    raise ValueError("%s: no round edge at %s" % (name, q))
                edges.append({"faces": [int(f) for f in c["faces"]], "mid": [float(x) for x in c["mid"]], "closed": True,
                              "normals": [[float(x) for x in n] for n in c["frames"][len(c["frames"]) // 2][1:3]]})
            self.objects.append({"type": "feature", "name": name, "visible": True, "parent": body, "feat": {
                "type": "chamfer", "edges": edges, "visible": True, "outside": False, "mode": "sym", "length": length,
                "radius": length, "length2": length, "angle": 45.0, "flip": False, "auto_material": True}})
        self.chamfers = []

    def load(self, win, cad):
        """Refer the levels of the further layers to a flat face of the first one; returns SimpleCAD's objects."""
        objects = self.objects

        def read(some):
            return win._objects_from_data({"format": "cad3d-project", "version": 1, "objects": json.loads(json.dumps(some))})
        for root in sorted({r for _, r in self.children}):
            first = read([dict(o, parent=q) for o, q in zip(objects[root - 2:root + 1], (None, 0, 1))])[-1]
            face, origin = next((i, np.asarray(f["frame"][0], float)) for i, f in enumerate(first["faces"])
                                if f.get("planar") and np.allclose(f["frame"][1:4], np.eye(3)))
            for level, r in self.children:
                if r == root:
                    objects[level].update(parent=root, face=face,
                                          offset=[float(x) for x in np.subtract(objects[level]["offset"], origin)])
        self.children = []
        loaded = read(objects)
        if self.chamfers:
            self.add_chamfers(cad, loaded)
            loaded = read(objects)
        win.state["objects"] = loaded
        win._apply_cuts()
        failed = [(o["name"], o["_error"]) for o in loaded if o.get("_error")]
        if failed:
            raise ValueError("not applied: %s" % failed)
        return loaded


def load_simplecad(folder):
    sys.path.insert(0, folder)
    os.chdir(folder)
    from PyQt5.QtWidgets import QApplication
    import SimpleCAD as cad
    cad.application = QApplication.instance() or QApplication(sys.argv[:1])
    return cad


def part_solid(cad, objects, name):
    """All layers of a part as one closed body (vertices, triangles)."""
    first = cad.assembly_find_source(name, objects)
    v, t, f = first["solid"][0], first["solid"][1], first["faces"]
    rest = [(e["solid"][0], e["solid"][1], e["faces"]) for e in cad.assembly_part_entries(first, objects) if e is not first]
    if rest:
        v, t, _ = cad.csg_subtract((v, t, f), rest, label="", union=True)
    if not cad._mesh_is_closed(t):
        raise ValueError("%s is not a closed solid" % name)
    return np.asarray(v, float), np.asarray(t, int)


def save_project(path, objects):
    """Never replaces a project: the one that is there gets another name."""
    if os.path.exists(path):
        n = 1
        while os.path.exists("%s_previous%d.obj" % (path[:-4], n)):
            n += 1
        os.replace(path, "%s_previous%d.obj" % (path[:-4], n))
        print("the project that was there is now %s_previous%d.obj" % (path[:-4], n))
    with open(path, "w", encoding="utf-8") as h:
        json.dump({"format": "cad3d-project", "version": 1, "objects": objects}, h)
    print("written", path, os.path.getsize(path) // 1024, "KB")


# ------------------------------------------------------------------ the two parts
def build():
    out = GAP + WALL
    x0, x1, y0, y1 = -out, BOARD_W + out, -out, BOARD_H + out
    outline = join(disc((x, y), 2 * RADIUS) for x in (x0 + RADIUS, x1 - RADIUS) for y in (y0 + RADIUS, y1 - RADIUS))
    outline += rect(x0 + RADIUS, y0, x1 - RADIUS, y1) + rect(x0, y0 + RADIUS, x1, y1 - RADIUS)
    inner = rect(-GAP, -GAP, BOARD_W + GAP, BOARD_H + GAP)
    corners, screws = [at(c) for c in CORNERS], [at(c) for c in LID_SCREWS]
    mounts, leds = [at(h) for h in HOLES], [at(p) for p in LEDS]
    p = Project(screws + mounts + leds)
    far = 1.0                                                   # shapes reach this far past the walls

    # what is missing in the walls from a height up to the rim: (height above the board, shape)
    missing = [
        (USB[2], left(USB[0], USB[1], x0 - far, 0)),
        (ADC[2], left(ADC[0], ADC[1], BOARD_W, x1 + far)),
        (LA[2], left(LA[0], LA[1], BOARD_W, x1 + far)),
        (ADC_POCKET[2], left(ADC_POCKET[0], ADC_POCKET[1], BOARD_W + ADC_FRONT, x1 + far)),
        (LEVER[1], join(rect(x - LEVER[0], y0 - far, x + LEVER[0], 0) for x in LEVERS)),
        (LEVER_POCKET[1], join(rect(x - LEVER_POCKET[0], y0 - far, x + LEVER_POCKET[0], -GAP - LEVER_WALL) for x in LEVERS)),
    ]

    # ---- case
    posts = (holes(corners, POST_D) ^ outline)
    case = p.body(None, "Case", outline, 0, PILOT_FLOOR, GREY)
    p.body(case, "Case floor with pilot holes", outline - holes(mounts, PILOT), PILOT_FLOOR, WALL, GREY)
    p.body(case, "Case standoffs", holes(mounts, STANDOFF_D) - holes(mounts, PILOT), WALL, Z_BOARD, GREY)
    levels = sorted({Z_TOP + h for h, _ in missing} | {WALL, Z_RIM, Z_RIM - POST_PILOT})
    for a, b in zip(levels, levels[1:]):
        shape = outline - inner + posts - join(s for h, s in missing if Z_TOP + h <= a + 1e-6)
        if a >= Z_RIM - POST_PILOT - 1e-6:
            shape -= holes(screws, PILOT)
        p.body(case, "Case walls %.1f to %.1f" % (a, b), shape, a, b, GREY)

    # ---- lid (drawn beside the case, at its real height)
    cut = CrossSection()
    for i, (ax, ay, bx, by) in enumerate(LID_OPEN.values()):    # a hair apart: no edges of two openings on one line
        e = 0.0005 * i
        cut += rect(ax + e, BOARD_H - by + e, bx + e, BOARD_H - ay + e)
    lid = p.body(None, "Lid", outline - cut - holes(leds, LED_HOLE) - holes(screws, M3_HOLE), Z_RIM, Z_LID, DARK, LID_DX)
    p.chamfers.append(("Lid countersinks", lid, [(x + LID_DX, y, Z_LID, M3_HOLE / 2) for x, y in screws], (M3_HEAD - M3_HOLE) / 2))
    tabs = (("Lid tab above the USB-C", USB, x0, -GAP), ("Lid tab above the ADC terminal", ADC, BOARD_W + GAP, BOARD_W + ADC_FRONT),
            ("Lid tab above the logic analyzer plug", LA, BOARD_W + GAP, x1))
    for name, o, ax, bx in tabs:
        p.body(lid, name, left(o[0] + TAB_PLAY, o[1] - TAB_PLAY, ax, bx), Z_TOP + o[3], Z_RIM, DARK, LID_DX)
    return p


def add_assembly(cad, p, objects):
    a = cad.assembly_new()

    def place(c, local, world):
        c["rotation"], c["position"] = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        c["position"] = [float(x) for x in np.asarray(world, float) - cad.assembly_world_point(c, local)]
    for name, dx in (("Case", 0.0), ("Lid", LID_DX)):
        place(cad.assembly_add_project_component(a, cad.assembly_find_source(name, objects), objects), (dx, 0, 0), (0, 0, 0))
    c = cad.assembly_add_file_component(a, BOARD_STEP)
    place(c, STEP_CORNER + (0.0,), (0, 0, Z_BOARD + 0.04))      # KiCad's board body is 1.51 mm thick, without the copper
    data = json.loads(json.dumps(cad.assembly_to_data(a), default=lambda x: x.tolist() if hasattr(x, "tolist") else x))
    p.objects.append({"type": "assembly", "name": "FtdiDebugger", "visible": True, "parent": None, "assembly": data})
    return a


def main():
    out = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else HERE
    p = build()
    cad = load_simplecad(SIMPLECAD)
    win = cad.MainWindow()                                      # never shown
    objects = p.load(win, cad)
    for name in ("Case", "Lid"):
        v, t = part_solid(cad, objects, name)
        print("%s: closed, %.1f cm3, %s mm" % (name, abs(cad.mesh_volume(v.tolist(), t.tolist())) / 1000,
                                               " x ".join("%.1f" % s for s in np.ptp(v, axis=0))))
        if name == "Lid":                                       # printed with its outside on the bed
            v = np.column_stack([v[:, 0] - LID_DX, BOARD_H - v[:, 1], Z_LID - v[:, 2]])
        win._write_stl(os.path.join(out, name.lower() + ".stl"), v.tolist(), t.tolist())
        win._write_step(os.path.join(out, name.lower() + ".step"), v.tolist(), t.tolist())
    add_assembly(cad, p, objects)
    save_project(os.path.join(out, "FtdiDebugger_case.obj"), p.objects)
    win._dirty = False


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    os._exit(0)
