"""Straight pad exits: the autorouter lets tracks leave a pad at any angle. straighten(board) replaces the first
piece of every such track by a leg square to the pad edge, then 45 degree pieces back to the old track.

Works on the raw route (one width per track, before widen_power). Everything is in nanometres on the board.
Used by gen_pcb.py; on its own:  python pad_exits.py in.kicad_pcb out.kicad_pcb
"""
import collections, heapq, math, os, sys

import pcbnew

MM = 1000000
LAYERS = (pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)
REACH = 9 * MM                                # so far along the old track the new piece may join it
STEP = 100000
LEG_MIN = 100000                              # straight piece outside the pad
LEG_WIDE = 500000                             # supplies: they get up to 1 mm wide later, which hides a shorter piece
LEGS = [100000, 150000, 200000, 300000, 400000, 500000, 700000, 900000, 1200000, 1600000, 2000000, 2600000, 3200000]
EPS = 12000                                   # the router leaves crumbs of a few micrometres: same point
AXES = ((1, 0), (0, 1), (-1, 0), (0, -1))


def seg_point(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    u = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.hypot(p[0] - a[0] - u * dx, p[1] - a[1] - u * dy)


def cross(a, b, c, d):
    def o(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = o(a, b, c), o(a, b, d), o(c, d, a), o(c, d, b)
    return ((o1 > 0) != (o2 > 0)) and ((o3 > 0) != (o4 > 0)) and o1 != 0 and o2 != 0 and o3 != 0 and o4 != 0


def seg_seg(a, b, c, d):
    if cross(a, b, c, d):
        return 0.0
    return min(seg_point(a, c, d), seg_point(b, c, d), seg_point(c, a, b), seg_point(d, a, b))


def seg_box(a, b, box):
    x0, y0, x1, y1 = box
    for p in (a, b):
        if x0 <= p[0] <= x1 and y0 <= p[1] <= y1:
            return 0.0
    c = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    return min(seg_seg(a, b, c[k], c[(k + 1) % 4]) for k in range(4))


def unit(a, b):
    n = math.dist(a, b)
    return ((b[0] - a[0]) / n, (b[1] - a[1]) / n) if n else (0.0, 0.0)


def octant(a, b):
    """Direction 0..7 of an exact 45 degree step, None for any other angle."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    if dx and dy and abs(abs(dx) - abs(dy)) > 2:
        return None
    return round(math.degrees(math.atan2(dy, dx)) / 45) % 8


class Pad:
    def __init__(self, p):
        bb = p.GetBoundingBox()
        self.item, self.net = p, p.GetNetname() or '(pad %s)' % p.GetNumber()
        self.name = '%s.%s' % (p.GetParentFootprint().GetReference(), p.GetNumber())
        self.box = (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())
        self.c = ((self.box[0] + self.box[2]) // 2, (self.box[1] + self.box[3]) // 2)
        self.half = ((self.box[2] - self.box[0]) // 2, (self.box[3] - self.box[1]) // 2)
        self.layers = [l for l in LAYERS if p.IsOnLayer(l)]
        sh, sz = p.GetShape(), p.GetSize()
        self.round = sh in (pcbnew.PAD_SHAPE_CIRCLE, pcbnew.PAD_SHAPE_OVAL)
        self.disc = self.round and abs(sz.x - sz.y) < 1000
        self.corner = 0 if self.round else p.GetRoundRectCornerRadius() if sh == pcbnew.PAD_SHAPE_ROUNDRECT else 0
        self.hole = p.GetDrillSizeX() // 2
        self.pos = (p.GetPosition().x, p.GetPosition().y)
        if self.round:                         # disc or capsule: a line with a radius
            r = min(self.half)
            self.r = r
            self.line = ((self.c[0] - self.half[0] + r, self.c[1] - self.half[1] + r),
                         (self.c[0] + self.half[0] - r, self.c[1] + self.half[1] - r))

    def dist(self, a, b):
        return max(0.0, seg_seg(a, b, *self.line) - self.r) if self.round else seg_box(a, b, self.box)

    def has(self, p):
        if self.round:
            return seg_point(p, *self.line) <= self.r
        dx, dy = abs(p[0] - self.c[0]) - self.half[0], abs(p[1] - self.c[1]) - self.half[1]
        k = self.corner
        return dx <= 0 and dy <= 0 and (dx < -k or dy < -k or math.hypot(dx + k, dy + k) <= k)


class Router:
    def __init__(self, board, clearance=0.2, inside=None, wide=()):
        self.wide = set(wide)                  # nets that are widened afterwards
        self.board, self.cl = board, int(clearance * MM) + 2000
        self.inside = inside or (lambda p, r: True)   # board outline and screw holes
        self.pads = [Pad(p) for p in board.GetPads()]
        known = set()                          # the router now and then lays a track twice, a fraction of a micrometre apart
        spots = collections.defaultdict(list)

        def snap(q, net):
            for s in spots[net]:
                if abs(s[0] - q[0]) <= 1000 and abs(s[1] - q[1]) <= 1000:
                    return s
            spots[net].append(q)
            return q
        for p in self.pads:
            spots[p.net].append(p.pos)
        self.tracks, self.vias = [], []        # track: [a, b, width, layer, net]; via: [c, r, net]
        self.codes = {}
        for t in board.GetTracks():
            a, b = (t.GetStart().x, t.GetStart().y), (t.GetEnd().x, t.GetEnd().y)
            a, b = snap(a, t.GetNetname()), snap(b, t.GetNetname())
            self.codes[t.GetNetname()] = t.GetNet()
            if t.Type() == pcbnew.PCB_VIA_T:
                self.vias.append([a, t.GetWidth(pcbnew.F_Cu) // 2, t.GetNetname()])
            elif math.dist(a, b) >= 10000 and (min(a, b), max(a, b), t.GetLayer()) not in known:
                known.add((min(a, b), max(a, b), t.GetLayer()))
                self.tracks.append([a, b, t.GetWidth(), t.GetLayer(), t.GetNetname()])
        self.bynet = collections.defaultdict(list)
        for p in self.pads:
            self.bynet[p.net].append(p)

    # ------------------------------------------------------------------------------------------------- old track
    def slanted(self):
        """Every (track, inner end, pad) where a track crosses the pad edge and is not square to it."""
        out = []
        for t in self.tracks:
            for p in self.bynet[t[4]]:
                if t[3] not in p.layers:
                    continue
                i, o = p.has(t[0]), p.has(t[1])
                if i != o and not self.square(t[0], t[1]):
                    out.append((t, 0 if i else 1, p))
        return out

    def short(self):
        """Square exits of the supplies that bend less than LEG_WIDE outside the pad."""
        out = []
        for t in self.tracks:
            for p in self.bynet[t[4]] if t[4] in self.wide else ():
                if t[3] not in p.layers or p.has(t[0]) == p.has(t[1]) or not self.square(t[0], t[1]):
                    continue
                end = 0 if p.has(t[0]) else 1
                pts, _, kind, _ = self.chain(t, end, p)
                k = 1
                while k < len(pts) - 1 and self.square(pts[0], pts[k + 1]) and \
                        math.dist(unit(pts[0], pts[1]), unit(pts[k], pts[k + 1])) < 0.02:
                    k += 1
                if k < len(pts) - 1 and p.dist(pts[k], pts[k]) < LEG_WIDE - 20000:
                    out.append((t, end, p))
        return out

    @staticmethod
    def square(a, b):
        dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
        return min(dx, dy) <= 0.02 * max(dx, dy)

    def chain(self, t, end, pad):
        """The old track from the pad outwards up to a via, pad, branch or REACH: points, tracks, kind of its end."""
        pts, segs, seen = [t[end], t[1 - end]], [t], {id(t)}
        mates = [u for u in self.tracks if u[4] == t[4] and u[3] == t[3]]
        vias = [v for v in self.vias if v[2] == t[4]]
        pads = [p for p in self.bynet[t[4]] if t[3] in p.layers and p is not pad]
        length = 0
        while True:
            a, b, cur = pts[-2], pts[-1], segs[-1]
            # something that sits on the piece before its end: the piece stops there
            d, cut = math.dist(a, b), None
            ux, uy = unit(a, b)
            ends = [(q, cur[2] / 2) for u in mates if id(u) not in seen for q in (u[0], u[1])] + [(v[0], v[1]) for v in vias]
            ends += [(p.c, 1e9) for p in pads if not p.has(b) and p.dist(a, b) == 0]
            for q, reach in ends:
                s = (q[0] - a[0]) * ux + (q[1] - a[1]) * uy
                if pad.has(q) or not EPS < s < d - EPS or seg_point(q, a, b) > reach:
                    continue
                cut = s if cut is None else min(cut, s)
            if cut is not None:
                pts[-1] = (round(a[0] + ux * cut), round(a[1] + uy * cut))
                return pts, segs, 'branch', b
            for p in pads:
                if p.has(b):
                    return pts, segs, p, None
            length += d
            if any(math.dist(v[0], b) < v[1] for v in vias):
                v = min(vias, key=lambda v: math.dist(v[0], b))
                pts[-1] = v[0] if math.dist(v[0], b) < EPS else b
                return pts, segs, 'via', None
            nxt = [(u, k) for u in mates if id(u) not in seen for k in (0, 1) if math.dist(u[k], b) < EPS]
            on = [u for u in mates if id(u) not in seen and seg_point(b, u[0], u[1]) < u[2] / 2]
            if len(nxt) != 1 or len(on) != 1 or nxt[0][0][2] != cur[2] or length > REACH:
                return pts, segs, 'open' if len(nxt) == 1 and len(on) == 1 else 'branch', None
            u, k = nxt[0]
            seen.add(id(u)); segs.append(u); pts.append(u[1 - k])

    # ------------------------------------------------------------------------------------------------ new track
    def near(self, layer, net, region, width, skip):
        """Copper of other nets around the region, as distance functions with the distance to keep."""
        x0, y0, x1, y1 = region
        g = self.cl + width / 2 + 100000
        out, own = [], []
        for p in self.pads:
            b = p.box
            if b[2] < x0 - g or b[0] > x1 + g or b[3] < y0 - g or b[1] > y1 + g:
                continue
            if p.net == net:
                continue
            if layer in p.layers:
                out.append((p.dist, self.cl + width / 2))
            if p.hole:
                out.append((lambda a, b, c=p.pos: seg_point(c, a, b), p.hole + 282000 + width / 2))
        for v in self.vias:
            c, r, n = v
            if n != net and x0 - g - r < c[0] < x1 + g + r and y0 - g - r < c[1] < y1 + g + r:
                out.append((lambda a, b, c=c: seg_point(c, a, b), r + self.cl + width / 2))
        for t in self.tracks:
            if t[3] != layer:
                continue
            h = t[2] / 2
            if max(t[0][0], t[1][0]) < x0 - g - h or min(t[0][0], t[1][0]) > x1 + g + h or \
                    max(t[0][1], t[1][1]) < y0 - g - h or min(t[0][1], t[1][1]) > y1 + g + h:
                continue
            if t[4] != net:
                out.append((lambda a, b, t=t: seg_seg(a, b, t[0], t[1]), h + self.cl + width / 2))
            elif id(t) not in skip:
                own.append(t)
        return out, own

    def starts(self, pad, width, level):
        """Points in the pad and exit directions. Level 0: from the middle; 1: moved sideways, clear of the rounded
        corners; 2: up to the end of the pad edge."""
        for ax, ay in AXES:
            side = max(0, pad.half[1 if ax else 0] - width // 2 - (pad.corner if level < 2 else 0))
            if pad.round or level == 0:
                side = 0
            n = int(side // STEP)
            for k in range(-n, n + 1):
                s = (pad.c[0] + (k * STEP if ay else 0), pad.c[1] + (k * STEP if ax else 0))
                yield s, (ax, ay), (pad.half[0] if ax else pad.half[1]), abs(k) * STEP

    @staticmethod
    def joints(a, q, full):
        """45 degree paths from a to q (corner points between them)."""
        dx, dy = q[0] - a[0], q[1] - a[1]
        sx, sy, m = (dx > 0) - (dx < 0), (dy > 0) - (dy < 0), min(abs(dx), abs(dy))
        if m == 0 or abs(dx) == abs(dy):
            yield ()
            if m == 0 or not full:
                return
        rx, ry = dx - sx * m, dy - sy * m
        if rx or ry:
            yield ((a[0] + sx * m, a[1] + sy * m),)
            yield ((a[0] + rx, a[1] + ry),)
        if full:
            for f in (0.25, 0.5, 0.75):
                k = int(m * f)
                if rx or ry:                    # diagonal, straight, diagonal
                    yield ((a[0] + sx * k, a[1] + sy * k), (a[0] + sx * k + rx, a[1] + sy * k + ry))
                    j = int(max(abs(rx), abs(ry)) * f)   # straight, diagonal, straight
                    jx, jy = (sx * j, 0) if rx else (0, sy * j)
                    yield ((a[0] + jx, a[1] + jy), (a[0] + jx + sx * m, a[1] + jy + sy * m))

    def solve(self, t, end, pad, level, long=False):
        legs = [v for v in LEGS if v >= LEG_WIDE] if long else LEGS
        full = level > 1
        pts, segs, kind, rest = self.chain(t, end, pad)
        layer, width, net = t[3], t[2], t[4]
        total = [0.0]
        for a, b in zip(pts, pts[1:]):
            total.append(total[-1] + math.dist(a, b))
        targets = []                            # (point, index of its piece, length replaced, incoming octants allowed, extra)
        for i, (a, b) in enumerate(zip(pts, pts[1:])):
            d, (ux, uy) = math.dist(a, b), unit(a, b)
            o = octant(a, b)
            last = i == len(pts) - 2
            n = max(1, int(d // (STEP * 2)))
            for k in range(1, n + 1):
                q = b if k == n else (a[0] + round((b[0] - a[0]) * k / n), a[1] + round((b[1] - a[1]) * k / n))
                if pad.has(q):
                    continue
                at_end = last and k == n
                if at_end and (kind in ('via', 'branch') or isinstance(kind, Pad)):
                    continue
                targets.append((q, i, total[i] + d * k / n, (ux, uy)))
            if last and kind in ('via', 'branch'):
                targets.append((b, i, total[-1], None if rest is None else (ux, uy)))
            if last and isinstance(kind, Pad):
                for s, ax, h, off in self.starts(kind, width, level):
                    targets.append((s, i, total[-1], (-ax[0], -ax[1])))
        joined = []
        if targets and kind in ('via', 'branch'):
            b = pts[-1]
            for u in self.tracks:
                if u[4] == net and u[3] == layer and id(u) not in {id(s) for s in segs}:
                    for k in (0, 1):
                        if math.dist(u[k], b) < EPS:
                            joined.append(unit(b, u[1 - k]))
                    if seg_point(b, *u[:2]) < EPS and math.dist(u[0], b) > EPS and math.dist(u[1], b) > EPS:
                        joined += [unit(b, u[0]), unit(b, u[1])]
        xs, ys = [p[0] for p in pts] + [pad.box[0], pad.box[2]], [p[1] for p in pts] + [pad.box[1], pad.box[3]]
        region = (min(xs) - 3 * MM, min(ys) - 3 * MM, max(xs) + 3 * MM, max(ys) + 3 * MM)
        foreign, own = self.near(layer, net, region, width, {id(s) for s in segs})
        memo = {}

        def clear(a, b):
            key = (a, b)
            if key not in memo:
                memo[key] = self.inside(a, width / 2) and self.inside(b, width / 2) and all(f(a, b) >= g for f, g in foreign)
            return memo[key]

        cand, tie = [], 0
        for s, ax, h, off in self.starts(pad, width, level):
            for leg in legs:
                a = (s[0] + ax[0] * (h + leg), s[1] + ax[1] * (h + leg))
                if not clear(s, a):
                    break
                for q, i, repl, tang in targets:
                    for mid in self.joints(a, q, full):
                        path = [s, a, *mid, q]
                        path = [p for k, p in enumerate(path) if k == 0 or p != path[k - 1]]
                        bad, bends = False, 0
                        for k in range(1, len(path) - 1):
                            u, v = unit(path[k - 1], path[k]), unit(path[k], path[k + 1])
                            c = u[0] * v[0] + u[1] * v[1]
                            if c < 0.70:
                                bad = True
                                break
                            bends += c < 0.999
                        if bad:
                            continue
                        u = unit(path[-2], path[-1])
                        cost = 0.0
                        if tang is not None:
                            c = u[0] * tang[0] + u[1] * tang[1]
                            if isinstance(kind, Pad) and repl == total[-1]:
                                if c < 0.999:
                                    continue
                                lastleg = math.dist(path[-2], path[-1])
                                if lastleg < min(kind.half) + LEG_MIN:
                                    continue
                            elif c < -0.01:
                                continue
                            cost += 0 if c > 0.999 else 0.3 if c > 0.7 else 1.5
                        for w in joined if repl == total[-1] else ():
                            c = -(u[0] * w[0] + u[1] * w[1])         # angle between the two tracks at the joint
                            if c < -0.72:
                                bad = True
                            cost += 4.0 if c < -0.01 else 0
                        if bad:
                            continue
                        length = sum(math.dist(p, r) for p, r in zip(path, path[1:]))
                        cost += (length - repl) / MM + 0.25 * bends + off / MM * 3 + (0.4 if leg < 200000 else 0)
                        tie += 1
                        cand.append((cost, tie, path, i, repl == total[-1] and (rest is None)))
        heapq.heapify(cand)
        best, tried = None, 0
        while cand:
            cost, _, path, i, whole = heapq.heappop(cand)
            if best and cost >= best[0]:
                break
            tried += 1
            if not all(clear(a, b) for a, b in zip(path, path[1:])):
                continue
            # copper of the same net: do not run along or across it
            for u in own:
                for k, (a, b) in enumerate(zip(path, path[1:])):
                    if cross(a, b, u[0], u[1]):
                        cost += 1.5
                    elif k and seg_seg(a, b, u[0], u[1]) < width / 2 + u[2] / 2 + 100000 and math.dist(path[-1], u[0]) > EPS and math.dist(path[-1], u[1]) > EPS:
                        cost += 0.7
            if best is None or cost < best[0]:
                best = (cost, path, i, whole)
        if best is None or best[0] > 12:
            return None
        return best, pts, segs, kind, rest

    def apply(self, t, result):
        (cost, path, i, whole), pts, segs, kind, rest = result
        for k, s in enumerate(segs):
            if k < i or (k == i and whole):
                self.tracks = [u for u in self.tracks if u is not s]
            elif k == i:
                a, b = pts[i], pts[i + 1]
                far = s[1] if math.dist(s[0], a) < math.dist(s[1], a) else s[0]
                if math.dist(path[-1], far) < 10000:
                    self.tracks = [u for u in self.tracks if u is not s]
                else:
                    s[0], s[1] = path[-1], far
        for a, b in zip(path, path[1:]):
            self.tracks.append([a, b, t[2], t[3], t[4]])

    def run(self, passes=5, log=print):
        log('pad exits: %d slanted before' % len(self.slanted()), flush=True)
        for n in range(passes):
            todo = self.slanted()
            todo.sort(key=lambda e: math.dist(e[0][0], e[0][1]))
            done = 0
            for t, end, pad in todo:
                if not any(u is t for u in self.tracks) or pad.has(t[0]) == pad.has(t[1]) or self.square(t[0], t[1]):
                    continue
                end = 0 if pad.has(t[0]) else 1
                r = self.solve(t, end, pad, min(n, 2), t[4] in self.wide and n < 3)
                if r:
                    self.apply(t, r)
                    done += 1
            log('  pass %d: %d straightened, %d left' % (n + 1, done, len(self.slanted())), flush=True)
            if not done and n > 2:
                break
        before, done = self.short(), 0
        for level in (0, 1, 2):
            for t, end, pad in self.short():
                if any(u is t for u in self.tracks) and pad.has(t[0]) != pad.has(t[1]):
                    r = self.solve(t, 0 if pad.has(t[0]) else 1, pad, level, True)
                    if r and r[0][0] < 4:
                        self.apply(t, r)
                        done += 1
        log('  supplies with a short straight piece: %d, lengthened %d, left %d' % (len(before), done, len(self.short())), flush=True)
        return self.slanted()

    def write(self):
        for t in list(self.board.GetTracks()):
            if t.Type() == pcbnew.PCB_TRACE_T:
                self.board.Delete(t)
        for a, b, w, layer, net in self.tracks:
            if math.dist(a, b) < 1:
                continue
            t = pcbnew.PCB_TRACK(self.board)
            t.SetStart(pcbnew.VECTOR2I(*map(int, a))); t.SetEnd(pcbnew.VECTOR2I(*map(int, b)))
            t.SetWidth(w); t.SetLayer(layer); t.SetNet(self.codes[net])
            self.board.Add(t)


def straighten(board, clearance=0.2, inside=None, wide=()):
    r = Router(board, clearance, inside, wide)
    left = r.run()
    for t, end, p in left:
        print('  still slanted: %s %s on %s' % (p.name, p.net, board.GetLayerName(t[3])))
    r.write()
    return r


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from gen_pcb import on_board, POWER_04, POWER_03
    b = pcbnew.LoadBoard(sys.argv[1])
    straighten(b, inside=on_board, wide=set(POWER_04) | set(POWER_03))
    pcbnew.SaveBoard(sys.argv[2], b)
