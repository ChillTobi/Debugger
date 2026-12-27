"""Closes the connections Freerouting leaves open: A* on a 0.1 mm grid over F / In2 / B.  Unlocked foreign tracks in the
way may be crossed at a price; they are taken out and routed again.  Locked tracks, pads, holes and the outline stay.
Pins behind a decoupling capacitor count as foreign, so a supply still reaches the capacitor first.
KiCad python: close_open.py in.kicad_pcb out.kicad_pcb"""
import heapq, math, os, sys, time
import numpy as np
import pcbnew

T = pcbnew.ToMM
G = 0.1
LAYERS = (pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)
VIA_COST, SOFT = 18.0, 14.0


def close(board, g, limit=600, log=print):
    """g: the gen_pcb module (outline, rules, net widths, DECAPS)."""
    OX, OY, W, H, CL = g.OX, g.OY, g.W, g.H, g.CLEARANCE + 0.004
    nx, ny = int(W / G), int(H / G)
    X, Y = np.arange(nx) * G + G / 2, np.arange(ny) * G + G / 2          # cell centres; U1's pins lie on them
    behind = {(ic, pin) for ic, pin, *_ in g.DECAPS.values()}
    supplies = set(g.POWER_04) | set(g.POWER_03)
    hist = np.zeros((3, nx, ny), np.float32)

    pads = []
    for p in board.GetPads():
        b = p.GetBoundingBox()
        box = (T(b.GetLeft()) - OX, T(b.GetTop()) - OY, T(b.GetRight()) - OX, T(b.GetBottom()) - OY)
        hidden = (p.GetParentFootprint().GetReference(), p.GetNumber()) in behind
        on = [k for k, l in enumerate(LAYERS) if p.IsOnLayer(l)] or ([0, 1, 2] if p.GetDrillSizeX() else [])
        pads.append((p, box, '(hidden)' if hidden else p.GetNetname() or '(none)', on))

    def paint(a, box, r, kind='box', seg=None):
        x0, y0, x1, y1 = box
        i0, i1 = max(0, int((x0 - r) / G) - 1), min(nx, int((x1 + r) / G) + 2)
        j0, j1 = max(0, int((y0 - r) / G) - 1), min(ny, int((y1 + r) / G) + 2)
        if i0 >= i1 or j0 >= j1:
            return
        x, y = X[i0:i1, None], Y[None, j0:j1]
        if kind == 'box':
            d2 = np.maximum(np.maximum(x0 - x, x - x1), 0) ** 2 + np.maximum(np.maximum(y0 - y, y - y1), 0) ** 2
        else:
            ax, ay, bx, by = seg
            dx, dy = bx - ax, by - ay
            n = dx * dx + dy * dy
            u = np.clip(((x - ax) * dx + (y - ay) * dy) / n, 0, 1) if n else 0.0
            d2 = (x - ax - u * dx) ** 2 + (y - ay - u * dy) ** 2
        a[i0:i1, j0:j1] |= d2 < r * r

    def info(t):
        s, e = t.GetStart(), t.GetEnd()
        q = (T(s.x) - OX, T(s.y) - OY, T(e.x) - OX, T(e.y) - OY)
        via = t.Type() == pcbnew.PCB_VIA_T
        r = T(t.GetWidth(pcbnew.F_Cu) if via else t.GetWidth()) / 2
        return q, r, ([0, 1, 2] if via else [LAYERS.index(t.GetLayer())])

    # outline, corner cuts, screw holes, rule areas
    base = {}

    def base_mask(r):
        if r not in base:
            m = np.zeros((nx, ny), bool)
            e = g.EDGE_CLEARANCE + r + 0.005
            m[X < e, :] = m[X > W - e, :] = True
            m[:, Y < e] = m[:, Y > H - e] = True
            for c in g.CORNERS:
                m |= (X[:, None] - c[0]) ** 2 + (Y[None, :] - c[1]) ** 2 < (g.CORNER_R + e) ** 2
            for c in g.HOLES.values():
                m |= (X[:, None] - c[0]) ** 2 + (Y[None, :] - c[1]) ** 2 < (g.HOLE_KEEP + r) ** 2
            base[r] = m
        return base[r]

    def masks(net, r):
        """hard, soft per layer for a round spot of radius r"""
        hard = np.stack([base_mask(r)] * 3)
        soft = np.zeros_like(hard)
        for p, box, n, on in pads:
            if n != net:
                for k in on:
                    paint(hard[k], box, r + CL)
        for x0, y0, x1, y1 in g.ANALOG_KEEPOUT:
            paint(hard[0], (x0, y0, x1, y1), r)
        for t in board.GetTracks():
            if t.GetNetname() == net and not (t.IsLocked() and hidden_track(t)):
                continue
            q, w, on = info(t)
            box = (min(q[0], q[2]), min(q[1], q[3]), max(q[0], q[2]), max(q[1], q[3]))
            for k in on:
                paint((hard if t.IsLocked() else soft)[k], box, r + w + CL, 'seg', q)
        return hard, soft

    hid = [(p, n) for p, _, n, _ in pads if n == '(hidden)']

    def hidden_track(t):                       # the piece capacitor - pin
        return any(p.GetNetname() == t.GetNetname() and (p.HitTest(t.GetStart()) or p.HitTest(t.GetEnd())) for p, _ in hid)

    def groups(net):
        """connected copper of a net (without the hidden pins and their tracks): list of lists of items"""
        items = [(p, on, box) for p, box, n, on in pads if n == net]
        items += [(t, info(t)[2], None) for t in board.GetTracks() if t.GetNetname() == net and not hidden_track(t)]
        shapes = [{k: it.GetEffectiveShape(LAYERS[k]) for k in on} for it, on, _ in items]
        bbs = [it.GetBoundingBox() for it, *_ in items]
        parent = list(range(len(items)))

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]; i = parent[i]
            return i
        for i in range(len(items)):
            for j in range(i):
                if find(i) != find(j) and bbs[i].Intersects(bbs[j]) and any(
                        k in shapes[j] and shapes[i][k].Collide(shapes[j][k], 0) for k in shapes[i]):
                    parent[find(i)] = find(j)
        out = {}
        for i, it in enumerate(items):
            out.setdefault(find(i), []).append(it)
        out = list(out.values())
        if net == 'GND':                       # a via or a through pad reaches the ground plane
            plane = [o for o in out if any(len(i[1]) == 3 for i in o)]
            out = [o for o in out if not any(len(i[1]) == 3 for i in o)] + [[i for o in plane for i in o]]
        return [o for o in out if any(isinstance(i[0], pcbnew.PAD) for i in o)]

    def cells(group, hard):
        m = np.zeros((3, nx, ny), bool)
        for it, on, box in group:
            for k in on:
                if box:
                    x0, y0, x1, y1 = box
                    s = min(0.1, (x1 - x0) / 2 - 0.06, (y1 - y0) / 2 - 0.06)       # well inside the pad
                    m[k][np.ix_((X > x0 + s) & (X < x1 - s), (Y > y0 + s) & (Y < y1 - s))] = True
                else:
                    q, w, _ = info(it)
                    paint(m[k], (min(q[0], q[2]), min(q[1], q[3]), max(q[0], q[2]), max(q[1], q[3])), 0.075, 'seg', q)
        return m & ~hard

    def search(net, src, dst, w):
        hard, soft = masks(net, w / 2)
        vh, vs = masks(net, 0.3)
        for p, box, n, on in pads:                                  # no via in an own pad
            if n == net:
                for k in on:
                    paint(vh[k], box, 0.3)
        vh, vs = vh.any(0), vs.any(0)
        s, d = cells(src, hard), cells(dst, hard)
        square = np.zeros((3, nx, ny), bool)                        # out of a pad only straight
        for p, box, n, on in pads:
            if n == net:
                for k in on:
                    paint(square[k], box, 0.12)
        square = square.ravel().tolist()
        if not s.any() or not d.any():
            return None
        cost = 1.0 + (SOFT * soft + hist * soft).astype(np.float64)
        vcost = (VIA_COST + 6 * SOFT * vs + hist.max(0) * vs * 3).ravel().tolist()
        cost, hard, vh = cost.ravel().tolist(), hard.ravel().tolist(), vh.ravel().tolist()
        di = np.argwhere(d)
        lo, hi = di.min(0), di.max(0)
        lx, hx, ly, hy = lo[1], hi[1], lo[2], hi[2]
        goal = d.ravel().tolist()
        N = nx * ny

        def h(i, j):
            a, b = max(lx - i, i - hx, 0), max(ly - j, j - hy, 0)
            return max(a, b) + 0.414 * min(a, b)
        best, came, done, heap = {}, {}, set(), []
        for k, i, j in np.argwhere(s):
            c = int(k) * N + int(i) * ny + int(j)
            best[c] = 0.0
            heap.append((h(i, j), c, 8))
        heapq.heapify(heap)
        D = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]
        while heap:
            f, c, dr = heapq.heappop(heap)
            if c in done:
                continue
            done.add(c)
            if goal[c]:
                path = [c]
                while c in came:
                    c = came[c]; path.append(c)
                return [(c // N, c % N // ny, c % ny) for c in path[::-1]]
            k, r = divmod(c, N)
            i, j = divmod(r, ny)
            b0 = best[c]
            for n, (di_, dj) in enumerate(D):
                if dr != 8 and min((n - dr) % 8, (dr - n) % 8) > 1:        # no 90 degree corners
                    continue
                a, b = i + di_, j + dj
                if not (0 <= a < nx and 0 <= b < ny):
                    continue
                e = k * N + a * ny + b
                if hard[e] or e in done or (di_ and dj and (square[c] or square[e])):
                    continue
                v = b0 + cost[e] * (1.41421 if di_ and dj else 1.0) + (0.6 if n != dr and dr != 8 else 0)
                if v < best.get(e, 1e18):
                    best[e] = v; came[e] = c
                    heapq.heappush(heap, (v + h(a, b), e, n))
            if not vh[r]:
                for k2 in range(3):
                    e = k2 * N + r
                    if k2 != k and not hard[e] and e not in done:
                        v = b0 + vcost[r]
                        if v < best.get(e, 1e18):
                            best[e] = v; came[e] = c
                            heapq.heappush(heap, (v + h(i, j), e, 8))
        return None

    def lay(net, path, w):
        new, code = [], board.FindNet(net)
        P = lambda c: pcbnew.VECTOR2I(pcbnew.FromMM(float(X[c[1]] + OX)), pcbnew.FromMM(float(Y[c[2]] + OY)))
        k = 0
        while k < len(path) - 1:
            a, b = path[k], path[k + 1]
            if a[0] != b[0]:
                v = pcbnew.PCB_VIA(board)
                v.SetPosition(P(a)); v.SetViaType(pcbnew.VIATYPE_THROUGH); v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
                v.SetWidth(pcbnew.F_Cu, pcbnew.FromMM(0.6)); v.SetDrill(pcbnew.FromMM(0.3)); v.SetNet(code)
                new.append(v); k += 1
                continue
            d = (b[1] - a[1], b[2] - a[2])
            e = k + 1
            while e < len(path) - 1 and path[e + 1][0] == a[0] and (path[e + 1][1] - path[e][1], path[e + 1][2] - path[e][2]) == d:
                e += 1
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(P(a)); t.SetEnd(P(path[e])); t.SetWidth(pcbnew.FromMM(w)); t.SetLayer(LAYERS[a[0]]); t.SetNet(code)
            new.append(t); k = e
        for t in new:
            board.Add(t)
        return new

    def prune(net):
        """take out loose ends"""
        while True:
            own = [t for t in board.GetTracks() if t.GetNetname() == net]
            loose = []
            for t in own:
                if t.IsLocked():
                    continue
                q, r, on = info(t)
                rest = [u for u in own if u is not t and u.m_Uuid.AsString() != t.m_Uuid.AsString()]
                if t.Type() == pcbnew.PCB_VIA_T:
                    if net == 'GND':
                        continue
                    touch = set()
                    for u in rest:
                        _, _, uo = info(u)
                        for k in uo:
                            if u.GetEffectiveShape(LAYERS[k]).Collide(t.GetEffectiveShape(LAYERS[k]), 0):
                                touch.add(k)
                    for p, box, n, po in pads:
                        if p.GetNetname() == net and p.HitTest(t.GetPosition()):
                            touch.update(po)
                    if len(touch) < 2:
                        loose.append(t)
                    continue
                k = on[0]
                for v in (t.GetStart(), t.GetEnd()):
                    spot = pcbnew.SHAPE_CIRCLE(v, pcbnew.FromMM(0.02))
                    if not any(p.GetNetname() == net and k in po and p.HitTest(v) for p, _, _, po in pads) and not any(
                            k in info(u)[2] and u.GetEffectiveShape(LAYERS[k]).Collide(spot, 0) for u in rest):
                        loose.append(t)
                        break
            if not loose:
                return
            for t in loose:
                board.Delete(t)

    t0 = time.time()
    names = sorted({n for _, _, n, _ in pads if n and not n.startswith('(') and not n.startswith('unconnected')})
    for n in names:
        prune(n)
    queue = [n for n in names if len(groups(n)) > 1]
    log('nets open:', len(queue), queue, flush=True)
    count = 0
    dead = {}
    while queue and time.time() - t0 < limit:
        net = queue.pop(0)
        gr = groups(net)
        if len(gr) < 2:
            continue
        gr.sort(key=len)
        path = None
        for w in ((0.3, 0.2) if net in supplies else (0.2,)):
            path = search(net, gr[0], [i for o in gr[1:] for i in o], w)
            if path:
                break
        if not path:
            dead[net] = dead.get(net, 0) + 1
            log('  no way at all:', net, [getattr(i[0], 'GetNumber', lambda: '')() for i in gr[0]][:4], flush=True)
            if dead[net] < 3:
                queue.append(net)
            continue
        new = lay(net, path, w)
        count += 1
        out = {}
        for t in list(board.GetTracks()):
            if t.GetNetname() == net or t.IsLocked():
                continue
            on = info(t)[2]
            for u in new:
                if any(k in on and t.GetEffectiveShape(LAYERS[k]).Collide(u.GetEffectiveShape(LAYERS[k]), pcbnew.FromMM(0.199)) for k in info(u)[2]):
                    out.setdefault(t.GetNetname(), []).append(t)
                    break
        for n, ts in out.items():
            for t in ts:
                board.Delete(t)
            prune(n)
            if n not in queue:
                queue.append(n)
        for k, i, j in path:                                          # contested places get dearer
            hist[k, max(0, i - 2):i + 3, max(0, j - 2):j + 3] += 1.5 if out else 0
        if len(groups(net)) > 1 and net not in queue:
            queue.insert(0, net)
        log('%4.0f s  %-22s laid, out: %s, still open %d' % (time.time() - t0, net, sorted(out), len(queue)), flush=True)
    left = [n for n in names if len(groups(n)) > 1]
    log('routes laid:', count, ' nets still open:', left or 'none', flush=True)
    return left


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import gen_pcb
    b = pcbnew.LoadBoard(sys.argv[1])
    left = close(b, gen_pcb, int(sys.argv[3]) if len(sys.argv) > 3 else 600)
    pcbnew.SaveBoard(sys.argv[2], b)
    sys.exit(1 if left else 0)
