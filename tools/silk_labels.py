"""Reference texts to free places: not on pads, holes, parts, other texts or silkscreen lines, inside the board.
Texts without a free place near their part are hidden (the part stays findable in KiCad); their names are returned."""
import math
import pcbnew

T = pcbnew.ToMM
SIZES = ((0.9, 0.14), (0.8, 0.13))
GAP = 0.12


def box(item, grow=0.0):
    b = item.GetBoundingBox()
    return T(b.GetLeft()) - grow, T(b.GetTop()) - grow, T(b.GetRight()) + grow, T(b.GetBottom()) + grow


def hit(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def tidy(board, inside):
    """inside(x, y) in board file mm: True where silkscreen may be."""
    fixed, bodies = [], {}
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        body = []
        for p in fp.Pads():
            fixed.append(box(p, 0.15))
            body.append(box(p))
        for g in fp.GraphicalItems():
            if g.GetClass() in ('PCB_TEXT', 'PCB_FIELD'):
                if g.GetLayer() == pcbnew.F_SilkS and g.IsVisible():
                    fixed.append(box(g, GAP))
                continue
            if g.GetLayer() == pcbnew.F_SilkS:
                fixed.append(box(g, GAP))
            elif g.GetLayer() == pcbnew.F_Fab:
                body.append(box(g))
        if body:
            b = (min(q[0] for q in body), min(q[1] for q in body), max(q[2] for q in body), max(q[3] for q in body))
            bodies[ref] = b
            fixed.append(b)
    for d in board.GetDrawings():
        if d.GetLayer() == pcbnew.F_SilkS:
            fixed.append(box(d, GAP))
    fps = [f for f in board.GetFootprints() if f.Reference().IsVisible() and f.GetReference() in bodies
           and f.Reference().GetLayer() == pcbnew.F_SilkS]

    def options(fp):
        r, out = fp.Reference(), []
        x0, y0, x1, y1 = bodies[fp.GetReference()]
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        for n, (h, s) in enumerate(SIZES):
            r.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(h), pcbnew.FromMM(h))); r.SetTextThickness(pcbnew.FromMM(s))
            for rot in (0, 90):
                r.SetTextAngleDegrees(rot); r.SetKeepUpright(True)
                r.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER); r.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
                r.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(cx), pcbnew.FromMM(cy)))
                b = box(r)
                w2, h2, ox, oy = (b[2] - b[0]) / 2, (b[3] - b[1]) / 2, (b[0] + b[2]) / 2 - cx, (b[1] + b[3]) / 2 - cy
                for far in (0.15, 0.35, 0.6, 0.9, 1.3, 1.8, 2.4):
                    for k in range(-8, 9):
                        f = k / 8
                        for x, y in ((cx + f * ((x1 - x0) / 2 + w2 * 0.6), y0 - h2 - far), (cx + f * ((x1 - x0) / 2 + w2 * 0.6), y1 + h2 + far),
                                     (x0 - w2 - far, cy + f * ((y1 - y0) / 2 + h2 * 0.6)), (x1 + w2 + far, cy + f * ((y1 - y0) / 2 + h2 * 0.6))):
                            q = (x - w2, y - h2, x + w2, y + h2)
                            if not all(inside(u, v) for u in (q[0], q[2]) for v in (q[1], q[3])):
                                continue
                            if any(hit(q, o) for o in fixed):
                                continue
                            out.append((n * 1.2 + far * 2 + abs(f) * 0.7 + rot / 300, q, (x - ox, y - oy), rot, h, s))
        out.sort(key=lambda o: o[0])
        return out

    todo = {f.GetReference(): options(f) for f in fps}
    chosen = {}
    # fewest places first; a text without a place pushes the ones in its way out (at most a few rounds)
    queue = sorted(todo, key=lambda r: len(todo[r]))
    tries = {}
    while queue:
        ref = queue.pop(0)
        tries[ref] = tries.get(ref, 0) + 1
        best = None
        for o in todo[ref]:
            block = [r for r, c in chosen.items() if hit(o[1], c[1])]
            cost = o[0] + sum(3 + 2 * tries[r] for r in block)
            if best is None or cost < best[0]:
                best = (cost, o, block)
        if best is None or tries[ref] > 12:
            continue
        for r in best[2]:
            del chosen[r]; queue.append(r)
        chosen[ref] = best[1]
    lost = []
    for fp in fps:
        ref, r = fp.GetReference(), fp.Reference()
        if ref not in chosen:
            r.SetVisible(False); lost.append(ref)
            continue
        _, _, (x, y), rot, h, s = chosen[ref]
        r.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(h), pcbnew.FromMM(h))); r.SetTextThickness(pcbnew.FromMM(s))
        r.SetTextAngleDegrees(rot); r.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
    return sorted(lost)


if __name__ == '__main__':
    import sys
    b = pcbnew.LoadBoard(sys.argv[1])
    print('no place:', tidy(b, lambda x, y: 50.3 < x < 149.7 and 50.3 < y < 135.7
                            and all(math.dist((x, y), c) > 10.3 for c in ((50, 50), (150, 50), (50, 136), (150, 136)))))
    pcbnew.SaveBoard(sys.argv[2], b)
