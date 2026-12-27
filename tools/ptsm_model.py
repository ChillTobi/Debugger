"""3D body of the Phoenix Contact PTSM 0,5/ 2-2,5-H THR (1770885), from the dimensional drawing and photo in its data sheet.
Housing 5.5 x 10 x 5 mm, pins 0.3 x 0.8 mm, 2.1 mm long, 5 mm apart, 2.8 mm behind the wire entry.
Dimensions without a number in the drawing (openings, spring) are measured from it.
KiCad: model x = footprint x, model y = -footprint y, so the wire entry is at y = -2.8.
Usage: python ptsm_model.py <output folder>   (needs cadquery)"""
import os
import sys
import cadquery as cq

X0, X1, Y0, Y1, H = -2.35, 3.15, -2.8, 7.2, 5.0          # housing; Y0 = wire entry side
PINS_X, PINS_Y = (0.0, 2.5), (0.0, 5.0)
BLACK, TIN, COPPER = (0.16, 0.16, 0.17), (0.78, 0.78, 0.76), (0.78, 0.42, 0.20)


def box(x0, y0, z0, x1, y1, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def entry(cx, w, z0, z1, r, y, depth, taper=0):
    """Rounded opening in the front face, going back from y."""
    s = cq.Sketch().rect(w, z1 - z0).vertices().fillet(r)
    # XZ workplane: the normal is -Y, a negative extrusion goes to +Y (into the housing)
    return cq.Workplane('XZ', origin=(cx, y, (z0 + z1) / 2)).placeSketch(s).extrude(-depth, taper=taper)


body = box(X0, Y0, 0, X1, Y1, H).edges('|Y').fillet(0.25)
metal, spring = None, None
for px in PINS_X:
    cx = px - 0.85                                        # middle of the pole: 1.5 mm from the housing side
    body = body.cut(entry(cx, 2.2, 0.2, 2.3, 0.9, Y0, 1.2, 12))                  # wire funnel
    body = body.cut(entry(cx, 1.62, 0.65, 2.0, 0.35, Y0 + 1.1, 5.2))             # wire channel
    body = body.cut(box(cx - 1.0, Y0, 2.48, cx + 1.0, Y0 + 5.0, 3.72))           # release opening (screwdriver)
    body = body.cut(box(cx - 0.55, 3.2, 4.0, cx + 0.55, 4.2, H + 0.1))           # test opening in the top
    body = body.cut(box(cx - 0.95, Y1 - 4.4, 0.5, cx + 0.95, Y1 + 0.1, 4.4))     # contact chamber, open at the back
    # contact: side plate along the pole with the two solder pins, clamping plate under the wire
    m = box(px - 0.15, -0.4, 0.5, px + 0.15, 5.4, 2.3).union(box(px - 0.15, 0.1, 2.3, px + 0.15, 4.1, 4.3))
    m = m.union(box(cx - 0.8, 0.7, 0.5, px, 4.2, 0.72))
    for py in PINS_Y:
        pin = (cq.Workplane('YZ', origin=(px - 0.15, py, 0)).polyline([(-0.4, 0.6), (0.4, 0.6), (0.4, -1.3), (0.27, -2.1),
                                                                      (-0.27, -2.1), (-0.4, -1.3)]).close().extrude(0.3))
        m = m.union(pin)
    metal = m if metal is None else metal.union(m)
    # spring: along the top, bend at the front, leg down and back onto the clamping plate
    path = [(4.5, 0.9), (4.5, 4.05), (0.0, 4.05), (-0.95, 4.2), (-1.3, 3.75), (-1.15, 3.35), (1.1, 1.5), (1.45, 0.85)]
    s = None
    for (y0, z0), (y1, z1) in zip(path, path[1:]):
        dy, dz = y1 - y0, z1 - z0
        n = (dy * dy + dz * dz) ** 0.5
        ox, oz = -dz / n * 0.09, dy / n * 0.09
        seg = (cq.Workplane('YZ', origin=(cx - 0.6, 0, 0)).polyline([(y0 + ox, z0 + oz), (y1 + ox, z1 + oz), (y1 - ox, z1 - oz),
                                                                   (y0 - ox, z0 - oz)]).close().extrude(1.2))
        s = seg if s is None else s.union(seg)
        s = s.union(cq.Workplane('YZ', origin=(cx - 0.6, y1, z1)).circle(0.09).extrude(1.2))
    spring = s if spring is None else spring.union(s)
# rear: cross groove as in the side view, scallops between the poles at the top edge as in the photo
body = body.cut(cq.Workplane('YZ', origin=(X0 - 0.1, 0, 0)).polyline([(Y1 + 0.1, 3.4), (Y1 - 0.3, 3.0), (Y1 - 0.3, 2.0), (Y1 + 0.1, 1.6)])
                .close().extrude(X1 - X0 + 0.2))
for x in (X0 + 0.25, 0.4, X1 - 0.25):
    body = body.cut(box(x - 0.35, Y1 - 0.35, 4.72, x + 0.35, Y1 + 0.1, H + 0.1))
spring = spring.cut(metal)

b = body.val().BoundingBox()
assert abs(b.xlen - 5.5) < 1e-6 and abs(b.ylen - 10) < 1e-6 and abs(b.zlen - 5) < 1e-6, (b.xlen, b.ylen, b.zlen)
assert abs(metal.val().BoundingBox().zmin + 2.1) < 1e-6
assert body.solids().size() == 1, body.solids().size()
a = cq.Assembly(name='PTSM_0.5_2-2.5-H_THR')
a.add(body, name='housing', color=cq.Color(*BLACK))
a.add(metal, name='contacts', color=cq.Color(*TIN))
a.add(spring, name='springs', color=cq.Color(*COPPER))
p = os.path.join(sys.argv[1], 'Phoenix_PTSM-0,5-2-2.5-H-THR.step')
a.save(p)
print(p, os.path.getsize(p))
