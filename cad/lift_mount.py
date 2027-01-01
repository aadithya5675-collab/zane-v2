"""Fusion script: lift pulley with a 25 mm drum, and ONE mount that carries both its encoder end and the AS5600 board, on the three plate holes of the old encoder bracket (operator 2026-12-29).
mm, z = pulley axis (z = x in the rover assembly + 12.2), y = up, plate at y -34.5. The motor side and shaft hole are those of pulley_20mm.py: the motor mount stays; the cable hole is in line with the one in the motor shaft (z 18.5).
Print: pulley standing on the motor end, mount on its feet, cap on the pulley side; no supports."""
import math, os
import adsk.core as C, adsk.fusion as F
OUT = os.path.expanduser('~/Desktop/zane_v1/zane-v2/cad/')       # Fusion runs it: no __file__ there
H = 34.5                    # axis above the plate
R, RIM = 12.5, 20.5         # drum and walls: 8 mm high (were 10 and 15: 5 mm)
J, GAP = 10.0, .2           # journal, and the play round it
INS = 2.05                  # radius of the holes for the M3 x 3 brass inserts (operator: 4.1 mm)
Z0, Z1, W, XS = 31.5, 41.5, 29.0, 22.0        # bearing block along the axis, half width, cap screws
ZB, HB, RP = 51.5, 7.95, 4.5       # front of the encoder board (10 mm behind the block: room for its wires), its holes, its posts
ZM = ZB - 1.75 - 2.0        # magnet: 2 mm from the chip (1.75 high); the AS5600 needs 0.5 to 3
P = lambda x, y, z=0.0: C.Point3D.create(x / 10, y / 10, z / 10)
V = C.Vector3D.create
B = F.BooleanTypes


def run(_):
    app = C.Application.get(); app.documents.add(C.DocumentTypes.FusionDesignDocumentType)
    d = F.Design.cast(app.activeProduct); d.designType = F.DesignTypes.DirectDesignType; root = d.rootComponent
    t = F.TemporaryBRepManager.get()
    def box(x0, x1, y0, y1, z0, z1):
        return t.createBox(C.OrientedBoundingBox3D.create(P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), V(1, 0, 0), V(0, 1, 0), *[(b - a) / 10 for a, b in ((x0, x1), (y0, y1), (z0, z1))]))
    cone = lambda a, ra, b, rb: t.createCylinderOrCone(P(*a), ra / 10, P(*b), rb / 10)
    add, cut = [lambda a, b, k=k: t.booleanOperation(a, b, k) for k in (B.UnionBooleanType, B.DifferenceBooleanType)]
    def turned(prof):                                  # solid from (height, radius) pairs
        s = None
        for (za, ra), (zb, rb) in zip(prof, prof[1:]):
            if zb - za < 1e-6: continue
            c = cone((0, 0, za), ra, (0, 0, zb), rb)
            if s: add(s, c)
            else: s = c
        return s
    def seat(b, p, v, deep):                           # M3 x 3 insert pressed in with a hot iron: guiding edge, 3.5 mm seat, then room for the screw
        q = lambda k: tuple(a + c * k for a, c in zip(p, v))
        cut(b, cone(q(.6), INS, q(-.01), INS + .4)); cut(b, cone(q(3.5), INS, q(-.5), INS)); cut(b, cone(q(deep), 1.7, q(3), 1.7))
    g = GAP * (math.sqrt(2) - 1)
    collar = [(34.2, J), (36.2, J + 2), (36.8, J + 2), (38.8, J)]       # keeps the pulley from sliding along the shaft: the magnet's distance stays
    arc = lambda z, r, q, up: [(z + q * (1 - math.cos(k * math.pi / 12)) if up else z + q * math.sin(k * math.pi / 12), r + q * (1 - math.sin(k * math.pi / 12)) if up else r + q * (1 - math.cos(k * math.pi / 12))) for k in range(7)]
    pul = turned([(-2, 14.2), (-1.2, 15), (4.3, RIM), (5.5, RIM), (6.8, R + 2), *arc(6.8, R, 2, True)[1:], (21, R), (28.5, RIM), (29.4, RIM), (30, RIM - .6), *arc(30, J, 3, True), *collar, (40.9, J), (44.9, 6), (ZM - .5, 6), (ZM, 5.5)])
    cut(pul, cone((0, 0, -3), 3.09, (0, 0, 27), 3.09)); cut(pul, cone((0, 0, 27), 3.09, (0, 0, 29.5), .6)); cut(pul, cone((0, 0, ZM - 2), 2.1, (0, 0, ZM + 1), 2.1)); cut(pul, cone((0, -30, 18.5), 1.8, (0, 30, 18.5), 1.8))
    for s in (-1, 1): cut(pul, cone((0, s * (R - 1), 18.5), 1.8, (0, s * (R + .2), 18.5), 2.5))      # no sharp edge for the cable
    pocket = turned([(Z0 - .1, J + 1), (33.1, J + GAP), (34.2 - g, J + GAP), (36.2 - g, J + 2 + GAP), (36.8 + g, J + 2 + GAP), (38.8 + g, J + GAP), (41.1, J + GAP), (44.3, 7), (ZB + 1, 7)])

    base = box(-W, W, -H, 0, Z0, Z1); f = -H + 5       # feet as the old bracket: 5 mm, M4 at the same places
    add(base, box(-19, 19, -H, f, 38, 53.2)); add(base, box(-7, 7, -H, f, 46, 66.2))
    for x, z in ((-19, 46.2), (19, 46.2), (0, 66.2)): add(base, cone((x, -H, z), 7, (x, f, z), 7))
    add(base, box(-HB - RP, HB + RP, -H, -20, Z1 - 1, ZB))                                     # pillar under the board, two walls up to its lower posts
    for q in (-1, 1): add(base, box(*sorted((q * (HB - RP), q * (HB + RP))), -21, -HB, Z1 - 1, ZB)); add(base, cone((q * HB, -HB, Z1 - 1), RP, (q * HB, -HB, ZB), RP))
    rib = box(-6, 6, f - 1, -20, ZB - 1, 61); k = box(-8, 8, 0, 40, -30, 60); m = C.Matrix3D.create(); m.setToRotation(math.pi / 4, V(1, 0, 0), P(0, 0, 0)); m.translation = V(0, -2.0, ZB / 10); t.transform(k, m); cut(rib, k); add(base, rib)
    cap = box(-W, W, 0, 6, Z0, Z1); half = cone((0, 0, Z0), 18, (0, 0, Z1), 18); cut(half, box(-30, 30, -30, 0, 0, 60)); add(cap, half)
    app.activeViewport.fit(); work = root.occurrences.addNewComponent(C.Matrix3D.create()); wc = work.component
    def rounded(body, radii, label):                   # every inner corner gets the largest radius that works, the outer upright ones 2 mm
        b = wc.bRepBodies.add(body); done = {}
        def inner(e):
            if e.faces.count != 2: return None
            _, p = e.evaluator.getPointAtParameter(sum(e.evaluator.getParameterExtents()[1:]) / 2)
            n = [q.evaluator.getNormalAtPoint(p)[1] for q in e.faces]
            if abs(n[0].dotProduct(n[1])) > .95: return None
            v = n[0].copy(); v.subtract(n[1]); v.scaleBy(.005); w = p.copy(); w.translateBy(v)
            return b.pointContainment(w) == F.PointContainment.PointInsidePointContainment
        def go(want, sizes):
            tried = set()
            while True:
                e = next((e for e in b.edges if e.length > .15 and want(e) and (k := (round(e.pointOnEdge.x, 2), round(e.pointOnEdge.y, 2), round(e.pointOnEdge.z, 2))) not in tried), None)
                if not e: return
                tried.add(k)
                for q in sizes:
                    try:
                        o = C.ObjectCollection.create(); o.add(e); i = wc.features.filletFeatures.createInput(); i.edgeSetInputs.addConstantRadiusEdgeSet(o, C.ValueInput.createByReal(q / 10), False)
                        wc.features.filletFeatures.add(i); done[q] = done.get(q, 0) + 1; break
                    except RuntimeError: pass
        go(lambda e: inner(e) is True, radii)
        upright = lambda e: F and e.geometry.curveType == C.Curve3DTypes.Line3DCurveType and abs(e.startVertex.geometry.y - e.endVertex.geometry.y) > e.length * .99 and e.length > .4
        if 'base' in label: go(lambda e: upright(e) and inner(e) is False, (2, 1))
        print(label, 'fillets (radius: how many)', done, 'inner corners left', sum(inner(e) is True for e in b.edges if e.length > .15)); return t.copy(b)
    for s in (-1, 1):
        add(cap, cone((s * HB, HB, Z1 - 1), RP, (s * HB, HB, ZB), RP))
    base = rounded(base, (3, 2, 1), 'base'); cap = rounded(cap, (2.5, 1.5, .8), 'cap'); work.deleteMe()
    for s in (-1, 1):
        lo, hi = sorted((s * 25.5, s * 27.3)); add(cap, box(lo, hi, -1.5, .5, Z0, Z1)); cut(base, box(lo - .15, hi + .15, -1.8, .1, Z0 - 1, Z1 + 1))
        seat(base, (s * XS, 0, 36.5), (0, -1, 0), 10)
        cut(cap, cone((s * XS, -3, 36.5), 1.7, (s * XS, 30, 36.5), 1.7)); cut(cap, cone((s * XS, 6, 36.5), 3.6, (s * XS, 30, 36.5), 3.6))
        lo, hi = sorted((s * 9.7, s * 10.7)); [cut(b, box(lo, hi, -1, 1, 32.5, 40.5)) for b in (base, cap)]
        cut(base, cone((s * 19, -H - 1, 46.2), 2.25, (s * 19, 0, 46.2), 2.25))
        cut(base, cone((s * 19, f, 46.2), 4.6, (s * 19, 0, 46.2), 4.6))
    cut(base, cone((0, -H - 1, 66.2), 2.25, (0, 0, 66.2), 2.25)); cut(base, cone((0, f, 66.2), 4.6, (0, 0, 66.2), 4.6)); cut(cap, cone((0, 5, 36.5), 1.25, (0, 30, 36.5), 1.25))
    low = box(-40, 40, -60, 0, 0, 90); high = box(-40, 40, 0, 60, 0, 90)
    for b, y in ((base, -HB), (cap, HB)):
        cut(b, pocket)
        for s in (-1, 1): seat(b, (s * HB, y, ZB), (0, 0, -1), 9)
    out = {}
    for n, b in (('pulley_25mm', pul), ('lift_mount_base', base), ('lift_mount_cap', cap)):
        c = root.occurrences.addNewComponent(C.Matrix3D.create()).component; c.name = n; q = c.bRepBodies.add(b); q.name = n; out[n] = q
        bb = q.boundingBox; print(n, 'solid', q.isSolid, 'pieces', q.lumps.count, 'cm3 %.1f' % q.volume, [round(v * 10, 2) for k in (bb.minPoint, bb.maxPoint) for v in (k.x, k.y, k.z)])
    x = d.exportManager; x.execute(x.createSTEPExportOptions(OUT + 'lift_mount.step', root))
    up = C.Matrix3D.create(); up.setToRotation(math.pi / 2, V(1, 0, 0), P(0, 0, 0))
    for n, q in out.items():
        p = t.copy(q)
        if 'base' in n: t.transform(p, up)
        o = root.occurrences.addNewComponent(C.Matrix3D.create()); s = x.createSTLExportOptions(o.component.bRepBodies.add(p), OUT + n + '.stl'); s.meshRefinement = F.MeshRefinementSettings.MeshRefinementHigh; x.execute(s); o.deleteMe()
    def common(a, b, v=(0, 0, 0)):
        p = t.copy(a); m = C.Matrix3D.create(); m.translation = V(*[k / 10 for k in v]); t.transform(p, m)
        t.booleanOperation(p, t.copy(b), B.IntersectionBooleanType); return round(p.volume * 1000, 2)
    pu, ba, ca = out.values(); print('cap in base', common(ca, ba), 'board', [common(box(-12, 12, -12, 12, ZB, ZB + 1.6), q) for q in out.values()], 'pins', common(box(-12, 12, -12, 12, ZB + 1.6, ZB + 11), ba))
    chip = box(-2.5, 2.5, -3.1, 3.1, ZB - 1.75, ZB); print('chip hits', [common(chip, q) for q in out.values()], 'M4 heads', [common(cone((a, f, z), 4.5, (a, f + 4.5, z), 4.5), ba) for a, z in ((-19, 46.2), (19, 46.2), (0, 66.2))])
    for v in ((0, 0, 0), (.19, 0, 0), (0, .19, 0), (0, -.19, 0), (0, 0, .27), (0, 0, -.27), (.3, 0, 0), (0, .3, 0), (0, 0, .4), (0, 0, -.4)): print('pulley moved', v, 'cuts mm3', common(pu, ba, v), common(pu, ca, v))
    app.activeViewport.fit()
