"""Fusion script: lift pulley with a 25 mm drum whose load is carried by the motor shaft alone (operator 2026-12-29: no tube, no pin). The 606 ball bearing (6 x 17 x 6, SKF W 606-2RS1) sits on the end of the 6 mm motor shaft,
inside the hollow outer wall of the pulley; ONE mount on the three plate holes of the old encoder bracket holds its outer ring and the AS5600 board. The magnet sits in a cup glued on the shaft's end.
mm, z = pulley axis (z = x in the rover assembly + 12.2), y = up, plate at y -34.5. The cable hole is in line with the one in the motor shaft (z 18.5), the shaft ends at 26.5.
Print: pulley standing on the motor end; mount on its feet, support only under the round nose; cup on its magnet side."""
import math
import adsk.core as C, adsk.fusion as F
OUT = 'C:/Users/Aadithya/Desktop/zane_v1/zane-v2/cad/'
H = 34.5                    # axis above the plate
R, RIM = 12.5, 20.5         # drum and walls: 8 mm high
SHAFT, HOLE, END = 3.09, 1.6, 26.5                      # hole for the motor shaft, radius of the cable hole, where the shaft ends
BZ, BW, BO, LIP = 21.2, 6.0, 8.55, 7.3                  # bearing: where it begins, width, radius of its seat, radius of the lip behind its outer ring
NO, HOLLOW, FLOOR, SH = 10.6, 11.2, 20.7, 4.0           # nose of the mount, hollow in the pulley's wall round it, its floor, the shoulder on the bearing's inner ring
INS = 2.05                  # radius of the holes for the M3 x 3 brass inserts (operator: 4.1 mm)
Z0, Z1, W, RB = 29.5, 37.5, 22.0, 16.0                  # block along the axis, half width, its round top
ZB, HB, RP = 45.5, 7.95, 4.5       # front of the encoder board (8 mm behind the block: room for its wires), its holes, its posts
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
    arc = lambda z, r, q, up: [(z + q * (1 - math.cos(k * math.pi / 12)) if up else z + q * math.sin(k * math.pi / 12), r + q * (1 - math.sin(k * math.pi / 12)) if up else r + q * (1 - math.cos(k * math.pi / 12))) for k in range(7)]
    pul = turned([(-2, 14.2), (-1.2, 15), (4.3, RIM), (5.5, RIM), (6.8, R + 2), *arc(6.8, R, 2, True)[1:], (19.5, R), (27, RIM), (27.9, RIM), (28.5, RIM - .6)])
    cut(pul, turned([(FLOOR, HOLLOW - .8), (FLOOR + .8, HOLLOW), (40, HOLLOW)])); add(pul, cone((0, 0, FLOOR - .1), SH, (0, 0, BZ), SH))
    cut(pul, cone((0, 0, -3), SHAFT, (0, 0, 40), SHAFT)); cut(pul, cone((0, -30, 18.5), HOLE, (0, 30, 18.5), HOLE))
    for s in (-1, 1): cut(pul, cone((0, s * (R - 1), 18.5), HOLE, (0, s * (R + .2), 18.5), 2.5))      # no sharp edge for the cable
    cup = turned([(END + .1, 2.9), (BZ + BW, 2.9), (BZ + BW + .001, SH), (BZ + BW + .6, SH), (BZ + BW + 1, SH + .5), (ZM - .4, SH + .5), (ZM, SH + .1)])      # its spigot goes into the bearing's hole, on the shaft's end
    cut(cup, cone((0, 0, ZM - 2), 2.1, (0, 0, ZM + 1), 2.1))
    pocket = turned([(BZ - 1, BO), (BZ + BW + .2, BO), (BZ + BW + .2 + 1e-4, LIP), (Z0 - .6, LIP), (Z0 + 1.1, 5.6), (ZB + 1, 5.6)])

    base = box(-W, W, -H, -4, Z0, Z1); add(base, cone((0, 0, Z0), RB, (0, 0, Z1), RB)); f = -H + 5       # feet as the old bracket: 5 mm, M4 at the same places
    add(base, box(-19, 19, -H, f, Z0, 53.2)); add(base, box(-7, 7, -H, f, 46, 66.2))
    for x, z in ((-19, 46.2), (19, 46.2), (0, 66.2)): add(base, cone((x, -H, z), 7, (x, f, z), 7))
    add(base, box(-HB - RP, HB + RP, -H, -20, Z1 - 1, ZB))                                     # pillar under the board, two walls up to its lower posts
    rib = box(-6, 6, f - 1, -20, ZB - 1, 61); k = box(-8, 8, 0, 40, -30, 60); m = C.Matrix3D.create(); m.setToRotation(math.pi / 4, V(1, 0, 0), P(0, 0, 0)); m.translation = V(0, -2.0, ZB / 10); t.transform(k, m); cut(rib, k); add(base, rib)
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
    for a in (-HB, HB):
        for b in (-HB, HB): add(base, cone((a, b, Z1 - 1), RP, (a, b, ZB), RP))
    add(base, cone((0, 0, BZ + .3), NO, (0, 0, Z0 + 1), NO))
    base = rounded(base, (2, 1, .6), 'base'); work.deleteMe()
    for s in (-1, 1):
        cut(base, cone((s * 19, -H - 1, 46.2), 2.25, (s * 19, 0, 46.2), 2.25))
        cut(base, cone((s * 19, f, 46.2), 4.6, (s * 19, 0, 46.2), 4.6))
    cut(base, cone((0, -H - 1, 66.2), 2.25, (0, 0, 66.2), 2.25)); cut(base, cone((0, f, 66.2), 4.6, (0, 0, 66.2), 4.6))
    cut(base, pocket)
    for a in (-HB, HB):
        for b in (-HB, HB): seat(base, (a, b, ZB), (0, 0, -1), 9)
    out = {}
    for n, b in (('shaft_pulley', pul), ('shaft_mount', base), ('shaft_magnet_cup', cup)):
        c = root.occurrences.addNewComponent(C.Matrix3D.create()).component; c.name = n; q = c.bRepBodies.add(b); q.name = n; out[n] = q
        bb = q.boundingBox; print(n, 'solid', q.isSolid, 'pieces', q.lumps.count, 'cm3 %.1f' % q.volume, [round(v * 10, 2) for k in (bb.minPoint, bb.maxPoint) for v in (k.x, k.y, k.z)])
    x = d.exportManager
    up = C.Matrix3D.create(); up.setToRotation(math.pi / 2, V(1, 0, 0), P(0, 0, 0))
    for n, q in out.items():
        p = t.copy(q)
        if 'mount' in n: t.transform(p, up)
        if 'cup' in n: dn = C.Matrix3D.create(); dn.setToRotation(math.pi, V(1, 0, 0), P(0, 0, 0)); t.transform(p, dn)
        o = root.occurrences.addNewComponent(C.Matrix3D.create()); s = x.createSTLExportOptions(o.component.bRepBodies.add(p), OUT + n + '.stl'); s.meshRefinement = F.MeshRefinementSettings.MeshRefinementHigh; x.execute(s); o.deleteMe()
    def common(a, b, v=(0, 0, 0)):
        p = t.copy(a); m = C.Matrix3D.create(); m.translation = V(*[k / 10 for k in v]); t.transform(p, m)
        t.booleanOperation(p, t.copy(b), B.IntersectionBooleanType); return round(p.volume * 1000, 2)
    pu, ba, cu = out.values(); all4 = list(out.items())
    ring = cone((0, 0, BZ), 8.5, (0, 0, BZ + BW), 8.5); cut(ring, cone((0, 0, 0), 3, (0, 0, 60), 3)); shaft = cone((0, 0, -4), 3, (0, 0, END), 3)
    turning = [t.copy(pu), t.copy(cu)]; still = [t.copy(ba), ring]
    for n, b in (('bearing', ring), ('motor shaft', shaft), ('board', box(-12, 12, -12, 12, ZB, ZB + 1.6)), ('chip', box(-2.5, 2.5, -3.1, 3.1, ZB - 1.75, ZB)), ('magnet', cone((0, 0, ZM - 2), 2, (0, 0, ZM), 2))): print(n, 'cuts', {k: common(b, q) for k, q in all4})
    print('M4 heads', [common(cone((a, f, z), 4.5, (a, f + 4.5, z), 4.5), ba) for a, z in ((-19, 46.2), (19, 46.2), (0, 66.2))])
    for v in ((0, 0, 0), (.6, 0, 0), (0, .6, 0), (0, -.6, 0), (0, 0, .5), (0, 0, -.5)): print('turning parts moved', v, 'touch mount mm3', [common(a, b, v) for a in turning for b in still])
    # the whole assembly for the STEP file: bought parts and the motor (simplified from the rover's CAD: round bodies and an angle bracket)
    motor = cone((0, -7.5, -75), 13.9, (0, -7.5, -32), 13.9); add(motor, cone((0, -7, -32), 18.5, (0, -7, -10), 18.5)); add(motor, shaft); add(motor, cone((0, 0, -10), 6, (0, 0, -4), 6))
    brk = box(-19, 19, -H, 15.5, -10, -5); add(brk, box(-19, 19, -H, f, -10, 10)); cut(brk, cone((0, 0, -20), 6, (0, 0, 0), 6)); cut(motor, cone((0, 0, 18.5), 0.01, (0, 0, 18.51), 0.01)); cut(motor, cone((0, -9, 18.5), 1.5, (0, 9, 18.5), 1.5))
    pcb = box(-12, 12, -12, 12, ZB, ZB + 1.6)
    for a in (-HB, HB):
        for b in (-HB, HB): cut(pcb, cone((a, b, ZB - 1), 1.7, (a, b, ZB + 3), 1.7))
    for n, b in (('motor_with_shaft_simplified', motor), ('motor_bracket_simplified', brk), ('bearing_606', ring), ('magnet_4x2', cone((0, 0, ZM - 2), 2, (0, 0, ZM), 2)), ('AS5600_board', pcb), ('AS5600_chip', box(-2.5, 2.5, -3.1, 3.1, ZB - 1.75, ZB))):
        c = root.occurrences.addNewComponent(C.Matrix3D.create()).component; c.name = n; c.bRepBodies.add(b).name = n
    x.execute(x.createSTEPExportOptions(OUT + 'shaft_lift.step', root)); print('assembly', [o.component.name for o in root.occurrences])
    app.activeViewport.fit()
