"""Fusion script: two-piece support for the encoder end of the 20 mm lift pulley (operator's "Motor Alignment 11", 2026-12-29: same axis height, pocket
and screw places, but with a cap, a 2 mm end wall and a foot, because the arm's cable pulls back and up). mm, z = pulley axis as in pulley_20mm.py, y = up, plate at y -34.5.
Two M3 x 50 go through cap, base and plate. Both parts print on the encoder side, no supports."""
import math
import adsk.core as C, adsk.fusion as F
OUT = 'C:/Users/Aadithya/Desktop/zane_v1/zane-v2/cad/'
H = 34.5                    # axis above the plate: measure on the rover, plate to the pulley's rim = H - 15
GAP = .2                    # all round and to both sides
X, W, Z0, Z1, ZS = 20.43, 27.5, 22.2, 30.2, 25.6      # screws, half width, drum side, encoder side, screw place along the axis
P = lambda x, y, z=0.0: C.Point3D.create(x / 10, y / 10, z / 10)
B = F.BooleanTypes


def run(_):
    app = C.Application.get(); app.documents.add(C.DocumentTypes.FusionDesignDocumentType)
    d = F.Design.cast(app.activeProduct); d.designType = F.DesignTypes.DirectDesignType; root = d.rootComponent
    t = F.TemporaryBRepManager.get()
    def box(x0, x1, y0, y1, z0, z1):
        return t.createBox(C.OrientedBoundingBox3D.create(P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), C.Vector3D.create(1, 0, 0), C.Vector3D.create(0, 1, 0), *[(b - a) / 10 for a, b in ((x0, x1), (y0, y1), (z0, z1))]))
    cone = lambda a, ra, b, rb: t.createCylinderOrCone(P(*a), ra / 10, P(*b), rb / 10)
    add, cut = [lambda a, b, k=k: t.booleanOperation(a, b, k) for k in (B.UnionBooleanType, B.DifferenceBooleanType)]
    g = GAP * (math.sqrt(2) - 1)                       # a 45 deg face moved out by GAP
    prof = [(Z0 - .1, Z0 - 9.1 + GAP * math.sqrt(2)), (24 - g, 15 + GAP), (27.2 + g, 15 + GAP), (28 + GAP, 14.2 + g), (28 + GAP, 7.6), (Z1 + .1, 7.6)]
    pocket = None
    for (za, ra), (zb, rb) in zip(prof, prof[1:]):
        if zb - za < 1e-6: continue
        c = cone((0, 0, za), ra, (0, 0, zb), rb)
        if pocket: add(pocket, c)
        else: pocket = c
    base = box(-W, W, -H, 0, Z0, Z1); add(base, box(-W, W, -H, -H + 4, 14, Z1))
    for s in (-1, 1):                                  # ribs of the foot: 45 deg
        r = box(s * 11 - 2, s * 11 + 2, -H + 3, -H + 12, 14, Z0 + 1); m = C.Matrix3D.create(); m.setToRotation(math.pi / 4, C.Vector3D.create(1, 0, 0), P(0, -H + 4, 14))
        k = box(s * 11 - 3, s * 11 + 3, -H + 4, -H + 30, -6, 40); t.transform(k, m); cut(r, k); add(base, r)
    cap = box(-W, W, 0, 6, Z0, Z1); half = cone((0, 0, Z0), 19.5, (0, 0, Z1), 19.5); cut(half, box(-30, 30, -30, 0, 0, 40)); add(cap, half)
    for s in (-1, 1):
        lo, hi = sorted((s * 23.6, s * 25.6)); add(cap, box(lo, hi, -1.5, .5, Z0, Z1))      # key: the halves cannot shift against each other
        cut(base, box(lo - .15, hi + .15, -1.8, .1, Z0 - 1, Z1 + 1))
        for b in (base, cap): cut(b, cone((s * X, -H - 1, ZS), 1.8, (s * X, 30, ZS), 1.8))
        cut(cap, cone((s * X, 6, ZS), 3.5, (s * X, 30, ZS), 3.5))                              # room for the screw head
        lo, hi = sorted((s * 14.5, s * 15.7)); [cut(b, box(lo, hi, -1, 1, 24 - g, 27.2 + g)) for b in (base, cap)]    # no edge at the split, keeps grease
    cut(cap, cone((0, 12, ZS), 1.25, (0, 25, ZS), 1.25))                                       # grease hole
    for b in (base, cap): cut(b, pocket)
    new = lambda n: root.occurrences.addNewComponent(C.Matrix3D.create()).component
    out = []
    for n, b in (('support base', base), ('support cap', cap)):
        c = new(n); c.name = n; q = c.bRepBodies.add(b); q.name = n; out.append(q)
        bb = q.boundingBox; print(n, 'solid', q.isSolid, 'pieces', q.lumps.count, 'cm3 %.2f' % q.volume, [round(v * 10, 2) for k in (bb.minPoint, bb.maxPoint) for v in (k.x, k.y, k.z)])
    both = t.copy(out[0]); add(both, t.copy(out[1])); i = t.copy(out[0]); t.booleanOperation(i, t.copy(out[1]), B.IntersectionBooleanType); print('base in cap mm3', round(i.volume * 1000, 3))
    x = d.exportManager
    x.execute(x.createSTEPExportOptions(OUT + 'pulley_support.step', root))
    flip = C.Matrix3D.create(); flip.setToRotation(math.pi, C.Vector3D.create(1, 0, 0), P(0, 0, Z1 / 2))      # print position: encoder side on the bed
    for q, f in zip(out, ('base', 'cap')):
        p = t.copy(q); t.transform(p, flip); c = new('print'); k = x.createSTLExportOptions(c.bRepBodies.add(p), OUT + 'pulley_support_%s.stl' % f); k.meshRefinement = F.MeshRefinementSettings.MeshRefinementHigh; x.execute(k)
        [o for o in root.occurrences if o.component == c][0].deleteMe()
    # check with the real pulley, and with it moved: nothing may touch until GAP is used up
    n0 = root.occurrences.count; app.importManager.importToTarget(app.importManager.createSTEPImportOptions(OUT + 'pulley_20mm.step'), root)
    pul = [b for o in list(root.allOccurrences)[n0:] for b in o.bRepBodies][0]
    for v in ((0, 0, 0), (.19, 0, 0), (0, .19, 0), (0, 0, .19), (0, 0, -.19), (.3, 0, 0), (0, .3, 0), (0, -.3, 0), (0, 0, .3), (0, 0, -.3)):
        vol = 0
        for q in out:
            p = t.copy(pul); m = C.Matrix3D.create(); m.translation = C.Vector3D.create(*[k / 10 for k in v]); t.transform(p, m); t.booleanOperation(p, t.copy(q), B.IntersectionBooleanType); vol += p.volume * 1000
        print('pulley moved', v, 'cut mm3', round(vol, 3))
    app.activeViewport.fit()
