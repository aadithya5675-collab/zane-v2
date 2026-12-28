"""Fusion script: lift pulley with a 20 mm drum (operator 2026-12-28; the one before had 15). Same outside (30 x 32.5 mm), shaft hole, cable hole and magnet seat, measured from the operator's
"pully with gear updated.stl". mm, axis = z. Its gear pocket was empty and is filled here: the cable
goes through the drum and the hole in the motor shaft and locks them together. Prints standing with the motor end down, no supports."""
import math
import adsk.core as C, adsk.fusion as F
OUT = 'C:/Users/Aadithya/Desktop/zane_v1/zane-v2/cad/'
P = lambda x, y, z=0.0: C.Point3D.create(x / 10, y / 10, z / 10)
OPS = F.FeatureOperations
R = 10.0                                                   # drum


def run(_):
    app = C.Application.get(); app.documents.add(C.DocumentTypes.FusionDesignDocumentType)
    d = F.Design.cast(app.activeProduct); d.designType = F.DesignTypes.DirectDesignType; root = d.rootComponent
    c = root.occurrences.addNewComponent(C.Matrix3D.create()).component; c.name = 'Lift pulley 20 mm'
    def lines(s, pts):
        q = [s.modelToSketchSpace(p) for p in pts]; g = s.sketchCurves.sketchLines
        first = last = g.addByTwoPoints(*[C.Point3D.create(k.x, k.y, 0) for k in q[:2]])
        for k in q[2:]: last = g.addByTwoPoints(last.endSketchPoint, C.Point3D.create(k.x, k.y, 0))
        g.addByTwoPoints(last.endSketchPoint, first.startSketchPoint); return max(s.profiles, key=lambda p: p.areaProperties().area)
    boss = [(7 - 3 * math.sin(math.radians(t)), 30.5 - 2.5 * math.cos(math.radians(t))) for t in range(0, 91, 15)]
    # outline (radius, height): lower disc, 45 deg up to the drum, drum, 45 deg to the upper disc (nothing hangs), boss with the magnet seat
    half = [(3.09, -2), (14.2, -2), (15, -1.2), (15, .8), (13.8, 2), (13, 2), (R, 5), (R, 19), (15, 24), (15, 27.2), (14.2, 28), *boss, (2.1, 30.5), (2.1, 28.5), (0, 28.5), (0, 28), (3.09, 28)]
    s = c.sketches.add(c.xZConstructionPlane)
    i = c.features.revolveFeatures.createInput(lines(s, [P(r, 0, z) for r, z in half]), c.zConstructionAxis, OPS.NewBodyFeatureOperation)
    i.setAngleExtent(False, C.ValueInput.createByReal(2 * math.pi)); b = c.features.revolveFeatures.add(i).bodies.item(0); s.deleteMe()
    t = F.TemporaryBRepManager.get(); cyl = lambda a, q, r: c.bRepBodies.add(t.createCylinderOrCone(P(*a), r / 10, P(*q), r / 10))
    cut = [cyl((0, -16, 18), (0, 16, 18), 1.8)]          # cable hole across the drum and the shaft
    o = C.ObjectCollection.create(); [o.add(k) for k in cut]
    i = c.features.combineFeatures.createInput(b, o); i.operation = OPS.CutFeatureOperation; c.features.combineFeatures.add(i); b.name = 'pulley 20 mm'
    q = b.boundingBox; print('solid', b.isSolid, 'pieces', b.lumps.count, 'cm3 %.1f' % b.volume, 'box', [round(v * 10, 2) for k in (q.minPoint, q.maxPoint) for v in (k.x, k.y, k.z)])
    x = d.exportManager; k = x.createSTLExportOptions(b, OUT + 'pulley_20mm.stl'); k.meshRefinement = F.MeshRefinementSettings.MeshRefinementHigh; x.execute(k)
    x.execute(x.createSTEPExportOptions(OUT + 'pulley_20mm.step', c)); app.activeViewport.fit()
