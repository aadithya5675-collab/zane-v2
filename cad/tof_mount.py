"""Fusion script: mount for two VL53L0X (GY-VL53L0XV2), fixed, looking ahead and down, under the middle of the deck's front edge, held from below by the camera mount's two M3 holes
(operator 2026-12-29: two VL53L0X, no servo). Run through cad/tools/fscript.py; opens the rover of 28 December in a new document, saves nothing in the Fusion cloud, writes the files in OUT.
One piece, PETG, prints lying on its side as the STL file lies, no supports: the layers run along the arm. Rover axes (mm): x left, -y forward, z up, 0 = middle of the deck, underside; ground z -187.
Board: 25.0 x 10.67 mm (others 25 x 12), holes 19.3 to 20 mm apart at half its height, electronic parts on its back, six pins along its lower edge."""
import math, os
import adsk.core as C, adsk.fusion as F
OUT = os.path.expanduser('~/Desktop/zane_v1/zane-v2/cad/')       # Fusion runs it: no __file__ there
DOWN, SIDE = 45.0, 20.0                                    # deg: every sensor looks down, and outwards. For craters: 45 as in zane v1, still reads the sand when the sun shortens its reach to 24 cm (flatter: blind)
AHEAD, LOW = 280.0, -38.0                                  # middle of the boards' back: ahead of the rover's middle, under the deck. Higher or further ahead it would stand in the camera's picture
HOLES, HOLE_Y = 20.5, -189.0                               # the camera mount's screws
HALF, THICK, BEND = 28.0, 4.5, 214.0                       # half width; arm; the arm bends down here, 9 mm in front of the deck
SLOPE = math.radians(21.5)
FRONT = 2.6                                                # the board lies this deep in its frame: the sensor's top is level with the frame
P = lambda x, y, z=0.0: C.Point3D.create(x / 10, y / 10, z / 10)
OPS = F.FeatureOperations


def run(_):
    app = C.Application.get()
    doc = app.importManager.importToNewDocument(app.importManager.createFusionArchiveImportOptions(OUT + 'rover_2026-12-28.f3d'))
    d = F.Design.cast(doc.products.itemByProductType('DesignProductType')); d.designType = F.DesignTypes.DirectDesignType; root = d.rootComponent
    new = lambda n: (lambda o: (setattr(o.component, 'name', n), o)[1])(root.occurrences.addNewComponent(C.Matrix3D.create())).component
    tmp = F.TemporaryBRepManager.get(); c = part = new('ToF mount')
    cyl = lambda a, b, r, r2=None: tmp.createCylinderOrCone(P(*a), r / 10, P(*b), (r if r2 is None else r2) / 10)

    def poly(plane, pts, z0, z1):
        """Closed outline (rover points) extruded from z0 to z1 along the plane's normal."""
        s = c.sketches.add(plane); q = [s.modelToSketchSpace(P(*p)) for p in pts]
        g = s.sketchCurves.sketchLines; first = last = g.addByTwoPoints(*[C.Point3D.create(k.x, k.y, 0) for k in q[:2]])
        for k in q[2:]: last = g.addByTwoPoints(last.endSketchPoint, C.Point3D.create(k.x, k.y, 0))
        g.addByTwoPoints(last.endSketchPoint, first.startSketchPoint)
        e = c.features.extrudeFeatures.createInput(s.profiles.item(0), OPS.NewBodyFeatureOperation); e.startExtent = F.OffsetStartDefinition.create(C.ValueInput.createByReal(z0 / 10))
        e.setDistanceExtent(False, C.ValueInput.createByReal((z1 - z0) / 10)); b = c.features.extrudeFeatures.add(e).bodies.item(0); s.deleteMe(); return b

    def join(a, others, op=OPS.JoinFeatureOperation):
        t = C.ObjectCollection.create(); [t.add(o) for o in others]
        i = c.features.combineFeatures.createInput(a, t); i.operation = op; c.features.combineFeatures.add(i)

    def edges(body, test):
        t = C.ObjectCollection.create()
        for e in body.edges:
            if test(*[[round(v * 10, 2) for v in q.geometry.asArray()] for q in (e.startVertex, e.endVertex)]): t.add(e)
        return t

    def soft(body, r, what, test):
        t = edges(body, test); print('fillet', what, r, 'edges', t.count)
        i = c.features.filletFeatures.createInput(); i.addConstantRadiusEdgeSet(t, C.ValueInput.createByReal(r / 10), True); c.features.filletFeatures.add(i)

    # a sensor's own axes: a outwards, b up along the board, w along its line of sight; 0 = middle of the board's back
    sd, cd, so, co = math.sin(math.radians(DOWN)), math.cos(math.radians(DOWN)), math.sin(math.radians(SIDE)), math.cos(math.radians(SIDE)); MID = 14 * co
    U = lambda s: (co, s * so, 0); V = lambda s: (s * sd * so, -sd * co, cd); N = lambda s: (s * so * cd, -co * cd, -sd)
    at = lambda s, a, b, w: tuple(o + s * a * u + b * v + w * n for o, u, v, n in zip((s * MID, -AHEAD, LOW), U(s), V(s), N(s)))

    def slab(s, a, b, w, clip=None):
        k = tmp.createBox(C.OrientedBoundingBox3D.create(P(*at(s, sum(a) / 2, sum(b) / 2, sum(w) / 2)), C.Vector3D.create(*U(s)), C.Vector3D.create(*V(s)), *((q[1] - q[0]) / 10 for q in (a, b, w))))
        if clip: tmp.booleanOperation(k, tmp.createBox(C.OrientedBoundingBox3D.create(P(s * clip / 2, -280, -30), C.Vector3D.create(1, 0, 0), C.Vector3D.create(0, 1, 0), clip / 10, 20, 20)), F.BooleanTypes.IntersectionBooleanType)
        return k
    add = lambda k: c.bRepBodies.add(k); near = lambda a, b: abs(a - b) < .06
    xy, xz, yz = c.xYConstructionPlane, c.xZConstructionPlane, c.yZConstructionPlane; up = xz.geometry.normal.y

    # ---- flange, arm, and the two frames that meet in the middle
    WIDE = HALF + 6                                         # first too wide, so that the roundings run out cleanly; both sides are cut flat afterwards
    fall, off = math.tan(SLOPE), THICK / math.cos(SLOPE); top = lambda f: -(f - BEND) * fall; knee = BEND + (5 - off) / fall          # where the arm's underside leaves the flange
    body = poly(yz, [(0, -f, z) for f, z in ((177, 0), (BEND, 0), (300, top(300)), (300, top(300) - off), (knee, -5), (177, -5))], -WIDE, WIDE)
    join(body, [add(slab(s, (-20, 26), (-8.3, 9.3), (-5, FRONT), WIDE)) for s in (1, -1)])
    cuts = [add(slab(s, (-60, 60), (-60, 60), (FRONT, 60), 60)) for s in (1, -1)]                                                    # the front: two flat faces that meet in the middle
    join(body, cuts, OPS.CutFeatureOperation)
    soft(body, 30, 'bend above', lambda a, b: all(near(k[1], -BEND) and near(k[2], 0) for k in (a, b)))
    soft(body, 24, 'bend below', lambda a, b: all(near(k[1], -knee) and near(k[2], -5) for k in (a, b)))
    level = lambda k, s: sum((k[i] - at(s, 0, 0, 0)[i]) * N(s)[i] for i in range(3)); side = lambda a, b: 1 if a[0] + b[0] > 0 else -1
    soft(body, 3, 'arm into the frames', lambda a, b: all(near(level(k, side(a, b)), -5) and near(k[2], top(-k[1]) - off) for k in (a, b)))
    soft(body, 2, 'front edge above', lambda a, b: all(near(level(k, side(a, b)), FRONT) and near(k[2], top(-k[1])) for k in (a, b)))

    box = lambda x, y, z: tmp.createBox(C.OrientedBoundingBox3D.create(P(*(sum(k) / 2 for k in (x, y, z))), C.Vector3D.create(1, 0, 0), C.Vector3D.create(0, 1, 0), *(abs(k[1] - k[0]) / 10 for k in (x, y, z))))
    cuts = [poly(xy, [(s * (HALF - 9), -176), (s * (HALF + 1), -176), (s * (HALF + 1), -186)], -6, 1) for s in (1, -1)]                # 45 deg corners: they print without support
    cuts += [poly(xz, [(s * (HALF - 4.5), 0, LOW - 12), (s * (HALF + 1), 0, LOW - 12), (s * (HALF + 1), 0, LOW - 2.5)], *sorted((-310 * up, -262 * up))) for s in (1, -1)]
    join(body, cuts + [add(box((s * HALF, s * (HALF + 20)), (-320, -160), (-80, 20))) for s in (1, -1)], OPS.CutFeatureOperation)

    cuts = []
    for s in (1, -1):
        cuts += [slab(s, (-12.8, 12.8), (-6.3, 6.3), (0, 9)), slab(s, (-7.2, 7.2), (-6.3, 6.3), (-2, 1)), slab(s, (-8, 8), (-6.3, -2.2), (-14, 1))]      # the board; 2 mm for the parts on its back; its pins and their plug
        cuts += [cyl(at(s, a, 0, 1), at(s, a, 0, -6), 1.3) for a in (-9.8, 9.8)]                                                     # M3 screws cut their own thread
        cuts += [cyl((s * HOLES, HOLE_Y, -6), (s * HOLES, HOLE_Y, 1), 1.65)]
    cuts = [add(k) for k in cuts]
    hexagon = lambda x: [(x + 5.6 / math.sqrt(3) * math.cos(math.radians(t)), HOLE_Y + 5.6 / math.sqrt(3) * math.sin(math.radians(t))) for t in range(0, 360, 60)]
    cuts += [poly(xy, hexagon(x), -6, -2.4) for x in (-HOLES, HOLES)]                                                              # M3 nuts, pressed in from below
    arrow = lambda f, w, thick: [(-w, -(f - w)), (0, -f), (w, -(f - w)), (w - thick / 2, -(f - w - thick / 2)), (0, -(f - thick)), (thick / 2 - w, -(f - w - thick / 2))]      # square ends: 45 deg slopes when it prints on its side
    cuts += [poly(xy, arrow(f, 18, 7.5), -60, 5) for f in (234, 249, 264)]                                                          # light, and a place for the cable ties
    join(body, cuts, OPS.CutFeatureOperation); body.name = 'ToF mount'

    # ---- the two boards, only for looking and for the checks
    c = new('2 x GY-VL53L0XV2 (stand-ins)'); boards = []
    for s in (1, -1):
        b = slab(s, (-7.7, 7.7), (-5.33, 5.33), (0, 1.6))
        for k in [slab(s, (-9.65, 9.65), (-2.85, 2.85), (0, 1.6)), *(cyl(at(s, a, 0, 0), at(s, a, 0, 1.6), 2.85) for a in (-9.65, 9.65)), slab(s, (-2.2, 2.2), (.6, 3), (1.6, 2.6)), slab(s, (-7.62, 7.62), (-5.5, -3), (-2.5, 0)),
                  slab(s, (-6.5, 6.5), (-2, 5), (-1.4, 0)), slab(s, (-7.62, 7.62), (-5.5, -3), (-17, -2.5))]: tmp.booleanOperation(b, k, F.BooleanTypes.UnionBooleanType)      # with parts, pins and plug behind
        for a in (-9.65, 9.65): tmp.booleanOperation(b, cyl(at(s, a, 0, -1), at(s, a, 0, 2), 1.55), F.BooleanTypes.DifferenceBooleanType)
        boards.append(c.bRepBodies.add(b)); boards[-1].name = 'board ' + ('left' if s > 0 else 'right')

    q = body.boundingBox; print('solid', body.isSolid, 'pieces', body.lumps.count, 'cm3 %.1f' % body.volume, 'box', [round(v * 10, 1) for k in (q.minPoint, q.maxPoint) for v in (k.x, k.y, k.z)])
    camera = [b for o in root.allOccurrences if 'amera' in o.component.name for b in o.bRepBodies]
    def touch(a, b, what):
        k = tmp.copy(a); tmp.booleanOperation(k, tmp.copy(b), F.BooleanTypes.IntersectionBooleanType)
        if k.volume > 1e-4: print('TOUCH', what, '%.1f mm3' % (k.volume * 1000))
    for b in boards + camera: touch(body, b, 'mount / ' + b.name)
    for s in (1, -1):                                       # a sensor's light: 35 deg wide (ST's room to keep free), 30 cm long
        cone = cyl(at(s, 0, 1.8, 2.61), at(s, 0, 1.8, 300), 2.2, 2.2 + 297.4 * math.tan(math.radians(17.5)))
        for b in [body] + camera + boards[(1 - s) // 2 ^ 1:][:1]: touch(cone, b, 'light / ' + b.name)
    e = at(1, 0, 1.8, 2.6); print('sensors %.0f mm above the ground, %.0f mm ahead of the middle, +-%.0f mm; line of sight meets flat sand after %.0f mm; lowest point %.0f mm above the ground' % (187 + e[2], -e[1], e[0], (187 + e[2]) / sd, 187 + q.minPoint.z * 10))
    m = C.Matrix3D.create(); m.setToRotation(-math.pi / 2, C.Vector3D.create(0, 1, 0), P(0, 0, 0)); k = tmp.copy(body); tmp.transform(k, m)                       # as it prints: on its side
    o = new('print'); x = d.exportManager; z = x.createSTLExportOptions(o.bRepBodies.add(k), OUT + 'tof_mount.stl'); z.meshRefinement = F.MeshRefinementSettings.MeshRefinementHigh; x.execute(z)
    [w.deleteMe() for w in list(root.occurrences) if w.component == o]
    x.execute(x.createSTEPExportOptions(OUT + 'tof_mount.step', part)); app.activeViewport.fit()
