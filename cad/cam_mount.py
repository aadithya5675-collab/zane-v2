"""Fusion script: the rover of 28 December 2026 with a one-piece camera mount on the middle of the deck's front edge (operator 2026-12-28).
Run through cad/tools/fscript.py. Makes a new document each time, saves nothing in the Fusion cloud, writes the files in OUT.
Rover axes (mm): x left, -y forward, z up, 0 = middle of the deck, underside; ground at z -187. Tray axes: x as the rover, y up, z = where the camera looks."""
import json, math, os
import adsk.core as C, adsk.fusion as F
OUT = os.path.expanduser('~/Desktop/zane_v1/zane-v2/cad/')       # Fusion runs it: no __file__ there
TILT = 10.0                                                # deg nose down
LENS = (0.0, -222.5, 38.0)                                 # middle of the lens: 22.5 cm above the ground, low for the lidar (operator 2026-12-28)
LENS_T = (1.0, -1.8, 11.0)                                 # the same point in the tray's axes
P = lambda x, y, z=0.0: C.Point3D.create(x / 10, y / 10, z / 10)
OPS = F.FeatureOperations


def run(_):
    app = C.Application.get()
    app.documents.add(C.DocumentTypes.FusionDesignDocumentType)
    d = F.Design.cast(app.activeProduct); d.designType = F.DesignTypes.DirectDesignType
    root = d.rootComponent; d.fusionUnitsManager.distanceDisplayUnits = F.DistanceUnits.MillimeterDistanceUnits
    new = lambda n: (lambda o: (setattr(o.component, 'name', n), o)[1])(root.occurrences.addNewComponent(C.Matrix3D.create()))
    rover = new('Rover 2026-12-28 (operator STL)').component
    rover.meshBodies.add(OUT + 'rover_2026-12-28.stl', F.MeshUnits.MillimeterMeshUnit)
    comp = new('Camera mount (one piece)').component

    def poly(plane, pts, z0, z1, name=''):
        """Closed outline extruded from z0 to z1 along the plane's normal (one body)."""
        s = comp.sketches.add(plane); s.isComputeDeferred = True;
        q = [s.modelToSketchSpace(p) for p in pts]
        q = q[:-1] if q[0].distanceTo(q[-1]) < 1e-4 else q
        g = s.sketchCurves.sketchLines; first = last = g.addByTwoPoints(*[C.Point3D.create(k.x, k.y, 0) for k in q[:2]])
        for k in q[2:]: last = g.addByTwoPoints(last.endSketchPoint, C.Point3D.create(k.x, k.y, 0))
        g.addByTwoPoints(last.endSketchPoint, first.startSketchPoint)
        s.isComputeDeferred = False
        e = comp.features.extrudeFeatures.createInput(max(s.profiles, key=lambda p: p.areaProperties().area), OPS.NewBodyFeatureOperation)
        e.startExtent = F.OffsetStartDefinition.create(C.ValueInput.createByReal(z0 / 10))
        e.setDistanceExtent(False, C.ValueInput.createByReal((z1 - z0) / 10))
        b = comp.features.extrudeFeatures.add(e).bodies.item(0); s.deleteMe(); return b

    def join(a, others, op=OPS.JoinFeatureOperation):
        t = C.ObjectCollection.create(); [t.add(o) for o in others]
        i = comp.features.combineFeatures.createInput(a, t); i.operation = op; comp.features.combineFeatures.add(i)

    tmp = F.TemporaryBRepManager.get()
    cyl = lambda x, y, z0, z1, r: comp.bRepBodies.add(tmp.createCylinderOrCone(P(x, y, z0), r / 10, P(x, y, z1), r / 10))

    # the tray, in its own axes, then turned into place
    L = json.load(open(OUT + 'tray_layers.json')); xy = comp.xYConstructionPlane
    outline = lambda q: [P(x, y) for x, y in q['loop']]
    tray = poly(xy, outline(L[0]), -9.75, 1.0)             # its floor, 6 mm thicker: this goes into the plate
    join(tray, [poly(xy, outline(q), q['z0'], q['z1']) for q in L[1:]])
    way = comp.xZConstructionPlane.geometry.normal.y                                            # pattern on the top and the sides of the case
    marks = [poly(comp.xZConstructionPlane, [P(-6, 0, z), P(1, 0, z + 5), P(8, 0, z), P(8, 0, z + 2.2), P(1, 0, z + 7.2), P(-6, 0, z + 2.2)], *sorted((16.4 * way, 18 * way))) for z in (-9, -4.5, 0)]
    marks += [poly(comp.yZConstructionPlane, [P(0, -5, z), P(0, 1, z + 4), P(0, 7, z), P(0, 7, z + 2), P(0, 1, z + 6), P(0, -5, z + 2)], *x) for z in (-9, -5) for x in ((16.9, 18.5), (-16.5, -14.9))]
    join(tray, marks, OPS.CutFeatureOperation)
    a = math.radians(TILT); X, Y, Z = (1, 0, 0), (0, -math.sin(a), math.cos(a)), (0, -math.cos(a), -math.sin(a))
    o = [LENS[i] - sum(LENS_T[k] * v[i] for k, v in enumerate((X, Y, Z))) for i in range(3)]
    m = C.Matrix3D.create(); m.setWithCoordinateSystem(P(*o), *(C.Vector3D.create(*v) for v in (X, Y, Z)))
    c = C.ObjectCollection.create(); c.add(tray); comp.features.moveFeatures.add(comp.features.moveFeatures.createInput(c, m))

    # Printed standing on its foot, PETG, no supports (operator 2026-12-28: simple, fillets where needed, no lip: the two holes place it).
    xz, yz, up = comp.xZConstructionPlane, comp.yZConstructionPlane, comp.xZConstructionPlane.geometry.normal.y
    front = lambda pts, y0, y1: poly(xz, [P(x, 0, z) for x, z in pts], *sorted((y0 * up, y1 * up)))
    side = lambda pts, x0, x1: poly(yz, [P(0, y, z) for y, z in pts], x0, x1)
    both = lambda half: half + [(-x, z) for x, z in half[::-1]]
    at = lambda y, z: tuple(o[i] + y * Y[i] + z * Z[i] for i in (1, 2))            # tray (y, z) -> rover (y, z)
    flare = [(25.5 - 8.8 * math.sin(math.radians(t)), 18.8 - 8.8 * math.cos(math.radians(t))) for t in range(0, 91, 10)]
    body = front(both([(25.5, 5), *flare, (16.7, 47)]), -205, -199)                # upright, runs out into the foot in a curve
    foot = poly(xy, [P(x, y) for x, y in both([(25.5, -205), (25.5, -180)])], 5, 10)
    ribs = [side([(-200, 9), (-180, 9), (-180, 12), (-199, 45), (-200, 45)], x, x + 4) for x in (9.5, -13.5)]
    def slope(reach, x0, x1):                                                        # 45 deg under the tray, so that nothing hangs in the air
        y, z = at(-15.2, reach); return side([(y, z), at(-12, reach), at(-12, -5), (-204, at(-12, -5)[1]), (-204, z - (-204 - y))], x0, x1)
    join(body, [foot, *ribs, slope(1.0, -16.5, 16.5), slope(8.0, 11.3, 16.2), slope(8.0, -16.2, -11.3), tray])
    cuts = [front(both([(8, 12.6), (9, 13.6), (9, 15.6), (8, 16.6)]), -230, -198)]                      # the cable's way to the Pi
    cuts += [cyl(x, -189, 0, 20, 1.65) for x in (-20.5, 20.5)]                                  # M3 screws
    cuts += [front([(-7, z), (0, z + 5), (7, z), (7, z + 2.6), (0, z + 7.6), (-7, z + 2.6)], -199.8, -198.5) for z in (19.5, 26, 32.5)]     # pattern, 0.8 mm deep
    edge = lambda z: -180 - 19 * (z - 12) / 33; high = lambda q: 12 + 33 * (17.5 - q) / 19
    cuts += [side([(edge(15) - q, 15), (-197.5, high(q)), (-197.5, high(q + 2)), (edge(15) - q - 2, 15)], *x) for q in (3.5, 7.5) for x in ((12.7, 14), (-14, -12.7))]
    join(body, cuts, OPS.CutFeatureOperation)
    def soft(r, what, test):
        t = C.ObjectCollection.create(); [t.add(e) for e in body.edges if test(*[[round(v * 10, 2) for v in q.geometry.asArray()] for q in (e.startVertex, e.endVertex)])] if body.edges.count else None
        try:
            i = comp.features.filletFeatures.createInput(); i.addConstantRadiusEdgeSet(t, C.ValueInput.createByReal(r / 10), False); comp.features.filletFeatures.add(i); print('fillet', what, r, 'edges', t.count)
        except Exception as e: print('NO fillet', what, t.count, str(e)[:120])
    soft(5, 'foot corners', lambda a, b: abs(a[2] - b[2]) == 5 and a[:2] == b[:2] and abs(a[1] + 180) < .1 and abs(abs(a[0]) - 25.5) < .1)
    soft(2.5, 'ribs and upright on the foot', lambda a, b: a != b and a[2] == b[2] == 10 and max(a[1], b[1]) <= -180 and min(a[1], b[1]) >= -199.01 and (abs(a[0]) < 25.4 or abs(b[0]) < 25.4) and not (a[1] == b[1] == -180) and max(abs(a[0]), abs(b[0])) > 8 and (a[0] == b[0] or a[1] == b[1] == -199))
    body.name = 'camera mount'
    print('solid', body.isSolid, 'pieces', body.lumps.count, 'bodies', comp.bRepBodies.count, 'cm3 %.1f' % body.volume)
    b = body.boundingBox; print('box mm', [round(v * 10, 1) for q in (b.minPoint, b.maxPoint) for v in (q.x, q.y, q.z)])
    e = d.exportManager
    s = e.createSTLExportOptions(body, OUT + 'cam_mount.stl'); s.meshRefinement = F.MeshRefinementSettings.MeshRefinementHigh; e.execute(s)
    e.execute(e.createSTEPExportOptions(OUT + 'cam_mount.step', comp))
    e.execute(e.createFusionArchiveExportOptions(OUT + 'rover_2026-12-28.f3d', root))
    json.dump(dict(tilt=TILT, tray=[X, Y, Z, o]), open(OUT + 'cam_mount.json', 'w'))
    app.activeViewport.fit()
