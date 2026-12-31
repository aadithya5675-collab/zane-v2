"""Fusion script: a TF-Luna swept left and right by an SG90 servo, below the camera, on the camera mount's two M3 holes, in place of the old ToF mount (operator 2026-12-31).
Run through cad/tools/fscript.py; opens the rover of 28 December in a new document, saves nothing in the Fusion cloud, writes the files in OUT. Three parts, no supports:
the bracket prints on its side, the head and the clamp on their flat sides. Six M3 x 3 brass inserts, pressed in from the side away from the screw's head, so that the screw pulls them
into the plastic: 2 in the bracket for the camera mount's screws (M3 x 16), 2 there for the servo's clamp (M3 x 10), 2 in the head for the sensor (M3 x 10, washer). It stays
7 cm under the lidar's beam (27 to 28 cm above the ground). Rover axes (mm): x left, -y forward, z up, 0 = middle of the deck, underside; ground z -187.
SG90 (clones differ by up to 1 mm): case 22.8 x 12.4 x 22.7, ears 32.2 long and 2.5 thick with their underside 15.9 up, holes 28 apart, shaft 5.9 from the case's end, top of the fitted horn 31.5 up."""
import math, os
import adsk.core as C, adsk.fusion as F
OUT = 'C:/Users/Aadithya/Desktop/zane_v1/zane-v2/cad/'
SCRATCH = 'C:/Users/Aadithya/AppData/Local/Temp/claude/s/658785240410/scratchpad/sg90/'      # the parts in place, for the picture; left out when the folder is gone
DOWN, SIDE = 20.0, 32.0                                    # deg: line of sight, and how far it turns to each side
AXIS, FOOT = 231.5, -47.0                                  # the servo's shaft, ahead of the rover's middle; underside of the servo
HALF, EDGE = 31.0, 206.0                                   # half width of the bracket; its wall stands just before the deck's front edge (205)
HOLES, HOLE_Y = 20.5, -189.0                               # the camera mount's screws
INS = 2.05                                                 # radius of the holes for the M3 x 3 brass inserts (operator: 4.1 mm), as in lift_mount.py
P = lambda x, y, z=0.0: C.Point3D.create(x / 10, y / 10, z / 10)
V = C.Vector3D.create
OPS, B = F.FeatureOperations, F.BooleanTypes


def run(_):
    app = C.Application.get()
    doc = app.importManager.importToNewDocument(app.importManager.createFusionArchiveImportOptions(OUT + 'rover_2026-12-28.f3d'))
    d = F.Design.cast(doc.products.itemByProductType('DesignProductType')); d.designType = F.DesignTypes.DirectDesignType; root = d.rootComponent
    others = [b for o in root.allOccurrences for b in o.bRepBodies]; print('fitted parts:', [b.name for b in others], 'meshes:', [m.name for o in root.allOccurrences for m in o.component.meshBodies])
    new = lambda n: (lambda o: (setattr(o.component, 'name', n), o)[1])(root.occurrences.addNewComponent(C.Matrix3D.create())).component
    c, h, cl, s = new('TF-Luna bracket'), new('TF-Luna head'), new('servo clamp'), new('stand-ins'); tmp = F.TemporaryBRepManager.get()
    add, cut, both = [lambda x, y, k=k: tmp.booleanOperation(x, y, k) for k in (B.UnionBooleanType, B.DifferenceBooleanType, B.IntersectionBooleanType)]
    cyl = lambda p, q, r, r2=None: tmp.createCylinderOrCone(P(*p), r / 10, P(*q), (r if r2 is None else r2) / 10)
    go = lambda o, *q: tuple(o[i] + sum(k * v[i] for k, v in q) for i in range(3))

    def box(x, a, u, o=(0, 0, 0), b=(0, -1, 0), m=(0, 0, 1)):  # x left, a along b, u along m, from o
        return tmp.createBox(C.OrientedBoundingBox3D.create(P(*go(o, (sum(x) / 2, (1, 0, 0)), (sum(a) / 2, b), (sum(u) / 2, m))), V(1, 0, 0), V(*b), *((k[1] - k[0]) / 10 for k in (x, a, u))))

    def seat(k, p, v, through):                                 # insert: guiding edge, 3.5 mm seat, then the screw's hole. p on the face it is pressed in from, v into the plastic
        q = lambda n: tuple(a + b * n for a, b in zip(p, v))
        cut(k, cyl(q(.6), q(-.01), INS, INS + .4)); cut(k, cyl(q(3.5), q(-.5), INS)); cut(k, cyl(q(through), q(3), 1.7))

    # ---- bracket: one outline seen from the side, drawn out over its width
    ear = FOOT + 15.9; low = ear - 5; end = AXIS + 11
    q = [(177, 0), (EDGE, 0), (EDGE, ear + 7), (EDGE + 7, ear), (end, ear), (end, low), (EDGE - 1, low), (EDGE - 5, low + 4), (EDGE - 5, -11), (EDGE - 10, -6), (177, -6)]
    sk = c.sketches.add(c.yZConstructionPlane); g = sk.sketchCurves.sketchLines; k = [sk.modelToSketchSpace(P(0, -f, z)) for f, z in q]; k = [C.Point3D.create(p.x, p.y, 0) for p in k]
    first = last = g.addByTwoPoints(k[0], k[1])
    for p in k[2:]: last = g.addByTwoPoints(last.endSketchPoint, p)
    g.addByTwoPoints(last.endSketchPoint, first.startSketchPoint)
    e = c.features.extrudeFeatures.createInput(sk.profiles.item(0), OPS.NewBodyFeatureOperation); e.setSymmetricExtent(C.ValueInput.createByReal(HALF / 5), True)
    f = c.features.extrudeFeatures.add(e).bodies.item(0); body = tmp.copy(f); f.deleteMe(); sk.deleteMe()
    mid = 5.5                                                  # the case's middle, left of the shaft
    cut(body, box((mid - 11.75, mid + 11.75), (AXIS - 6.45, AXIS + 6.45), (low - 1, ear + 1)))                          # the case, 0.7 mm longer and 0.5 wider than it
    for i in (1, -1):
        seat(body, (mid + i * 20.5, -AXIS, low), (0, 0, 1), 6); seat(body, (i * HOLES, HOLE_Y, -6), (0, 0, 1), 7)
        for x in (17.5, 24.5): cut(body, box(sorted((i * x, i * (x + 3))), (EDGE - 7, EDGE + 1), (-17.5, -12.5)))              # cable ties for the wires
    body = c.bRepBodies.add(body); body.name = 'bracket'

    # ---- clamp over the servo's ears: a frame round its case, its feet 0.2 mm shorter than the ears are thick
    clamp = box((mid - 24.5, mid + 24.5), (AXIS - 8.7, AXIS + 8.7), (ear + 2.5, ear + 5.5))
    for i in (1, -1): add(clamp, box(sorted((mid + i * 16.8, mid + i * 24.5)), (AXIS - 8.7, AXIS + 8.7), (ear + .2, ear + 2.5)))
    cut(clamp, box((mid - 11.8, mid + 11.8), (AXIS - 6.5, AXIS + 6.5), (ear, ear + 7)))
    for i in (1, -1): cut(clamp, cyl((mid + i * 20.5, -AXIS, ear - 1), (mid + i * 20.5, -AXIS, ear + 7), 1.7))
    clamp = cl.bRepBodies.add(clamp); clamp.name = 'clamp'

    # ---- head: a plate on the horn, a wedge, two posts in front of the sensor's ears
    t = math.radians(DOWN); b, m = (0, -math.cos(t), -math.sin(t)), (0, -math.sin(t), math.cos(t)); base = FOOT + 29.5; X = (1, 0, 0)
    E = (0, -AXIS + 5.5, base + 4.5 + 13.5 * math.sin(t))                                                               # lower edge of the sensor's back
    head = box((-23.4, 23.4), (AXIS - 8.5, AXIS + 9.5), (base, base + 4.5)); above = box((-40, 40), (AXIS - 40, AXIS + 40), (base, base + 60))
    w = box((-23.4, 23.4), (0, 12), (-14, 0), E, b, m); both(w, above); add(head, w)
    for i in (1, -1):
        for x, a in (((13.6, 23.4), (2, 9)), ((21, 23.4), (0, 2.1))): w = box(sorted((i * x[0], i * x[1])), a, (-14, 16.5), E, b, m); both(w, above); add(head, w)      # and a rim as high as the ear: the washer lies flat on both
        seat(head, go(E, (i * 19.3, X), (9, b), (12.25, m)), tuple(-k for k in b), 8)                                # beside the ear, its own hole is too small for M3
    cut(head, cyl((0, -AXIS, base - 1), (0, -AXIS, base + 30), 3.2))                                                    # screwdriver to the horn's screw, before the sensor is in
    cut(head, cyl((0, -AXIS, base - 1), (0, -AXIS, base + 2), 3.9)); cut(head, box((-17, 17), (AXIS - 3, AXIS + 3), (base - 1, base + 2)))      # the straight two-armed horn
    head = h.bRepBodies.add(head); head.name = 'head'

    # ---- stand-ins
    luna = box((-13.25, 13.25), (0, 12), (0, 21.25), E, b, m)
    for i in (1, -1): add(luna, cyl(go(E, (i * 5.25, X), (11, b), (12.25, m)), go(E, (i * 5.25, X), (13.5, b), (12.25, m)), 5.25)); add(luna, box(sorted((i * 13, i * 17.5)), (0, 2), (8.5, 16), E, b, m))
    servo = box((mid - 11.4, mid + 11.4), (AXIS - 6.2, AXIS + 6.2), (FOOT, FOOT + 22.7)); add(servo, box((mid - 16.1, mid + 16.1), (AXIS - 6.2, AXIS + 6.2), (ear, ear + 2.5)))
    add(servo, cyl((0, -AXIS, FOOT + 22), (0, -AXIS, FOOT + 26.7), 5.9)); add(servo, cyl((0, -AXIS, FOOT + 26), (0, -AXIS, FOOT + 29.4), 3.5))
    luna, servo = s.bRepBodies.add(luna), s.bRepBodies.add(servo); luna.name, servo.name = 'TF-Luna', 'SG90'
    for k in (body, head, clamp): print(k.name, 'solid', k.isSolid, 'pieces', k.lumps.count, 'cm3 %.1f' % k.volume)

    # ---- does it fit, turned to every side; what the camera and the beam see
    def common(a, k): x = tmp.copy(a); both(x, tmp.copy(k)); return x.volume * 1000
    def turned(k, a): x = tmp.copy(k); r = C.Matrix3D.create(); r.setToRotation(math.radians(a), V(0, 0, 1), P(0, -AXIS, 0)); tmp.transform(x, r); return x
    say = lambda what, v: print('ok   ' if v < .1 else 'TOUCH', what, '%.1f mm3' % v)
    for k in others: say('bracket / ' + k.name, common(body, k)); say('servo / ' + k.name, common(servo, k))
    say('servo / bracket', common(servo, body)); say('clamp / bracket', common(clamp, body)); say('clamp / servo', common(clamp, servo)); say('clamp / camera mount', common(clamp, others[0])); say('servo / head', common(servo, head)); say('TF-Luna / head', common(luna, head))
    lens = go(E, (13.5, b), (12.25, m)); wires = box((-13, 13), (-9, -.05), (0, 21), E, b, m); beam = cyl(go(lens, (.1, b)), go(lens, (420, b)), 10.5, 10.5 + 420 * math.tan(math.radians(2)))
    for n, k in (('head', head), ('TF-Luna', luna), ('room for the wires', wires), ('beam', beam)):
        for l in others + [body, clamp]:
            v = {a: common(turned(k, a), l) for a in range(-90, 91, 6)}; bad = [a for a in v if v[a] > .1]; say(f'{n} / {l.name}, turned -36 to 36', max(v[a] for a in v if abs(a) <= 36))
            if bad: print('      touches at', bad)
    say('beam / head', common(beam, head)); eye, ca, cm = (0, -222.5, 38), (0, -math.cos(math.radians(9.6)), -math.sin(math.radians(9.6))), (0, -math.sin(math.radians(9.6)), math.cos(math.radians(9.6)))
    dot = lambda p, q: sum((p[i] - eye[i]) * q[i] for i in range(3)); worst = 99
    for a in range(-36, 37, 6):
        for k in (head, luna):
            for v in turned(k, a).vertices:
                p = [z * 10 for z in v.geometry.asArray()]
                if dot(p, ca) > 0: worst = min(worst, math.degrees(math.atan2(-dot(p, cm), dot(p, ca))))
    print('highest point %.0f mm above the ground, the lidar looks at 270 to 280' % (187 + max(k.boundingBox.maxPoint.z for k in (body, head, luna, clamp)) * 10)); print('camera: highest corner %.1f deg below its axis, the picture ends at 33.5' % worst)
    print('lens %.0f mm above the ground, %.0f ahead of the middle, meets flat sand %.0f mm ahead of it; servo %.0f mm above the ground' % (187 + lens[2], -lens[1], (187 + lens[2]) / math.tan(t), 187 + FOOT))
    ex = d.exportManager

    def stl(k, name, axis=None, turn=0.0):
        x = tmp.copy(k)
        if axis: r = C.Matrix3D.create(); r.setToRotation(math.radians(turn), V(*axis), P(0, 0, 0)); tmp.transform(x, r)
        o = root.occurrences.addNewComponent(C.Matrix3D.create()); z = ex.createSTLExportOptions(o.component.bRepBodies.add(x), name); z.meshRefinement = F.MeshRefinementSettings.MeshRefinementHigh; ex.execute(z); o.deleteMe()
    stl(body, OUT + 'luna_servo_bracket.stl', (0, 1, 0), 90); stl(head, OUT + 'luna_servo_head.stl'); stl(clamp, OUT + 'luna_servo_clamp.stl', (0, 1, 0), 180)       # as they print
    for n, k in zip(('bracket', 'head', 'luna', 'servo', 'beam', 'clamp'), (body, head, luna, servo, beam, clamp)) if os.path.isdir(SCRATCH) else (): stl(k, SCRATCH + n + '.stl')
    for i, k in enumerate(others) if os.path.isdir(SCRATCH) else (): stl(k, SCRATCH + f'rover{i}.stl')
    for n, k in (('luna_servo_bracket', c), ('luna_servo_head', h), ('luna_servo_clamp', cl)): ex.execute(ex.createSTEPExportOptions(OUT + n + '.step', k))
