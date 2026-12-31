"""Fusion script: a TF-Luna swept left and right by an SG90 servo, below the camera, on the camera mount's two M3 holes, in place of the old ToF mount (operator 2026-12-31).
Run through cad/tools/fscript.py; opens the rover of 28 December in a new document, saves nothing in the Fusion cloud, writes the files in OUT. Three parts, no supports: the bracket prints on its right
side, the others flat. Strong and simple (operator, 31 December evening): only M3 screws and six M3 x 3 brass inserts, pressed in from the side away from the screw's head, 2 in the bracket for the camera mount's
screws (M3 x 16), 2 there for the clamp over the servo's ears, whose own holes are too small (M3 x 12), 2 in the head for the sensor (M3 x 10); the XIAO is held by a cable tie. It stays 7 cm under the
lidar's beam (27 to 28 cm above the ground). Rover axes (mm): x left, -y forward, z up, 0 = middle of the deck, underside; ground z -187.
SG90 (clones differ by up to 1 mm): case 22.8 x 12.4 x 22.7, ears 32.2 long and 2.5 thick with their underside 15.9 up, holes 28 apart, shaft 5.9 from the case's end, top of the fitted horn 31.5 up.
XIAO ESP32-C3 without header pins, 21 x 17.8 mm, its USB socket about 1.5 longer: flat under the deck behind the bracket's wall (operator's sketch), so it stands still while the TF-Luna swings; upside
down, the solder pads to the ground, USB to the back, to the deck's round hole. The TF-Luna's wires come through the window in the wall; a cable tie at the slot beside it takes the pull."""
import math, os
import adsk.core as C, adsk.fusion as F
OUT = 'C:/Users/Aadithya/Desktop/zane_v1/zane-v2/cad/'
SCRATCH = 'C:/Users/Aadithya/AppData/Local/Temp/claude/s/658785240410/scratchpad/sg90/'      # the parts in place, for the picture; left out when the folder is gone
DOWN, SIDE = 20.0, 32.0                                    # deg: line of sight, and how far it turns to each side
AXIS, FOOT = 231.5, -47.0                                  # the servo's shaft, ahead of the rover's middle; underside of the servo
HALF, EDGE = 31.0, 206.0                                   # half width of the bracket; its wall stands just before the deck's front edge (205)
RIB = 3.5                                                  # thickness of the rib plates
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
    ear = FOOT + 15.9; low = ear - 6; end = AXIS + 11; WALL = EDGE - 6
    q = [(177, 0), (EDGE, 0), (EDGE, ear + 7), (EDGE + 7, ear), (end, ear), (end, low), (EDGE - 2, low), (WALL, low + 4), (WALL, -14), (WALL - 8, -6), (177, -6)]
    sk = c.sketches.add(c.yZConstructionPlane); g = sk.sketchCurves.sketchLines; k = [sk.modelToSketchSpace(P(0, -f, z)) for f, z in q]; k = [C.Point3D.create(p.x, p.y, 0) for p in k]
    first = last = g.addByTwoPoints(k[0], k[1])
    for p in k[2:]: last = g.addByTwoPoints(last.endSketchPoint, p)
    g.addByTwoPoints(last.endSketchPoint, first.startSketchPoint)
    e = c.features.extrudeFeatures.createInput(sk.profiles.item(0), OPS.NewBodyFeatureOperation); e.setSymmetricExtent(C.ValueInput.createByReal(HALF / 5), True)
    f = c.features.extrudeFeatures.add(e).bodies.item(0); body = tmp.copy(f); f.deleteMe(); sk.deleteMe()
    mid = 5.5                                                  # the case's middle, left of the shaft
    cut(body, box((mid - 11.75, mid + 11.75), (AXIS - 6.45, AXIS + 6.45), (low - 1, ear + 1)))                          # the case, 0.7 mm longer and 0.5 wider than it
    for q in ([(EDGE - 1, -6), (EDGE - 1, ear - 1), (end, ear - 1), (end, ear + 5)], [(178, -5), (WALL + 1, -5), (WALL + 1, low + 3)]):      # rib plates at the side that lies on the printer's bed
        sk = c.sketches.add(c.yZConstructionPlane); g = sk.sketchCurves.sketchLines; k = [sk.modelToSketchSpace(P(0, -f, z)) for f, z in q]; k = [C.Point3D.create(p.x, p.y, 0) for p in k]
        first = last = g.addByTwoPoints(k[0], k[1])
        for p in k[2:]: last = g.addByTwoPoints(last.endSketchPoint, p)
        g.addByTwoPoints(last.endSketchPoint, first.startSketchPoint)
        e = c.features.extrudeFeatures.createInput(sk.profiles.item(0), OPS.NewBodyFeatureOperation); e.setSymmetricExtent(C.ValueInput.createByReal(HALF / 5), True)
        f = c.features.extrudeFeatures.add(e).bodies.item(0); w = tmp.copy(f); f.deleteMe(); sk.deleteMe(); both(w, box((-HALF, RIB - HALF), (170, 250), (-60, 5))); add(body, w)
    for i in (1, -1):
        seat(body, (mid + i * 20.5, -AXIS, low), (0, 0, 1), 7); seat(body, (i * HOLES, HOLE_Y, -6), (0, 0, 1), 7)
    UF, face = 169.0, -8.0; back = face - 1.2                                              # XIAO: its USB end, its side with the parts, its side with the pads
    tongue = box((-13, 13), (UF - 1.3, 178), (-6, 0))
    for i in (1, -1):                                                                      # it widens under 45 deg to the bracket's width: no supports
        w = tmp.createBox(C.OrientedBoundingBox3D.create(P(i * 13, -177, -3), V(1, 1, 0), V(-1, 1, 0), 1.8 * math.sqrt(2) * .74, 1.8 * math.sqrt(2) * .74, .6)); both(w, box((-HALF, HALF), (UF - 1.3, 178), (-6, 0))); add(tongue, w)
    add(tongue, box((-13, 13), (UF - 1.3, WALL - 6), (back - .8, -5)))
    w = tmp.createBox(C.OrientedBoundingBox3D.create(P(-13, -(UF - 1.3 + WALL - 6) / 2, -6), V(1, 0, 1), V(0, 1, 0), .4 * math.sqrt(2), (WALL - 4.7 - UF) / 10, .4 * math.sqrt(2))); both(w, box((-18, 0), (UF - 1.3, WALL - 6), (back - .8, -5))); add(tongue, w)
    cut(tongue, box((-9.1, 9.1), (UF - .2, UF + 21.2), (back - 2, -4.2)))                  # room for the board and its parts
    for i in (1, -1):
        for f_ in ((UF - .3, UF + 1.8), (UF + 20, UF + 21.3)): add(tongue, box(sorted((i * 5.7, i * 9.2)), f_, (face, -4)))        # rests at its corners
    cut(tongue, box((-5.7, 5.7), (UF - 2, UF), (back - 2, -4.2)))                                             # socket
    cut(body, box((-9.1, 9.1), (176, UF + 21.2), (-7, -4.2))); add(body, tongue); tie = UF + 12.5, UF + 16.1
    for i in (1, -1): cut(body, box(sorted((i * 9, i * 10.9)), tie, (-20, 1)))             # cable tie round the board and the tongue, between the fifth and the sixth pin
    cut(body, box((-10.9, 10.9), tie, (-1.6, 1)))                                          # and its groove under the deck
    cut(body, box((-6, 6), (EDGE - 16, EDGE + 1), (-22.5, -12.5))); cut(body, box((9.5, 11.5), (EDGE - 16, EDGE + 1), (-20, -15)))      # window for the TF-Luna's wires, slot for the cable tie round the web beside it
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
    xiao = box((-8.9, 8.9), (UF, UF + 21), (back, face)); add(xiao, box((-4.5, 4.5), (UF - 1.5, UF + 6), (face, face + 3.2))); add(xiao, box((-6, 6), (UF + 7, UF + 18.5), (face, face + 2.4)))
    plug = box((-6.5, 6.5), (UF - 38, UF - 1.6), (face - 2.4, face + 5.6)); xiao, plug = s.bRepBodies.add(xiao), s.bRepBodies.add(plug); xiao.name, plug.name = 'XIAO', 'USB plug'
    luna, servo = s.bRepBodies.add(luna), s.bRepBodies.add(servo); luna.name, servo.name = 'TF-Luna', 'SG90'
    for k in (body, head, clamp): print(k.name, 'solid', k.isSolid, 'pieces', k.lumps.count, 'cm3 %.1f' % k.volume)

    # ---- does it fit, turned to every side; what the camera and the beam see
    def common(a, k): x = tmp.copy(a); both(x, tmp.copy(k)); return x.volume * 1000
    def turned(k, a): x = tmp.copy(k); r = C.Matrix3D.create(); r.setToRotation(math.radians(a), V(0, 0, 1), P(0, -AXIS, 0)); tmp.transform(x, r); return x
    say = lambda what, v: print('ok   ' if v < .1 else 'TOUCH', what, '%.1f mm3' % v)
    for k in others: say('bracket / ' + k.name, common(body, k)); say('servo / ' + k.name, common(servo, k))
    say('servo / bracket', common(servo, body)); say('clamp / bracket', common(clamp, body)); say('clamp / servo', common(clamp, servo)); say('clamp / camera mount', common(clamp, others[0])); say('servo / head', common(servo, head)); say('TF-Luna / head', common(luna, head))
    for l in others + [body, clamp, servo]: say('XIAO / ' + l.name, common(xiao, l)); say('USB plug / ' + l.name, common(plug, l))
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
    stl(body, OUT + 'luna_servo_bracket.stl', (0, 1, 0), -90); stl(head, OUT + 'luna_servo_head.stl'); stl(clamp, OUT + 'luna_servo_clamp.stl', (0, 1, 0), 180)       # as they print
    for n, k in zip(('bracket', 'head', 'luna', 'servo', 'beam', 'clamp', 'xiao', 'plug'), (body, head, luna, servo, beam, clamp, xiao, plug)) if os.path.isdir(SCRATCH) else (): stl(k, SCRATCH + n + '.stl')
    for i, k in enumerate(others) if os.path.isdir(SCRATCH) else (): stl(k, SCRATCH + f'rover{i}.stl')
    for n, k in (('luna_servo_bracket', c), ('luna_servo_head', h), ('luna_servo_clamp', cl)): ex.execute(ex.createSTEPExportOptions(OUT + n + '.step', k))
