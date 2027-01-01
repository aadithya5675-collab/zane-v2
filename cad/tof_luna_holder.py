"""Fusion script: open holder for one TF-Luna, glued on top of the printed ToF mount's arm (operator 2026-12-29: simple, no body round it, back open for the soldered wires).
Run through cad/tools/fscript.py; opens the rover of 28 December in a new document, saves nothing in the Fusion cloud, writes the files in OUT. PLA, prints on its foot as the STL lies, no supports.
Rover axes (mm) as in tof_mount.py: x left, -y forward, z up, 0 = middle of the deck, underside; ground z -187. The foot is as wide as the arm (sides flush) and its point fills the inside of the arm's front arrow: so it sits straight.
TF-Luna, from Benewake's drawing: 26.5 (35 with the ears) x 21.25 x 13.5 deep, ears 2 mm thick at its open back, holes 2.2 mm, 30.5 apart, 12.25 above the edge with the socket (that edge stands on the foot)."""
import math, os
import adsk.core as C, adsk.fusion as F
OUT = os.path.expanduser('~/Desktop/zane_v1/zane-v2/cad/')       # Fusion runs it: no __file__ there
SCRATCH = os.path.expanduser('~/Desktop/luna/')      # the parts in place, for the picture; left out when the folder is gone
DOWN = 25.0                                                # deg, line of sight
ARM, BEND, HALF = 21.5, 214.0, 28.0                        # the mount's arm: its slope, where it begins, half its width
FRONT, FOOT = 238.0, 2.4                                   # the sensor's front stands over this point of the arm (further ahead: in the camera's picture); foot
P = lambda x, y, z=0.0: C.Point3D.create(x / 10, y / 10, z / 10)
V = C.Vector3D.create
OPS, B = F.FeatureOperations, F.BooleanTypes


def run(_):
    app = C.Application.get()
    doc = app.importManager.importToNewDocument(app.importManager.createFusionArchiveImportOptions(OUT + 'rover_2026-12-28.f3d'))
    d = F.Design.cast(doc.products.itemByProductType('DesignProductType')); d.designType = F.DesignTypes.DirectDesignType; root = d.rootComponent
    app.importManager.importToTarget(app.importManager.createSTEPImportOptions(OUT + 'tof_mount.step'), root)
    others = [b for o in root.allOccurrences for b in o.bRepBodies]; print('fitted parts:', [b.name for b in others])
    c = (lambda o: (setattr(o.component, 'name', 'TF-Luna holder'), o)[1])(root.occurrences.addNewComponent(C.Matrix3D.create())).component
    tmp = F.TemporaryBRepManager.get()
    # two frames: along (forward, down) and up from it; the arm's, and the sensor's (0 = lower edge of its back)
    axes = lambda deg: ((0, -math.cos(math.radians(deg)), -math.sin(math.radians(deg))), (0, -math.sin(math.radians(deg)), math.cos(math.radians(deg))))
    go = lambda o, *q: tuple(o[i] + sum(k * v[i] for k, v in q) for i in range(3))
    s, n = axes(ARM); b, m = axes(DOWN); O = (0, -BEND, 0); cos = math.cos(math.radians(ARM))
    E = go(O, ((FRONT - BEND) / cos, s), (FOOT, n), (-12, b))

    def box(o, ax, x, a, u):
        return tmp.createBox(C.OrientedBoundingBox3D.create(P(*go(o, (sum(x) / 2, (1, 0, 0)), (sum(a) / 2, ax[0]), (sum(u) / 2, ax[1]))), V(1, 0, 0), V(*ax[0]), *((k[1] - k[0]) / 10 for k in (x, a, u))))
    cyl = lambda p, q, r, r2=None: tmp.createCylinderOrCone(P(*p), r / 10, P(*q), (r if r2 is None else r2) / 10)
    add, cut, both = [lambda x, y, k=k: tmp.booleanOperation(x, y, k) for k in (B.UnionBooleanType, B.DifferenceBooleanType, B.IntersectionBooleanType)]

    # foot: outline seen from above, cut to the arm's top and FOOT thick
    rear, side, tip = 221.0, 246.0, 256.2                   # tip: inside the front arrow (its inner edge is at 256.5)
    half = [(HALF, rear), (HALF, side), (18, side), (14.1, tip - 14.1), (0, tip)]
    sk = c.sketches.add(c.xYConstructionPlane); g = sk.sketchCurves.sketchLines; q = [P(x, -f) for x, f in half + [(-x, f) for x, f in half[-2::-1]]]
    first = last = g.addByTwoPoints(q[0], q[1])
    for k in q[2:]: last = g.addByTwoPoints(last.endSketchPoint, k)
    g.addByTwoPoints(last.endSketchPoint, first.startSketchPoint)
    e = c.features.extrudeFeatures.createInput(sk.profiles.item(0), OPS.NewBodyFeatureOperation); e.setSymmetricExtent(C.ValueInput.createByReal(6), True)
    f = c.features.extrudeFeatures.add(e).bodies.item(0); body = tmp.copy(f); f.deleteMe(); sk.deleteMe()
    both(body, box(O, (s, n), (-40, 40), (-10, 70), (0, FOOT)))
    w = box(E, (b, m), (-18.7, 18.7), (0, 12), (-9, 0)); cut(w, box(O, (s, n), (-40, 40), (-40, 80), (-30, 0))); add(body, w)      # wedge under the sensor
    for k in (1, -1):
        w = box(E, (b, m), sorted((k * 13.6, k * 18.7)), (2, 9), (-3, 16.5)); cut(w, box(O, (s, n), (-40, 40), (-40, 80), (-30, 0))); add(body, w)      # post in front of an ear
        cut(body, cyl(go(E, (k * 15.25, (1, 0, 0)), (0, b), (12.25, m)), go(E, (k * 15.25, (1, 0, 0)), (12, b), (12.25, m)), 1.1))      # behind the ear's hole
    body = c.bRepBodies.add(body); body.name = 'TF-Luna holder'

    luna = box(E, (b, m), (-13.25, 13.25), (0, 12), (0, 21.25))                                                                   # stand-in, square corners: a little bigger than the real one
    for k in (1, -1): add(luna, cyl(go(E, (k * 5.25, (1, 0, 0)), (11, b), (12.25, m)), go(E, (k * 5.25, (1, 0, 0)), (13.5, b), (12.25, m)), 5.25)); add(luna, box(E, (b, m), sorted((k * 13, k * 17.5)), (0, 2), (10, 14.5)))
    luna = c.bRepBodies.add(luna); luna.name = 'TF-Luna (stand-in)'
    x = body.boundingBox; print('solid', body.isSolid, 'pieces', body.lumps.count, 'cm3 %.2f' % body.volume, 'top z %.1f' % (luna.boundingBox.maxPoint.z * 10))

    def touch(a, k, what):
        t = tmp.copy(a); both(t, tmp.copy(k)); print('ok   ' if t.volume < 1e-4 else 'TOUCH', what, '%.1f mm3' % (t.volume * 1000))
    for k in others + [luna]: touch(body, k, 'holder / ' + k.name)
    for k in others: touch(luna, k, 'Luna / ' + k.name)
    lens = go(E, (13.5, b), (12.25, m)); light = [cyl(go(lens, (i * 5.25, (1, 0, 0)), (.1, b)), go(lens, (i * 5.25, (1, 0, 0)), (430, b)), 5.25, 5.25 + 430 * math.tan(math.radians(2))) for i in (1, -1)]
    for l in light:                                        # 2 deg to every side: twice the sensor's own beam
        for k in others + [body]: touch(l, k, 'Luna light / ' + k.name)
    N = lambda i: (i * .3420 * .7071, -.9397 * .7071, -.7071); V2 = lambda i: (i * .7071 * .3420, -.7071 * .9397, .7071)
    for i in (1, -1):                                      # the VL53L0X' light as in tof_mount.py
        p = go((i * 14 * .9397, -280, -38), (2.61, N(i)), (1.8, V2(i))); k = cyl(p, go(p, (300, N(i))), 2.2, 2.2 + 300 * math.tan(math.radians(17.5)))
        touch(k, body, 'VL53L0X light / holder'); touch(k, luna, 'VL53L0X light / Luna')
    wires = box(E, (b, m), (-13, 13), (-10, -.05), (0, 21))                                                                        # 10 mm of room behind the open back
    for k in others + [body]: touch(wires, k, 'wire room / ' + k.name)
    back = [go(E, (-10, b), (u, m)) for u in (0, 21)]; print('wire room: rearmost y %.1f, z %.1f to %.1f (deck front edge y -205, its top z 5)' % (max(p[1] for p in back), back[0][2], back[1][2]))
    eye, ca, cm = (0, -222.5, 38), *axes(9.6)
    worst = max(math.degrees(math.atan2(sum((v.geometry.asArray()[i] * 10 - eye[i]) * cm[i] for i in range(3)), max(sum((v.geometry.asArray()[i] * 10 - eye[i]) * ca[i] for i in range(3)), .01))) for k in (body, luna) for v in k.vertices)
    print('camera: highest corner %.1f deg below its axis, the picture ends at 33.5' % -worst)
    print('lens %.0f mm above the ground, %.0f mm ahead of the middle; meets flat sand %.0f mm ahead of the lens, after %.0f mm; %.0f mm ahead of the middle' % (187 + lens[2], -lens[1], (187 + lens[2]) / math.tan(math.radians(DOWN)), (187 + lens[2]) / math.sin(math.radians(DOWN)), -lens[1] + (187 + lens[2]) / math.tan(math.radians(DOWN))))
    ex = d.exportManager

    def stl(k, name, turn=0.0):
        t = tmp.copy(k); r = C.Matrix3D.create(); r.setToRotation(math.radians(turn), V(1, 0, 0), P(*O)); tmp.transform(t, r); o = root.occurrences.addNewComponent(C.Matrix3D.create())
        z = ex.createSTLExportOptions(o.component.bRepBodies.add(t), name); z.meshRefinement = F.MeshRefinementSettings.MeshRefinementHigh; ex.execute(z); o.deleteMe()
    stl(body, OUT + 'tof_luna_holder.stl', -ARM)            # as it prints: on its foot
    for i, k in enumerate(others + [luna, body, light[0], light[1]] if os.path.isdir(SCRATCH) else []): stl(k, SCRATCH + '%d.stl' % i)
    luna.isLightBulbOn = False; ex.execute(ex.createSTEPExportOptions(OUT + 'tof_luna_holder.step', c)); luna.isLightBulbOn = True
