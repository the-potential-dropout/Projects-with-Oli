"""
Duct92 - indoor ducted micro-drone, parametric Fusion 360 model.

Printed parts : Frame (1 piece), Prop Guard (1 piece, press-fit, optional)
Reference parts: BetaFPV F4 1S 12A AIO (ELRS), 4x BetaFPV 1102 21000KV motors, Gemfan 1635-3 1.5 mm props,
                 BT2.0 300 mAh 1S battery.

Coordinates: +Y = forward (nose), +Z = up, origin = frame centre on the print bed.
Run in Fusion: Utilities > Scripts and Add-Ins > + > select this folder > Run.
"""
import math
import adsk.core, adsk.fusion

MM = 0.1                      # Fusion API internal unit is cm
VI = lambda v: adsk.core.ValueInput.createByReal(v)
NB = adsk.fusion.FeatureOperations.NewBodyFeatureOperation

# ---------------- design parameters (mm) ----------------
A = 32.5            # motor centre offset in X and Y  -> 91.9 mm diagonal wheelbase
DUCT_IR = 21.5      # 40 mm prop -> 1.5 mm radial tip clearance
WALL = 0.8          # 2 perimeters with a 0.4 mm nozzle
DUCT_OR = DUCT_IR + WALL
DUCT_H = 18.0
BASE_T = 1.0        # 5 layers @ 0.2
PAD_R = 7.5
PAD_T = 1.6         # M1.4x3 screw -> 1.4 mm thread engagement in motor
SPOKE_W = 2.5
FC_HOLE = 13.0      # 26 x 26 mm mounting pattern
BOSS_R, BOSS_H, PILOT_R = 1.75, 4.0, 0.55   # 1.1 mm pilot for M1.4 self-tapping
BAT_W, BAT_L, BAT_H = 11.8, 67.3, 6.1
CH_IN = 6.1         # battery channel inner half width (12.2 mm -> 0.2 mm/side clearance)
CH_WALL = 1.0
BAT_Z = 9.0         # battery underside height (clears FC by ~1.9 mm)
CH_TOP = BAT_Z + BAT_H + 0.8
SEG_Y0, SEG_Y1 = 17.5, 35.0
# guard
G_T, G_BAR = 0.8, 1.0
COLLAR_IR = DUCT_OR + 0.075  # 0.15 mm diametral clearance press-fit (tune per printer)
COLLAR_OR = COLLAR_IR + 0.8
COLLAR_DROP = 2.0
# reference parts
MOTOR_R, MOTOR_H = 7.0, 10.0   # 1102 bell (approx.), shaft 1.5 x 5 mm
MOTOR_PCD = 6.6                 # 3 x M1.4 EQS on 6.6 mm
FC_HALF = 16.0                  # AIO board treated as 32 x 32 mm envelope
PROP_R = 20.0
# wiring
SPOKE_IN_W = 3.5    # inward (wire) spoke is wider and carries two guide rails
RAIL_W, RAIL_H = 0.6, 2.2
NOTCH_W, NOTCH_H = 3.0, 3.0    # wire pass-through in duct wall at the inward spoke
WIRE_Z = 2.5        # motor-lead bundle centreline height
MOTOR_LEAD = 37.0   # BetaFPV 1102 (2026) lead length


def P(x, y, z=0.0):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)


def extrude(comp, prof, z0, h):
    ef = comp.features.extrudeFeatures
    ein = ef.createInput(prof, NB)
    ein.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(VI(h * MM)),
                         adsk.fusion.ExtentDirections.PositiveExtentDirection)
    if z0:
        ein.startExtent = adsk.fusion.OffsetStartDefinition.create(VI(z0 * MM))
    return ef.add(ein).bodies.item(0)


def disc(comp, cx, cy, r, z0, h, r_in=0.0):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    c = sk.sketchCurves.sketchCircles
    c.addByCenterRadius(P(cx, cy), r * MM)
    if r_in:
        c.addByCenterRadius(P(cx, cy), r_in * MM)
        prof = next(p for p in sk.profiles if p.profileLoops.count == 2)
    else:
        prof = sk.profiles.item(0)
    return extrude(comp, prof, z0, h)


def add_poly(sk, pts):
    ln = sk.sketchCurves.sketchLines
    first = prev = ln.addByTwoPoints(P(*pts[0]), P(*pts[1]))
    for q in pts[2:]:
        prev = ln.addByTwoPoints(prev.endSketchPoint, P(*q))
    ln.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint)


def box(comp, x0, y0, x1, y1, z0, h):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    add_poly(sk, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
    return extrude(comp, sk.profiles.item(0), z0, h)


def rot_rect(cx, cy, th, r0, r1, w):
    t = math.radians(th)
    c, s = math.cos(t), math.sin(t)
    return [(cx + a * c - b * s, cy + a * s + b * c)
            for a, b in ((r0, -w / 2), (r1, -w / 2), (r1, w / 2), (r0, w / 2))]


def bar(comp, cx, cy, th, r0, r1, w, z0, h):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    add_poly(sk, rot_rect(cx, cy, th, r0, r1, w))
    return extrude(comp, sk.profiles.item(0), z0, h)


def cut(comp, target, pts, z0, h):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    add_poly(sk, pts)
    ef = comp.features.extrudeFeatures
    ein = ef.createInput(sk.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation)
    ein.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(VI(h * MM)),
                         adsk.fusion.ExtentDirections.PositiveExtentDirection)
    ein.startExtent = adsk.fusion.OffsetStartDefinition.create(VI(z0 * MM))
    ein.participantBodies = [target]
    ef.add(ein)


def polyline_pipe(comp, pts, dia):
    """Pipe of diameter dia (mm) along a 3D polyline (mm); returns body and length (mm)."""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    ln = sk.sketchCurves.sketchLines
    first = prev = ln.addByTwoPoints(P(*pts[0]), P(*pts[1]))
    for q in pts[2:]:
        prev = ln.addByTwoPoints(prev.endSketchPoint, P(*q))
    path = comp.features.createPath(first, True)
    pin = comp.features.pipeFeatures.createInput(path, NB)
    pin.sectionSize = VI(dia * MM)
    body = comp.features.pipeFeatures.add(pin).bodies.item(0)
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    return body, length


def join(comp, target, bodies):
    coll = adsk.core.ObjectCollection.create()
    for b in bodies:
        if b != target and not coll.contains(b):   # body patterns can return the seed body
            coll.add(b)
    cin = comp.features.combineFeatures.createInput(target, coll)
    cin.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
    comp.features.combineFeatures.add(cin)
    return target


def pattern4(comp, body):
    coll = adsk.core.ObjectCollection.create()
    coll.add(body)
    pats = comp.features.circularPatternFeatures
    pin = pats.createInput(coll, comp.zConstructionAxis)
    pin.quantity = VI(4)
    pin.totalAngle = adsk.core.ValueInput.createByString('360 deg')
    pin.isSymmetric = False
    return [b for b in pats.add(pin).bodies]


def new_comp(root, name):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ, occ.component


# ---------------- printed part 1: frame ----------------
def build_frame(comp):
    cx = cy = A
    duct = disc(comp, cx, cy, DUCT_OR, 0, DUCT_H, DUCT_IR)
    # motor pad: centre clearance hole + 3 radial slots (accepts 6.6 mm hole spacing or 6.6 mm PCD)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(P(cx, cy), PAD_R * MM)
    sk.sketchCurves.sketchCircles.addByCenterRadius(P(cx, cy), 2.0 * MM)
    toward = 225.0  # spoke pointing at frame centre (motor-wire route)
    for k in range(3):
        t = math.radians(toward + 60 + 120 * k)
        sk.sketchCurves.sketchCircles.addByCenterRadius(
            P(cx + MOTOR_PCD / 2 * math.cos(t), cy + MOTOR_PCD / 2 * math.sin(t)), 0.8 * MM)  # M1.4 clearance
    prof = max(sk.profiles, key=lambda p: p.profileLoops.count)
    parts = [extrude(comp, prof, 0, PAD_T)]
    for k in range(3):
        w = SPOKE_IN_W if k == 0 else SPOKE_W
        parts.append(bar(comp, cx, cy, toward + 120 * k, PAD_R - 1.0, DUCT_IR + 0.4, w, 0, BASE_T))
    # wire guide rails along the inward spoke (motor lead sits between them)
    t = math.radians(toward)
    nx, ny = -math.sin(t), math.cos(t)
    for side in (-1, 1):
        off = side * (SPOKE_IN_W - RAIL_W) / 2
        parts.append(bar(comp, cx + nx * off, cy + ny * off, toward, PAD_R + 1.0, DUCT_IR, RAIL_W, BASE_T, RAIL_H))
    duct = join(comp, duct, parts)
    # wire notch through the duct wall at the inward spoke
    cut(comp, duct, rot_rect(cx, cy, toward, DUCT_IR - 0.5, DUCT_OR + 0.5, NOTCH_W), BASE_T, NOTCH_H)
    ducts = [duct] + pattern4(comp, duct)

    # base plate: square minus duct openings, centre lightening / wire hole
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(P(-A, -A), P(A, A))
    for sx in (-1, 1):
        for sy in (-1, 1):
            sk.sketchCurves.sketchCircles.addByCenterRadius(P(sx * A, sy * A), DUCT_IR * MM)
    sk.sketchCurves.sketchCircles.addByCenterRadius(P(0, 0), 7.0 * MM)
    for sx in (-1, 1):
        sk.sketchCurves.sketchCircles.addByCenterRadius(P(sx * 24.0, 0), 6.0 * MM)  # lightening
    plate = extrude(comp, max(sk.profiles, key=lambda p: p.areaProperties().area), 0, BASE_T)

    parts = list(ducts)
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(disc(comp, sx * FC_HOLE, sy * FC_HOLE, BOSS_R, 0, BOSS_H, PILOT_R))
    # battery channel: base strip, wall segments, support ledges, snap lips, front stop
    X1 = CH_IN + CH_WALL
    parts.append(box(comp, -X1, -SEG_Y1, X1, SEG_Y1 + 1.0, 0, BASE_T))
    for (ya, yb) in ((SEG_Y0, SEG_Y1), (-SEG_Y1, -SEG_Y0)):
        for sx in (-1, 1):
            xa, xb = sorted((sx * CH_IN, sx * X1))
            parts.append(box(comp, xa, ya, xb, yb, 0, CH_TOP))
            la, lb = sorted((sx * (CH_IN - 1.2), sx * CH_IN))
            parts.append(box(comp, la, ya, lb, ya + 4.0, 0, BAT_Z))      # battery support ledges
            parts.append(box(comp, la, yb - 4.0, lb, yb, 0, BAT_Z))
            ta, tb = sorted((sx * (CH_IN - 0.6), sx * CH_IN))
            parts.append(box(comp, ta, ya, tb, yb, BAT_Z + BAT_H, 0.8))
    parts.append(box(comp, -X1, SEG_Y1, X1, SEG_Y1 + 1.0, 0, CH_TOP))
    body = join(comp, plate, parts)
    body.name = 'Frame'
    return body


# ---------------- printed part 2: press-fit finger guard ----------------
def build_guard(comp):
    cx = cy = A
    z = DUCT_H
    g = disc(comp, cx, cy, COLLAR_OR, z, G_T, DUCT_IR - 0.5)
    parts = [disc(comp, cx, cy, COLLAR_OR, z - COLLAR_DROP, COLLAR_DROP + G_T, COLLAR_IR)]
    for r in (7.0, 14.0):
        parts.append(disc(comp, cx, cy, r + G_BAR, z, G_T, r))
    parts.append(disc(comp, cx, cy, 2.5, z, G_T))
    for th in (15, 75, 135):
        parts.append(bar(comp, cx, cy, th, -(DUCT_IR - 0.2), DUCT_IR - 0.2, G_BAR, z, G_T))
    g = join(comp, g, parts)
    rings = [g] + pattern4(comp, g)
    span = A - COLLAR_IR + 0.3
    beams = [box(comp, -span, sy * A - 1.0, span, sy * A + 1.0, z, G_T) for sy in (-1, 1)]
    beams += [box(comp, sx * A - 1.0, -span, sx * A + 1.0, span, z, G_T) for sx in (-1, 1)]
    body = join(comp, rings[0], rings[1:] + beams)
    body.name = 'Prop Guard'
    return body


# ---------------- reference (purchased) parts ----------------
def build_motor(comp):
    b = disc(comp, 0, 0, MOTOR_R, PAD_T, MOTOR_H)
    s = disc(comp, 0, 0, 0.75, PAD_T + MOTOR_H, 5.0)
    b = join(comp, b, [s])
    b.name = 'Motor 1102 21000KV'


def naca4(m, p, t, n):
    def thk(x):
        return 5 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1015 * x ** 4)

    def cam(x):
        if x < p:
            return (m / p ** 2) * (2 * p * x - x ** 2), (2 * m / p ** 2) * (p - x)
        return (m / (1 - p) ** 2) * ((1 - 2 * p) + 2 * p * x - x ** 2), (2 * m / (1 - p) ** 2) * (p - x)

    xs = [0.5 * (1 - math.cos(math.pi * i / n)) for i in range(n + 1)]
    up, lo = [], []
    for x in xs:
        yt = thk(x)
        yc, d = cam(x)
        th = math.atan(d)
        up.append((x - yt * math.sin(th), yc + yt * math.cos(th)))
        lo.append((x + yt * math.sin(th), yc - yt * math.cos(th)))
    return list(reversed(up)) + lo[1:]


def build_prop(comp, cw):
    """Approximate 40 mm 3-blade prop (visual/clearance reference for Gemfan 1635-3)."""
    s, cs = PROP_R / 127.0, PROP_R / 127.0 * 1.6
    zc = PAD_T + MOTOR_H + 2.75   # hub seated 0.5 mm above bell (prop spacer)
    st = [(6, 14, .2), (19, 20, .16), (32, 23, .14), (51, 23, .12), (70, 21, .11),
          (89, 18, .10), (108, 13, .10), (121, 8.5, .10), (127, 5, .10)]
    sign = -1.0 if cw else 1.0
    lin = comp.features.loftFeatures.createInput(NB)
    for r0, c0, tc in st:
        r, c = r0 * s, c0 * cs
        beta = math.radians(min(math.degrees(math.atan(30.0 / (2 * math.pi * r))), 45.0))
        pin = comp.constructionPlanes.createInput()
        pin.setByOffset(comp.yZConstructionPlane, VI(r * MM))
        pl = comp.constructionPlanes.add(pin)
        sk = comp.sketches.add(pl)
        sk.isComputeDeferred = True
        coll = adsk.core.ObjectCollection.create()
        for u, v in naca4(0.04, 0.4, tc, 20):
            a, b = (0.4 - u) * c, v * c
            y = (a * math.cos(beta) - b * math.sin(beta)) * sign
            zz = a * math.sin(beta) + b * math.cos(beta) + zc
            coll.add(sk.modelToSketchSpace(P(r, y, zz)))
        spl = sk.sketchCurves.sketchFittedSplines.add(coll)
        sk.sketchCurves.sketchLines.addByTwoPoints(spl.endSketchPoint, spl.startSketchPoint)
        sk.isComputeDeferred = False
        lin.loftSections.add(sk.profiles.item(0))
    lin.isSolid = True
    loft = comp.features.loftFeatures.add(lin)
    ents = adsk.core.ObjectCollection.create()
    ents.add(loft)
    pin = comp.features.circularPatternFeatures.createInput(ents, comp.zConstructionAxis)
    pin.quantity = VI(3)
    pin.totalAngle = adsk.core.ValueInput.createByString('360 deg')
    pin.isSymmetric = False
    pat = comp.features.circularPatternFeatures.add(pin)
    hub = disc(comp, 0, 0, 2.5, zc - 2.25, 4.5, 0.75)
    hub = join(comp, hub, [loft.bodies.item(0)] + [b for b in pat.bodies])
    hub.name = 'Gemfan 1635-3 40mm ' + ('CW' if cw else 'CCW')


def build_fc(comp):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(P(-FC_HALF, -FC_HALF), P(FC_HALF, FC_HALF))
    for sx in (-1, 1):
        for sy in (-1, 1):
            sk.sketchCurves.sketchCircles.addByCenterRadius(P(sx * FC_HOLE, sy * FC_HOLE), 0.8 * MM)
    b = extrude(comp, max(sk.profiles, key=lambda p: p.profileLoops.count), BOSS_H, 1.6)
    chips = box(comp, -9, -9, 9, 9, BOSS_H + 1.6, 1.5)
    b = join(comp, b, [chips])
    b.name = 'BetaFPV F4 1S 12A AIO ELRS'


def build_battery(comp):
    b = box(comp, -BAT_W / 2, SEG_Y1 - BAT_L, BAT_W / 2, SEG_Y1, BAT_Z, BAT_H)
    b.name = 'BT2.0 300mAh 1S'


def motor_lead_points(sx, sy):
    """Motor lead route for the motor at (sx*A, sy*A): along inward spoke, through wall notch,
    up the FC board edge (outside the board), onto the motor pad near the board corner."""
    u = 1 / math.sqrt(2)
    raw = [
        (A - 7.0 * u, A - 7.0 * u, WIRE_Z),                # exits motor base
        (A - (DUCT_IR - 1.0) * u, A - (DUCT_IR - 1.0) * u, WIRE_Z),
        (A - (DUCT_OR + 1.5) * u, A - (DUCT_OR + 1.5) * u, WIRE_Z),   # through notch
        (FC_HALF + 1.2, 12.5, 3.0),                         # beside board edge
        (FC_HALF + 1.2, 11.0, 6.6),                         # up over the edge
        (FC_HALF - 1.4, 11.0, 6.4),                         # onto motor pad
    ]
    return [(sx * x, sy * y, z) for x, y, z in raw]


def build_wiring(comp):
    report = {}
    names = {(1, -1): 'W1 M1', (1, 1): 'W2 M2', (-1, -1): 'W3 M3', (-1, 1): 'W4 M4'}
    for (sx, sy), nm in names.items():
        b, L = polyline_pipe(comp, motor_lead_points(sx, sy), 1.6)
        b.name = nm + ' lead 3x28AWG'
        report[nm] = round(L, 1)
    # FC power pigtail: rear board edge -> under battery -> out of rear of channel
    pig = [(0, -FC_HALF + 1.0, 5.0), (0, -FC_HALF - 2.0, 3.0), (0, -SEG_Y1 - 2.0, 3.0), (0, -SEG_Y1 - 6.0, 3.0)]
    b, L = polyline_pipe(comp, pig, 2.0)
    b.name = 'W5 FC power pigtail BT2.0 female'
    report['W5 FC pigtail (route)'] = round(L, 1)
    # mated BT2.0 connector pair behind the frame
    con = box(comp, -3.5, -SEG_Y1 - 13.0, 3.5, -SEG_Y1 - 6.0, 1.0, 5.0)
    con.name = 'BT2.0 connector (mated)'
    # battery lead: rear of battery, loops down into the connector's rear face
    by = SEG_Y1 - BAT_L
    bl = [(0, by, BAT_Z + 3.0), (0, by - 3.0, BAT_Z + 3.0), (0, -SEG_Y1 - 17.0, 8.0),
          (0, -SEG_Y1 - 17.0, 3.5), (0, -SEG_Y1 - 13.0, 3.5)]
    b, L = polyline_pipe(comp, bl, 2.0)
    b.name = 'W6 battery lead BT2.0 male'
    report['W6 battery lead (route)'] = round(L, 1)
    return report


def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    if design is None or design.rootComponent.occurrences.count or design.rootComponent.bRepBodies.count:
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.ParametricDesignType
    root = design.rootComponent

    _, fr = new_comp(root, 'Frame (print PETG)')
    build_frame(fr)
    _, gd = new_comp(root, 'Prop Guard (print PETG)')
    build_guard(gd)
    _, fc = new_comp(root, 'Flight Controller AIO')
    build_fc(fc)
    _, bt = new_comp(root, 'Battery')
    build_battery(bt)
    m_occ, mo = new_comp(root, 'Motor 1102')
    build_motor(mo)
    ccw_occ, pccw = new_comp(root, 'Prop CCW')
    build_prop(pccw, False)
    cw_occ, pcw = new_comp(root, 'Prop CW')
    build_prop(pcw, True)
    _, wr = new_comp(root, 'Wiring Harness')
    wiring = build_wiring(wr)

    def mat(x, y):
        m = adsk.core.Matrix3D.create()
        m.translation = adsk.core.Vector3D.create(x * MM, y * MM, 0)
        return m

    # Betaflight motor order M1 rear-right, M2 front-right, M3 rear-left, M4 front-left.
    # Props-out (yaw_motors_reversed = ON): M1/M4 CCW, M2/M3 CW (viewed from above).
    corners = [(A, -A), (A, A), (-A, -A), (-A, A)]
    # add all instances first, then set every transform explicitly (new instances can
    # inherit an offset from an already-moved sibling), then capture the positions.
    motors = [m_occ] + [root.occurrences.addExistingComponent(mo, adsk.core.Matrix3D.create()) for _ in range(3)]
    ccws = [ccw_occ, root.occurrences.addExistingComponent(pccw, adsk.core.Matrix3D.create())]
    cws = [cw_occ, root.occurrences.addExistingComponent(pcw, adsk.core.Matrix3D.create())]
    placement = list(zip(motors, corners)) + list(zip(ccws, [corners[0], corners[3]])) \
        + list(zip(cws, [corners[1], corners[2]]))
    for occ, c in placement:
        occ.transform2 = mat(*c)
    design.snapshots.add()
    for occ, c in placement:
        t = occ.transform2.translation
        assert abs(t.x / MM - c[0]) < 1e-6 and abs(t.y / MM - c[1]) < 1e-6, (occ.name, t.x, t.y)

    for comp in [fr, gd, fc, bt, mo, pccw, pcw, wr]:
        for s in comp.sketches:
            s.isVisible = False
        for pl in comp.constructionPlanes:
            pl.isLightBulbOn = False
    app.activeViewport.fit()

    for c in [fr, gd, fc, bt, mo, pccw, pcw, wr]:
        for b in c.bRepBodies:
            bb = b.boundingBox
            print('%-26s %-30s vol %.3f cm3 bbox mm %s' % (
                c.name, b.name, b.volume,
                [round(v * 10, 2) for v in (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z,
                                            bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z)]))
    tl = design.timeline
    print('timeline items', tl.count, 'unhealthy:',
          [tl.item(i).name for i in range(tl.count)
           if tl.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState])
    print('wire route lengths (mm):', wiring, '| motor lead available %.0f mm' % MOTOR_LEAD)
    import json, os
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'export')
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'wiring_routes.json'), 'w') as f:
        json.dump({'routes_mm': wiring, 'motor_lead_mm': MOTOR_LEAD}, f, indent=2)
