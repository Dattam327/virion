# Virion v2 (1 m) production-style AUV: builds the whole vehicle in a NEW Fusion document.
#
# Run with Fusion MCP (scripts enabled): run_script with this file's text, timeout_s 300.
# Uses the Blue Robotics T200 STEP at T200_STEP below (not included in this repo; see vendor/README.md)
# (from https://cad.bluerobotics.com/T200_THRUSTER_BR-100545_BR-100228.zip). If it is missing,
# simple envelopes are used instead.
#
# Axes: X forward (dome at +X), Y port, Z up. Numbers are mm.

import adsk.core, adsk.fusion, math, os, traceback

# ---------------- parameters ----------------
T200_STEP = "~/Documents/FusionMCP/vendor/t200/T200.STEP"   # edit to where you saved the vendor STEP
TUBE_ID, TUBE_OD, TUBE_LEN = 152.4, 158.75, 620.0      # 6 in ID x 1/8 in wall 6061-T6, hard anodized
PLUG_OD, PLUG_LEN = 152.2, 28.0
LIP_T, LIP_OD, BORE = 12.0, 194.0, 130.0
RAD_GROOVE_D, RAD_GROOVE_W, RAD_GROOVE_X = 146.56, 4.75, (4.0, 14.0)   # AS568-256
FACE_GROOVE_ID, FACE_GROOVE_W, FACE_GROOVE_DEPTH = 132.94, 4.75, 2.54  # AS568-252
ORING_CS = 3.53
BOLT_PCD, BOLT_N = 175.0, 8                  # M5
M5_TAP, M5_CLR, M3_CLR, M6_CLR = 4.2, 5.5, 3.4, 6.4
CAP_T = 12.0
PEN_PCD, PEN_N, PEN_HOLE = 100.0, 10, 10.2   # M10 penetrators
DOME_R, DOME_T, DOME_RIM_T, DOME_RIM_ID = 82.5, 6.0, 10.0, 120.0

COLLARS = (50.0, 280.0)                      # hull clamp collar centres (x)
COLLAR_W, COLLAR_OD = 40.0, 190.0
ARM_Y0, ARM_T = 104.0, 10.0                  # thruster arm plates, inner face at |y| = 104
T200_PAD = 49.0                              # T200 mounting face to thrust axis (from vendor STEP)
T200_AXIS_Y = ARM_Y0 + ARM_T + T200_PAD      # 163
H_X, V_X = -40.0, 330.0                      # thruster model origins (x)
T200_PAT = [(5.3 - 9.5, 0.0), (5.3 + 9.5, 0.0), (5.3, -9.5), (5.3, 9.5)]   # model (x, y) of 4x M3 inserts
T200_M6 = (5.3, 0.0)

FAIR_X0, FAIR_X1, FAIR_X_CONE = -4.0, -250.0, -40.0
FAIR_R0, FAIR_R1, FAIR_T = 101.0, 40.0, 3.0

def mm(v): return v / 10.0
NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
P3 = adsk.core.Point3D.create
V3 = adsk.core.Vector3D.create
VI = adsk.core.ValueInput

app = adsk.core.Application.get()
ui = app.userInterface
doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
design = adsk.fusion.Design.cast(app.activeProduct)
design.designType = adsk.fusion.DesignTypes.ParametricDesignType
root = design.rootComponent
log = []
BODY_MAT = []     # (body, material key)

# ---------------- helpers ----------------
def new_comp(name, parent=None):
    occ = (parent or root).occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ.component

def sp(sk, x, y, z): return sk.modelToSketchSpace(P3(mm(x), mm(y), mm(z)))

def poly(sk, pts):
    L = sk.sketchCurves.sketchLines
    p = [sp(sk, *q) for q in pts]
    first = L.addByTwoPoints(p[0], p[1]); last = first
    for q in p[2:]:
        last = L.addByTwoPoints(last.endSketchPoint, q)
    L.addByTwoPoints(last.endSketchPoint, first.startSketchPoint)

def circle(sk, x, y, z, d): sk.sketchCurves.sketchCircles.addByCenterRadius(sp(sk, x, y, z), mm(d / 2))

def base_plane(comp, ax): return [comp.yZConstructionPlane, comp.xZConstructionPlane, comp.xYConstructionPlane][ax]

def plane_at(comp, ax, value):
    base = base_plane(comp, ax)
    if abs(value) < 1e-9: return base
    for s in (1, -1):
        pi = comp.constructionPlanes.createInput()
        pi.setByOffset(base, VI.createByReal(mm(s * value)))
        pl = comp.constructionPlanes.add(pi)
        o = pl.geometry.origin
        if abs([o.x, o.y, o.z][ax] - mm(value)) < 1e-6:
            pl.isLightBulbOn = False
            return pl
        pl.deleteMe()
    raise RuntimeError("plane")

def profiles(sk, which):
    if which == "all":
        c = adsk.core.ObjectCollection.create()
        for i in range(sk.profiles.count): c.add(sk.profiles.item(i))
        return c
    best = None
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i); a = pr.areaProperties().area
        if best is None or a > best[0]: best = (a, pr)
    return best[1]

def slab(comp, ax, lo, hi, draw, name, which="biggest", mat=None):
    for s in (1, -1):
        sk = comp.sketches.add(plane_at(comp, ax, lo)); sk.isVisible = False
        draw(sk)
        f = comp.features.extrudeFeatures.addSimple(profiles(sk, which), VI.createByReal(mm(s * (hi - lo))), NEW)
        b = f.bodies.item(0); bb = b.boundingBox
        mn = [bb.minPoint.x, bb.minPoint.y, bb.minPoint.z][ax]; mx = [bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z][ax]
        if abs(mn - mm(min(lo, hi))) < 1e-4 and abs(mx - mm(max(lo, hi))) < 1e-4:
            b.name = name
            if mat: BODY_MAT.append((b, mat))
            return b
        f.deleteMe(); sk.deleteMe()
    raise RuntimeError("slab " + name)

def cut(comp, ax, at, draw, body, depth=None):
    sk = comp.sketches.add(plane_at(comp, ax, at)); sk.isVisible = False
    draw(sk)
    inp = comp.features.extrudeFeatures.createInput(profiles(sk, "all"), CUT)
    inp.setSymmetricExtent(VI.createByReal(mm(2000 if depth is None else 2 * depth)), True)
    inp.participantBodies = [body]
    comp.features.extrudeFeatures.add(inp)

def join(comp, target, tools):
    col = adsk.core.ObjectCollection.create()
    for t in tools: col.add(t)
    ci = comp.features.combineFeatures.createInput(target, col)
    ci.operation = JOIN
    comp.features.combineFeatures.add(ci)
    return target

def revolve_x(comp, pts_xr, name, mat=None):
    sk = comp.sketches.add(comp.xZConstructionPlane); sk.isVisible = False
    poly(sk, [(x, 0, r) for x, r in pts_xr])
    inp = comp.features.revolveFeatures.createInput(profiles(sk, "biggest"), comp.xConstructionAxis, NEW)
    inp.setAngleExtent(False, VI.createByString("360 deg"))
    b = comp.features.revolveFeatures.add(inp).bodies.item(0); b.name = name
    if mat: BODY_MAT.append((b, mat))
    return b

def oring(comp, x, r, name):
    sk = comp.sketches.add(comp.xZConstructionPlane); sk.isVisible = False
    circle(sk, x, 0, r, ORING_CS * 0.98)
    inp = comp.features.revolveFeatures.createInput(sk.profiles.item(0), comp.xConstructionAxis, NEW)
    inp.setAngleExtent(False, VI.createByString("360 deg"))
    b = comp.features.revolveFeatures.add(inp).bodies.item(0); b.name = name
    BODY_MAT.append((b, "rubber"))
    return b

def ring_pts(pcd, n, phase=0.0):
    return [(pcd / 2 * math.cos(math.radians(phase + 360.0 * i / n)), pcd / 2 * math.sin(math.radians(phase + 360.0 * i / n))) for i in range(n)]

def fillet_plate(comp, body, ax, length, r):
    try:
        col = adsk.core.ObjectCollection.create()
        for e in body.edges:
            if not isinstance(e.geometry, adsk.core.Line3D): continue
            a, b = e.startVertex.geometry, e.endVertex.geometry
            d = [abs(b.x - a.x), abs(b.y - a.y), abs(b.z - a.z)]
            if abs(d[ax] - mm(length)) < 1e-4 and sum(d) - d[ax] < 1e-6: col.add(e)
        if col.count:
            fi = comp.features.filletFeatures.createInput()
            fi.addConstantRadiusEdgeSet(col, VI.createByReal(mm(r)), True)
            comp.features.filletFeatures.add(fi)
    except Exception as ex:
        log.append("fillet skipped on %s: %s" % (body.name, ex))

def shcs_head(comp, ax, face, sign, c1, c2, d=8.5, h=5.0, name="SHCS M5"):
    """socket head on a face at coordinate `face` along axis ax, pointing to `sign`; c1,c2 = other two coords"""
    def pt(a, u, v):
        q = [0, 0, 0]; q[ax] = a
        o = [i for i in range(3) if i != ax]; q[o[0]] = u; q[o[1]] = v
        return q
    b = slab(comp, ax, face, face + sign * h, lambda sk: circle(sk, *pt(face, c1, c2), d), name, mat="steel")
    hexr = 2.0
    cut(comp, ax, face + sign * h,
        lambda sk: poly(sk, [pt(face + sign * h, c1 + hexr * math.cos(math.radians(60 * i)), c2 + hexr * math.sin(math.radians(60 * i))) for i in range(6)]),
        b, depth=2.5)
    return b

# =========================================================
# 1. Pressure hull
# =========================================================
hull = new_comp("1 Pressure hull")

c = new_comp("VH-01 Hull tube", hull)
revolve_x(c, [(0, TUBE_ID / 2), (TUBE_LEN, TUBE_ID / 2), (TUBE_LEN, TUBE_OD / 2), (0, TUBE_OD / 2)], "Hull tube 6061-T6", "al_hull")

def flange(parent, label, sign, x0):
    c = new_comp("VH-02 Flange " + label, parent)
    rp, rg = PLUG_OD / 2, RAD_GROOVE_D / 2
    fo = x0 - sign * LIP_T
    gi, go = FACE_GROOVE_ID / 2, FACE_GROOVE_ID / 2 + FACE_GROOVE_W
    pts = [(fo, BORE / 2), (fo, gi), (fo + sign * FACE_GROOVE_DEPTH, gi), (fo + sign * FACE_GROOVE_DEPTH, go),
           (fo, go), (fo, LIP_OD / 2), (x0, LIP_OD / 2), (x0, rp)]
    for g in RAD_GROOVE_X:
        pts += [(x0 + sign * g, rp), (x0 + sign * g, rg), (x0 + sign * (g + RAD_GROOVE_W), rg), (x0 + sign * (g + RAD_GROOVE_W), rp)]
    pts += [(x0 + sign * PLUG_LEN, rp), (x0 + sign * PLUG_LEN, BORE / 2)]
    b = revolve_x(c, pts, "Flange " + label, "al")
    cut(c, 0, fo, lambda sk: [circle(sk, fo, u, v, M5_TAP) for u, v in ring_pts(BOLT_PCD, BOLT_N)], b, depth=10)
    # 4x radial M4 tapped holes for the tail fairing (rear only)
    if label == "rear":
        xm = x0 - sign * LIP_T / 2      # blind radial holes (8 deep) stay outside the face seal
        for s_ in (1, -1):
            cut(c, 2, s_ * LIP_OD / 2, lambda sk, s_=s_: circle(sk, xm, 0, s_ * LIP_OD / 2, 3.3), b, depth=8)
            cut(c, 1, s_ * LIP_OD / 2, lambda sk, s_=s_: circle(sk, xm, s_ * LIP_OD / 2, 0, 3.3), b, depth=8)
        # rod sockets for the electronics sled (M8 tapped, 12 deep) on the plug inner face
        xp = x0 + sign * PLUG_LEN
        cut(c, 0, xp, lambda sk: [circle(sk, xp, y, -40, 6.8) for y in (-55, 55)], b, depth=12)
    # O-rings
    for g in RAD_GROOVE_X:
        oring(c, x0 + sign * (g + RAD_GROOVE_W / 2), rg + ORING_CS / 2, "O-ring AS568-256")
    oring(c, fo + sign * FACE_GROOVE_DEPTH / 2 + 0.0, gi + ORING_CS / 2, "O-ring AS568-252")
    return c

flange(hull, "rear", 1, 0.0)
flange(hull, "front", -1, TUBE_LEN)

# Rear end cap with penetrators
c = new_comp("VH-03 Rear end cap", hull)
xi, xo = -LIP_T, -LIP_T - CAP_T
cap = slab(c, 0, xi, xo, lambda sk: circle(sk, xi, 0, 0, LIP_OD), "Rear end cap 6061-T6", mat="al")
cut(c, 0, xi, lambda sk: ([circle(sk, xi, u, v, M5_CLR) for u, v in ring_pts(BOLT_PCD, BOLT_N)] +
                          [circle(sk, xi, u, v, PEN_HOLE) for u, v in ring_pts(PEN_PCD, PEN_N, 18)]), cap)
pen = ring_pts(PEN_PCD, PEN_N, 18)     # angles 18, 54, ... 342 deg in the YZ plane
for i, (u, v) in enumerate(pen):
    # penetrator: hex nut inside, body + cable gland outside
    hexs = [(u + 9.8 * math.cos(math.radians(60 * k + 30)), v + 9.8 * math.sin(math.radians(60 * k + 30))) for k in range(6)]
    slab(c, 0, xi, xi + 6, lambda sk, h=hexs: poly(sk, [(xi, a, b) for a, b in h]), "Penetrator nut %d" % i, mat="steel")
    slab(c, 0, xo, xo - 6, lambda sk, h=hexs: poly(sk, [(xo, a, b) for a, b in h]), "Penetrator hex %d" % i, mat="al_black")
    slab(c, 0, xo - 6, xo - 20, lambda sk, a=u, b=v: circle(sk, xo - 6, a, b, 12), "Penetrator body %d" % i, mat="al_black")
for (u, v) in ring_pts(BOLT_PCD, BOLT_N):
    shcs_head(c, 0, xo, -1, u, v)

# Front dome (cast acrylic hemisphere with integral rim)
c = new_comp("VH-04 Front dome", hull)
x_r0, x_r1 = TUBE_LEN + LIP_T, TUBE_LEN + LIP_T + DOME_RIM_T
Ro, Ri = DOME_R, DOME_R - DOME_T
sk = c.sketches.add(c.xZConstructionPlane); sk.isVisible = False
L = sk.sketchCurves.sketchLines; A = sk.sketchCurves.sketchArcs
pA = sp(sk, x_r0, 0, DOME_RIM_ID / 2); pB = sp(sk, x_r0, 0, LIP_OD / 2); pC = sp(sk, x_r1, 0, LIP_OD / 2)
pD = sp(sk, x_r1, 0, Ro); pE = sp(sk, x_r1 + Ro, 0, 0); pF = sp(sk, x_r1 + Ri, 0, 0)
pG = sp(sk, x_r1, 0, Ri); pH = sp(sk, x_r1, 0, DOME_RIM_ID / 2)
l1 = L.addByTwoPoints(pA, pB); l2 = L.addByTwoPoints(l1.endSketchPoint, pC); l3 = L.addByTwoPoints(l2.endSketchPoint, pD)
def end_near(arc, pt):
    a, b = arc.startSketchPoint, arc.endSketchPoint
    return a if a.geometry.distanceTo(pt) < b.geometry.distanceTo(pt) else b
mid_o = sp(sk, x_r1 + Ro * math.cos(math.radians(45)), 0, Ro * math.sin(math.radians(45)))
mid_i = sp(sk, x_r1 + Ri * math.cos(math.radians(45)), 0, Ri * math.sin(math.radians(45)))
a1 = A.addByThreePoints(pD, mid_o, pE)
l3.endSketchPoint.merge(end_near(a1, pD))
l4 = L.addByTwoPoints(end_near(a1, pE), pF)
a2 = A.addByThreePoints(pF, mid_i, pG)
l4.endSketchPoint.merge(end_near(a2, pF))
l5 = L.addByTwoPoints(end_near(a2, pG), pH)
L.addByTwoPoints(l5.endSketchPoint, l1.startSketchPoint)
inp = c.features.revolveFeatures.createInput(profiles(sk, "biggest"), c.xConstructionAxis, NEW)
inp.setAngleExtent(False, VI.createByString("360 deg"))
dome = c.features.revolveFeatures.add(inp).bodies.item(0); dome.name = "Front dome cast acrylic"
BODY_MAT.append((dome, "acrylic"))
cut(c, 0, x_r0, lambda sk: [circle(sk, x_r0, u, v, M5_CLR) for u, v in ring_pts(BOLT_PCD, BOLT_N)], dome)
for (u, v) in ring_pts(BOLT_PCD, BOLT_N):
    shcs_head(c, 0, x_r1, 1, u, v)

# =========================================================
# 2. Frame: collars, thruster arms, skids, ballast
# =========================================================
frame = new_comp("2 Frame")
for cx in COLLARS:
    c = new_comp("VF-01 Hull collar x%d" % cx, frame)
    x0, x1 = cx - COLLAR_W / 2, cx + COLLAR_W / 2
    ring = revolve_x(c, [(x0, TUBE_OD / 2 + 0.25), (x1, TUBE_OD / 2 + 0.25), (x1, COLLAR_OD / 2), (x0, COLLAR_OD / 2)], "Collar")
    pads = []
    for s in (1, -1):
        pads.append(slab(c, 1, s * 80, s * ARM_Y0, lambda sk, s=s: poly(sk, [(x0, s * 80, -30), (x1, s * 80, -30), (x1, s * 80, 30), (x0, s * 80, 30)]), "pad"))
        pads.append(slab(c, 1, s * 2, s * 14, lambda sk, s=s: poly(sk, [(x0, s * 2, 85), (x1, s * 2, 85), (x1, s * 2, 110), (x0, s * 2, 110)]), "lug"))
    pads.append(slab(c, 2, -85, -108, lambda sk: poly(sk, [(x0, -60, -85), (x1, -60, -85), (x1, 60, -85), (x0, 60, -85)]), "keel pad"))
    join(c, ring, pads)
    cut(c, 1, 0, lambda sk: poly(sk, [(x0 - 1, 0, 70), (x1 + 1, 0, 70), (x1 + 1, 0, 112), (x0 - 1, 0, 112)]), ring, depth=1.0)   # split
    cut(c, 1, 0, lambda sk: circle(sk, cx, 0, 100, M5_CLR), ring)                                   # clamp bolt
    for s in (1, -1):
        cut(c, 1, s * ARM_Y0, lambda sk, s=s: [circle(sk, cx + dx, s * ARM_Y0, dz, M5_TAP) for dx in (-12, 12) for dz in (-18, 18)], ring, depth=12)
    cut(c, 2, -108, lambda sk: [circle(sk, cx, y, -108, M5_TAP) for y in (-45, 45)], ring, depth=12)
    ring.name = "Hull collar 6061 black anodized"
    shcs_head(c, 1, 14, 1, cx, 100, name="SHCS M5 clamp")
    BODY_MAT.append((ring, "al_black"))

def arm(parent, name, s, x0, x1, z0, z1, collar_x, holes_xz, m6_xz):
    c = new_comp(name, parent)
    y0, y1 = s * ARM_Y0, s * (ARM_Y0 + ARM_T)
    b = slab(c, 1, y0, y1, lambda sk: poly(sk, [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)]), name, mat="al_black")
    fillet_plate(c, b, 1, ARM_T, 8.0)
    cut(c, 1, y0, lambda sk: ([circle(sk, collar_x + dx, y0, dz, M5_CLR) for dx in (-12, 12) for dz in (-18, 18)] +
                              [circle(sk, hx, y0, hz, M3_CLR) for hx, hz in holes_xz] +
                              [circle(sk, m6_xz[0], y0, m6_xz[1], M6_CLR)]), b)
    return b

# T200 pattern in world coordinates
H_HOLES = [(H_X + mx, -my) for mx, my in T200_PAT]; H_M6 = (H_X + T200_M6[0], 0.0)
V_HOLES = [(V_X + my, mx) for mx, my in T200_PAT]; V_M6 = (V_X, T200_M6[0])
for s, lab in ((1, "port"), (-1, "starboard")):
    arm(frame, "VF-02 Aft thruster arm " + lab, s, -75, 75, -30, 30, COLLARS[0], H_HOLES, H_M6)
    arm(frame, "VF-03 Mid thruster arm " + lab, s, 250, 370, -40, 50, COLLARS[1], V_HOLES, V_M6)

c = new_comp("VF-04 Skid rails", frame)
for s in (1, -1):
    b = slab(c, 2, -108, -133, lambda sk, s=s: poly(sk, [(10, s * 35, -108), (680, s * 35, -108), (680, s * 55, -108), (10, s * 55, -108)]), "Skid rail HDPE", mat="hdpe")
    cut(c, 2, -108, lambda sk, s=s: [circle(sk, cx, s * 45, -108, M5_CLR) for cx in COLLARS], b)
c = new_comp("VF-05 Ballast keel", frame)
for s in (1, -1):
    # 2 bars, 250 x 31 x 20 mm, about 1.76 kg each; position trimmed so CG sits over CB
    slab(c, 2, -113, -133, lambda sk, s=s: poly(sk, [(415, s * 4, -113), (665, s * 4, -113), (665, s * 35, -113), (415, s * 35, -113)]), "Lead ballast bar", mat="lead")

# =========================================================
# 3. Tail fairing (flooded, ASA)
# =========================================================
fair = new_comp("3 Tail fairing")
c = new_comp("VF-06 Tail fairing ASA", fair)
r0o, r0i, r1o = FAIR_R0, FAIR_R0 - FAIR_T, FAIR_R1
fb = revolve_x(c, [(FAIR_X0, r0i), (FAIR_X0, r0o), (FAIR_X_CONE, r0o), (FAIR_X1, r1o), (FAIR_X1, r1o - FAIR_T),
                   (FAIR_X_CONE - 2, r0i)], "Tail fairing", "asa")
cut(c, 1, 0, lambda sk: poly(sk, [(-50, 0, -22), (-92, 0, -22), (-92, 0, 34), (-50, 0, 34)]), fb)        # 2 side cable slots
cut(c, 2, 0, lambda sk: [circle(sk, x, y, 0, 8) for x in (-130, -170) for y in (-40, 40)], fb)              # flood holes
cut(c, 2, 0, lambda sk: circle(sk, -6, 0, 0, 4.5), fb)      # 4 radial M4 mount screws into the rear flange lip
cut(c, 1, 0, lambda sk: circle(sk, -6, 0, 0, 4.5), fb)
# syntactic foam trim block, top half of the fairing (lifts the tail, raises CB)
rin = lambda x: 98 - (61 / 208.0) * (-42 - x)
skf = c.sketches.add(c.xZConstructionPlane); skf.isVisible = False
poly(skf, [(-150, 0, 20), (-95, 0, 20), (-95, 0, rin(-95) - 2), (-150, 0, rin(-150) - 2)])
fi = c.features.revolveFeatures.createInput(skf.profiles.item(0), c.xConstructionAxis, NEW)
fi.setAngleExtent(True, VI.createByString("90 deg"))
foam = c.features.revolveFeatures.add(fi).bodies.item(0); foam.name = "Syntactic foam trim block"
BODY_MAT.append((foam, "foam"))

# =========================================================
# 3b. Hydrodynamic fairings (ASA). From the first-pass CFD: the dome-to-rim step
#     separated the flow along the tube; a nose ring tangent to the dome plus 20 deg
#     ramps on the collars and flange lips cut hull drag about 17% at 1 m/s.
# =========================================================
hyd = new_comp("6 Hydro fairings (ASA)")
G = TUBE_OD / 2 + 0.25                     # sits on the tube with a 0.25 mm gap
T20 = math.tan(math.radians(20.0))
RN = DOME_R + 0.2                          # nose ring rests on the dome with 0.2 mm gap
XN = x_r1 + 0.2
th0 = math.acos(RN / (LIP_OD / 2))         # tangent point from the rim corner onto the dome
nose = [(XN, LIP_OD / 2), (XN + RN * math.sin(th0), RN * math.cos(th0))]
nose += [(XN + RN * math.sin(a), RN * math.cos(a)) for a in [th0 * (1 - k / 10.0) for k in range(1, 11)]]
ring_n = revolve_x(hyd, nose, "VF-07 Nose fairing ring", "asa")
cut(hyd, 0, XN, lambda sk: [circle(sk, XN, u, v, 10.0) for u, v in ring_pts(BOLT_PCD, BOLT_N)], ring_n, depth=60)  # dome screw access
lr, cr = (LIP_OD / 2 - G) / T20, (COLLAR_OD / 2 - G) / T20
revolve_x(hyd, [(TUBE_LEN - lr, G), (TUBE_LEN - 0.2, G), (TUBE_LEN - 0.2, LIP_OD / 2)], "VF-08 Front lip fairing", "asa")
for cx in COLLARS:
    a, b = cx - COLLAR_W / 2, cx + COLLAR_W / 2
    revolve_x(hyd, [(b + 0.2, COLLAR_OD / 2), (b + 0.2, G), (b + cr, G)], "VF-08 Collar fairing x%d fwd" % cx, "asa")
    if a - cr > 0:
        revolve_x(hyd, [(a - cr, G), (a - 0.2, G), (a - 0.2, COLLAR_OD / 2)], "VF-08 Collar fairing x%d aft" % cx, "asa")
    else:   # rear collar: one filler ring between the rear flange lip and the collar
        xm = (LIP_OD / 2 - COLLAR_OD / 2 + a * T20) / (2 * T20)
        revolve_x(hyd, [(0.2, G), (a - 0.2, G), (a - 0.2, COLLAR_OD / 2 - T20 * 0.2), (xm, LIP_OD / 2 - T20 * xm), (0.2, LIP_OD / 2 - T20 * 0.2)],
                  "VF-08 Rear lip to collar filler", "asa")
log.append("hydro fairings: %d bodies" % hyd.bRepBodies.count)

# =========================================================
# 4. Electronics sled and bought parts inside the hull
# =========================================================
sled = new_comp("4 Electronics sled")
c = new_comp("VE-01 Sled plate", sled)
p = slab(c, 2, -36, -33, lambda sk: poly(sk, [(40, -60, -36), (560, -60, -36), (560, 60, -36), (40, 60, -36)]), "Sled plate 6061 3 mm", mat="al")
cut(c, 2, -36, lambda sk: ([circle(sk, x, y, -36, 2.7) for x in (73.5, 131.5) for y in (-24.5, 24.5)] +
                           [poly(sk, [(x - 1.5, y - 10, -36), (x + 1.5, y - 10, -36), (x + 1.5, y + 10, -36), (x - 1.5, y + 10, -36)])
                            for x in (210, 250, 290, 330, 370) for y in (-45, 45)]), p)
c = new_comp("VE-02 Sled rods", sled)
for y in (-55, 55):
    slab(c, 0, PLUG_LEN, 585, lambda sk, y=y: circle(sk, PLUG_LEN, y, -40, 8), "Rod 8 mm SS316", mat="steel")
c = new_comp("VE-03 Sled nose ring PETG", sled)
nr = revolve_x(c, [(575, 60), (585, 60), (585, TUBE_ID / 2 - 0.4), (575, TUBE_ID / 2 - 0.4)], "Sled nose ring", "petg")
cut(c, 0, 575, lambda sk: [circle(sk, 575, y, -40, 8.2) for y in (-55, 55)], nr)

c = new_comp("REF Electronics (bought parts)", sled)
def box(name, x0, x1, y0, y1, z0, z1, mat):
    return slab(c, 2, z0, z1, lambda sk: poly(sk, [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)]), name, mat=mat)
box("Raspberry Pi + Navigator (IMU, compass, baro)", 60, 145, -28, 28, -33, -5, "pcb")
box("Battery 4S 15.6 Ah", 400, 560, -35, 35, -33, 22, "battery")
box("ESC x4", 210, 340, -45, 45, -33, -18, "pcb")
box("Ethernet tether interface", 160, 190, -30, 30, -33, -15, "pcb")
box("Leak sensor", 45, 58, -10, 10, -33, -25, "pcb")
box("Camera module", 596, 616, -18, 18, -12, 20, "pcb")

# =========================================================
# 5. Thrusters (vendor STEP) and cables
# =========================================================
prop = new_comp("5 Propulsion")
def mat_from(o, x, y, z):
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(P3(mm(o[0]), mm(o[1]), mm(o[2])), V3(*x), V3(*y), V3(*z))
    return m
placements = [("T200 aft port (surge/yaw)", (H_X, T200_AXIS_Y, 0), (1, 0, 0), (0, 0, -1), (0, 1, 0)),
              ("T200 aft starboard (surge/yaw)", (H_X, -T200_AXIS_Y, 0), (1, 0, 0), (0, 0, 1), (0, -1, 0)),
              ("T200 mid port (heave/roll)", (V_X, T200_AXIS_Y, 0), (0, 0, 1), (1, 0, 0), (0, 1, 0)),
              ("T200 mid starboard (heave/roll)", (V_X, -T200_AXIS_Y, 0), (0, 0, 1), (-1, 0, 0), (0, -1, 0))]
step = os.path.expanduser(T200_STEP)
t200_comp = None
for i, (name, o, x, y, z) in enumerate(placements):
    m = mat_from(o, x, y, z)
    try:
        if t200_comp is None:
            occ = prop.occurrences.addNewComponent(m)
            t200_comp = occ.component; t200_comp.name = "Blue Robotics T200"
            if os.path.exists(step):
                app.importManager.importToTarget(app.importManager.createSTEPImportOptions(step), t200_comp)
            else:
                log.append("T200 STEP missing: using envelope")
                slab(t200_comp, 0, -67, 46, lambda sk: circle(sk, -67, 0, 0, 97.3), "T200 envelope", mat="pcb")
        else:
            occ = prop.occurrences.addExistingComponent(t200_comp, m)
    except Exception as ex:
        log.append("thruster %s failed: %s" % (name, ex))

# cables (pipes along filleted 3D polylines)
cab = new_comp("VC-01 Cables", prop)
def cable(name, pts, d=6.0, r_bend=12.0):
    try:
        sk = cab.sketches.add(cab.xYConstructionPlane); sk.isVisible = False
        L = sk.sketchCurves.sketchLines
        p = [sk.modelToSketchSpace(P3(mm(a), mm(b), mm(cc))) for a, b, cc in pts]
        lines = [L.addByTwoPoints(p[0], p[1])]
        for q in p[2:]:
            lines.append(L.addByTwoPoints(lines[-1].endSketchPoint, q))
        for a, b in zip(lines[:-1], lines[1:]):
            try:
                sk.sketchCurves.sketchArcs.addFillet(a, a.endSketchPoint.geometry, b, b.startSketchPoint.geometry, mm(r_bend))
            except Exception:
                pass
        path = cab.features.createPath(lines[0], True)
        pi = cab.features.pipeFeatures.createInput(path, NEW)
        pi.sectionSize = VI.createByReal(mm(d))
        body = cab.features.pipeFeatures.add(pi).bodies.item(0); body.name = name
        BODY_MAT.append((body, "cable"))
    except Exception as ex:
        log.append("cable %s failed: %s" % (name, ex))

def pen_pt(angle_deg, x=-LIP_T - CAP_T - 20):
    return (x, PEN_PCD / 2 * math.cos(math.radians(angle_deg)), PEN_PCD / 2 * math.sin(math.radians(angle_deg)))
ty = T200_AXIS_Y - 45
for s in (1, -1):
    a_h, a_v = (-18 if s > 0 else 198), (18 if s > 0 else 162)
    ph = pen_pt(a_h); pv = pen_pt(a_v)
    cable("Cable aft %s" % ("port" if s > 0 else "stbd"),
          [ph, (-60, ph[1], ph[2]), (-82, s * 102, 0), (-82, s * ty, 0)], r_bend=10.0)
    cable("Cable mid %s" % ("port" if s > 0 else "stbd"),
          [pv, (-62, pv[1], pv[2]), (-80, s * 98, 28), (-20, s * 98, 40), (240, s * 98, 40), (245, s * (ty + 4), 40), (V_X, s * ty, -25)])
pt_t = pen_pt(90)
cable("Tether", [pt_t, (-62, 0, 50), (-85, 0, 8), (-330, 0, 0)], d=7.5, r_bend=12)

# Bar30 depth sensor on the bottom penetrator
c = new_comp("REF Bar30 depth sensor", prop)
bp = pen_pt(270, x=-LIP_T - CAP_T)
slab(c, 0, bp[0] - 20, bp[0] - 45, lambda sk: circle(sk, bp[0] - 20, bp[1], bp[2], 22), "Bar30 depth sensor", mat="al_black")

# =========================================================
# 6. Materials and appearances
# =========================================================
def find_lib(keyword):
    for lib in app.materialLibraries:
        if keyword.lower() in lib.name.lower():
            yield lib
def find_appearance(*words_options):
    for words in words_options:
        for lib in app.materialLibraries:
            try:
                for i in range(lib.appearances.count):
                    ap = lib.appearances.item(i); n = ap.name.lower()
                    if all(w.lower() in n for w in words):
                        return ap
            except Exception:
                pass
    return None
def find_material(*words_options):
    for words in words_options:
        for lib in app.materialLibraries:
            try:
                for i in range(lib.materials.count):
                    mt = lib.materials.item(i); n = mt.name.lower()
                    if all(w.lower() in n for w in words):
                        return mt
            except Exception:
                pass
    return None

MATS = {
    "al_hull":  (("aluminum", "6061"), (("anodized", "gray"), ("anodized", "grey"), ("aluminum", "anodized"), ("aluminum", "satin"))),
    "al":       (("aluminum", "6061"), (("aluminum", "satin"), ("aluminum", "brushed"), ("aluminum",))),
    "al_black": (("aluminum", "6061"), (("anodized", "black"), ("paint", "black"), ("plastic", "black"))),
    "steel":    (("stainless",), (("stainless", "satin"), ("stainless",), ("steel", "satin"))),
    "acrylic":  (("acrylic",), (("acrylic", "clear"), ("glass", "clear"), ("glass",), ("plastic", "transparent"))),
    "rubber":   (("rubber",), (("rubber", "black"), ("rubber",))),
    "hdpe":     (("polyethylene",), (("plastic", "matte", "black"), ("plastic", "black"))),
    "lead":     (("lead",), (("lead",), ("steel", "cast"), ("iron",))),
    "asa":      (("abs",), (("plastic", "glossy", "yellow"), ("paint", "yellow"), ("plastic", "yellow"), ("yellow",))),
    "petg":     (("abs",), (("plastic", "white"),)),
    "foam":     (None, (("plastic", "matte", "white"), ("plastic", "white"))),   # syntactic foam, ~0.40 g/cm3 (no Fusion library match)
    "pcb":      (None, (("plastic", "green"), ("pcb",), ("plastic", "black"))),
    "battery":  (None, (("plastic", "matte", "blue"), ("plastic", "blue"))),
    "cable":    (("rubber",), (("rubber", "black"), ("plastic", "matte", "black"))),
}
DENS = {"al_hull": 2.70, "al": 2.70, "al_black": 2.70, "steel": 8.0, "acrylic": 1.19, "rubber": 1.25, "hdpe": 0.95,
        "lead": 11.34, "asa": 1.07, "petg": 1.27, "foam": 0.40, "pcb": None, "battery": None, "cable": 1.4}
cache = {}
for key, (mwords, awords) in MATS.items():
    mt = find_material(mwords) if mwords else None
    ap = find_appearance(*awords)
    cache[key] = (mt, ap)
    log.append("material %-9s -> %s | %s" % (key, mt.name if mt else "-", ap.name if ap else "-"))

report = []
for b, key in BODY_MAT:
    if not b.isValid: continue
    comp = b.parentComponent
    if True:
        mt, ap = cache.get(key, (None, None))
        try:
            if mt: b.material = mt
            if ap: b.appearance = ap
        except Exception as ex:
            log.append("appearance fail %s: %s" % (b.name, ex))
        report.append("%s|%s|%s|%.3f" % (comp.name, b.name, key, b.volume))

# =========================================================
# 7. Final view
# =========================================================
try:
    design.rootComponent.isOriginFolderLightBulbOn = False
except Exception:
    pass
vp = app.activeViewport
cam = vp.camera
cam.isFitView = True
vp.camera = cam
try:
    vp.visualStyle = adsk.core.VisualStyles.ShadedVisualStyle
except Exception:
    pass
# T200 bodies to black plastic (vendor screws left as they are); hull to rough grey anodize
try:
    blk = find_appearance(("plastic", "glossy", "black"))
    for o in t200_comp.allOccurrences:
        if any(k in o.component.name for k in ("SS316", "SCREW", "INSERT")): continue
        for b in o.component.bRepBodies: b.appearance = blk
    hull_ap = find_appearance(("anodized", "rough", "grey"))
    for o in root.allOccurrences:
        if o.component.name == "VH-01 Hull tube":
            for b in o.component.bRepBodies: b.appearance = hull_ap
except Exception as ex:
    log.append("appearance pass: %s" % ex)
print("BUILD OK")
print("\n".join(log))
print("BODIES")
print("\n".join(report))
