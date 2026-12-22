# Virion v2 compact underwater vehicle: builds every custom part in Autodesk Fusion.
#
# How to run with Fusion MCP:
#   1. Start Fusion with FUSION_MCP_ALLOW_SCRIPTS=1, run the FusionMCP add-in.
#   2. Through Fusion MCP: new_design, then run_script with the contents of build_virion_v2_compact.py
#      (timeout_s 300). It prints a parts report when done.
# Or paste into Fusion's own Scripts editor: wrap the body in run(context) and
# define app/design/root yourself (see bottom of file).
#
# Axes: X = forward (bow at +X), Y = port(+)/starboard(-), Z = up. Units below are mm.
# All parts are built in place (assembly position) as separate components.
# Bodies named REF_* are envelopes of bought parts (thrusters, battery, Pi) for
# clearance checks only. Replace them with the vendors' STEP files.

import adsk.core, adsk.fusion, math

# ---------------- design parameters (mm) ----------------
TUBE_ID = 101.6        # 4.0 in cast acrylic tube, ID
TUBE_OD = 114.3        # 4.5 in OD (6.35 mm wall)
TUBE_LEN = 400.0       # hull tube length, x = 0 .. 400

PLUG_OD = 101.4        # flange plug that slides into tube (0.2 mm diametral clearance)
PLUG_LEN = 24.0
LIP_T = 10.0           # flange lip thickness (holds M4 threads)
LIP_OD = 126.0
FLANGE_BORE = 80.0     # through bore (wires/penetrator nuts pass through)
RAD_GROOVE_D = 95.76   # radial gland bottom dia, AS568-240 O-ring (verify vs Parker table)
RAD_GROOVE_W = 4.75
RAD_GROOVE_X = (4.0, 14.0)   # groove start positions measured from lip
FACE_GROOVE_ID = 85.3  # face gland ID = AS568-237 ID (external pressure: ring seats on ID wall)
FACE_GROOVE_W = 4.75
FACE_GROOVE_DEPTH = 2.54

BOLT_PCD = 112.0       # 6x M4 cap-to-flange bolts
BOLT_N = 6
M4_TAP = 3.3
M4_CLR = 4.5
TAP_DEPTH = 8.0

CAP_T = 10.0           # rear 6061 end cap
WINDOW_T = 12.0        # front cast acrylic window
PEN_PCD = 56.0         # 8 penetrator holes (M10 WetLink/BR-style) on this circle
PEN_N = 8
PEN_HOLE = 10.2

PLATE_T = 6.35         # 1/4 in HDPE side plates
PLATE_GAP = 140.0      # inner face to inner face
PLATE_X = (-70.0, 430.0)
PLATE_Z = 85.0         # plate spans z = -85 .. +85
SADDLE_X = (60.0, 340.0)   # saddle centers
SADDLE_T = 12.7        # 1/2 in HDPE
SADDLE_BORE = 118.4    # tube OD + 2 x 2 mm neoprene liner
M5_CLR = 5.5
M5_TAP = 4.2

SPACER_T = 10.0        # spacer block; T200 mounting face is 49.0 mm from the thrust axis (vendor STEP)
T200_HOLES = 19.0      # T200: 4x M3 on a 19 mm DIAMOND (holes +/-9.5 mm along and across the axis) + 1x M6 centre
H_THRUSTER_X = -15.0   # horizontal (surge/yaw) thruster centers
V_THRUSTER_X = 200.0   # vertical (heave/roll) thruster centers, near centre of buoyancy

TRAY_X = (30.0, 330.0)
TRAY_W = 98.0
TRAY_Z = -6.0          # tray bottom face
TRAY_T = 3.0

def mm(v):
    return v / 10.0    # Fusion internal unit is cm

NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
P3 = adsk.core.Point3D.create
VI = adsk.core.ValueInput

app = adsk.core.Application.get()
design = adsk.fusion.Design.cast(app.activeProduct)
root = design.rootComponent
report = []

# ---------------- helpers ----------------
def new_comp(name):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ.component

def sp(sk, x, y, z):
    """model point (mm) -> sketch point"""
    return sk.modelToSketchSpace(P3(mm(x), mm(y), mm(z)))

def poly(sk, pts):
    """closed polyline through model points (x,y,z) in mm"""
    lines = sk.sketchCurves.sketchLines
    p = [sp(sk, *q) for q in pts]
    first = lines.addByTwoPoints(p[0], p[1])
    last = first
    for q in p[2:]:
        last = lines.addByTwoPoints(last.endSketchPoint, q)
    lines.addByTwoPoints(last.endSketchPoint, first.startSketchPoint)

def circle(sk, x, y, z, d):
    sk.sketchCurves.sketchCircles.addByCenterRadius(sp(sk, x, y, z), mm(d / 2))

def axis_index(comp, base):
    return {comp.xYConstructionPlane: 2, comp.xZConstructionPlane: 1, comp.yZConstructionPlane: 0}[base]

def plane_at(comp, base, value):
    """construction plane parallel to base at model coordinate `value` (mm)"""
    if abs(value) < 1e-9:
        return base
    ax = axis_index(comp, base)
    for s in (1, -1):
        pi = comp.constructionPlanes.createInput()
        pi.setByOffset(base, VI.createByReal(mm(s * value)))
        pl = comp.constructionPlanes.add(pi)
        o = pl.geometry.origin
        if abs([o.x, o.y, o.z][ax] - mm(value)) < 1e-6:
            return pl
        pl.deleteMe()
    raise RuntimeError("could not place plane")

def all_profiles(sk):
    col = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count):
        col.add(sk.profiles.item(i))
    return col

def biggest_profile(sk):
    best = None
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i)
        a = pr.areaProperties().area
        if best is None or a > best[0]:
            best = (a, pr)
    return best[1]

def slab(comp, base, lo, hi, draw, name, profile="biggest"):
    """New body: draw a 2D shape on a plane at `lo` and extrude it to `hi` (mm)."""
    ax = axis_index(comp, base)
    for s in (1, -1):
        sk = comp.sketches.add(plane_at(comp, base, lo))
        draw(sk)
        prof = biggest_profile(sk) if profile == "biggest" else all_profiles(sk)
        f = comp.features.extrudeFeatures.addSimple(prof, VI.createByReal(mm(s * (hi - lo))), NEW)
        b = f.bodies.item(0)
        bb = b.boundingBox
        mn = [bb.minPoint.x, bb.minPoint.y, bb.minPoint.z][ax]
        mx = [bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z][ax]
        if abs(mn - mm(min(lo, hi))) < 1e-4 and abs(mx - mm(max(lo, hi))) < 1e-4:
            b.name = name
            return b
        f.deleteMe()
        sk.deleteMe()
    raise RuntimeError("extrude direction failed for " + name)

def cut_through(comp, base, at, draw, body):
    """Cut every closed shape drawn on a plane at `at` straight through `body`."""
    sk = comp.sketches.add(plane_at(comp, base, at))
    draw(sk)
    inp = comp.features.extrudeFeatures.createInput(all_profiles(sk), CUT)
    inp.setSymmetricExtent(VI.createByReal(mm(2000)), True)
    inp.participantBodies = [body]
    comp.features.extrudeFeatures.add(inp)

def cut_blind_sym(comp, base, at, draw, body, depth):
    """Cut shapes `depth` mm into a face that lies on the plane at `at`."""
    sk = comp.sketches.add(plane_at(comp, base, at))
    draw(sk)
    inp = comp.features.extrudeFeatures.createInput(all_profiles(sk), CUT)
    inp.setSymmetricExtent(VI.createByReal(mm(2 * depth)), True)
    inp.participantBodies = [body]
    comp.features.extrudeFeatures.add(inp)

def revolve_x(comp, pts_xr, name):
    """Revolve a closed (x, r) outline 360 deg about the X axis."""
    sk = comp.sketches.add(comp.xZConstructionPlane)
    poly(sk, [(x, 0, r) for x, r in pts_xr])
    inp = comp.features.revolveFeatures.createInput(biggest_profile(sk), comp.xConstructionAxis, NEW)
    inp.setAngleExtent(False, VI.createByString("360 deg"))
    b = comp.features.revolveFeatures.add(inp).bodies.item(0)
    b.name = name
    return b

def bolt_circle_yz(sk, x, pcd, n, d, phase_deg=0.0):
    for i in range(n):
        a = math.radians(phase_deg + 360.0 * i / n)
        circle(sk, x, pcd / 2 * math.cos(a), pcd / 2 * math.sin(a), d)

def fillet_edges_along(comp, body, axis, length, radius):
    """Round the corners of a flat plate: edges parallel to `axis` with given length."""
    col = adsk.core.ObjectCollection.create()
    for e in body.edges:
        g = e.geometry
        if not isinstance(g, adsk.core.Line3D):
            continue
        a, b = e.startVertex.geometry, e.endVertex.geometry
        d = [abs(b.x - a.x), abs(b.y - a.y), abs(b.z - a.z)]
        if abs(d[axis] - mm(length)) < 1e-4 and sum(d) - d[axis] < 1e-6:
            col.add(e)
    if col.count:
        fi = comp.features.filletFeatures.createInput()
        fi.addConstantRadiusEdgeSet(col, VI.createByReal(mm(radius)), True)
        comp.features.filletFeatures.add(fi)

def note(body, part_no, material, qty):
    p = body.physicalProperties
    report.append("%-8s %-28s qty %d  %-22s vol %8.1f cm3" % (part_no, body.name, qty, material, p.volume))

# ---------------- VH-01 hull tube ----------------
c = new_comp("VH-01 Hull tube")
b = revolve_x(c, [(0, TUBE_ID / 2), (TUBE_LEN, TUBE_ID / 2), (TUBE_LEN, TUBE_OD / 2), (0, TUBE_OD / 2)], "Hull tube")
note(b, "VH-01", "cast acrylic tube", 1)

# ---------------- VH-02 flanges (rear at x=0, front at x=400) ----------------
def flange_profile(sign, x0):
    """sign=+1: plug goes into +X from x0 (rear). sign=-1: plug goes to -X (front)."""
    r_plug, r_g = PLUG_OD / 2, RAD_GROOVE_D / 2
    fo = x0 - sign * LIP_T                 # outer face of lip
    gi, go = FACE_GROOVE_ID / 2, FACE_GROOVE_ID / 2 + FACE_GROOVE_W
    pts = [(fo, FLANGE_BORE / 2), (fo, gi), (fo + sign * FACE_GROOVE_DEPTH, gi),
           (fo + sign * FACE_GROOVE_DEPTH, go), (fo, go), (fo, LIP_OD / 2),
           (x0, LIP_OD / 2), (x0, r_plug)]
    for g in RAD_GROOVE_X:
        pts += [(x0 + sign * g, r_plug), (x0 + sign * g, r_g),
                (x0 + sign * (g + RAD_GROOVE_W), r_g), (x0 + sign * (g + RAD_GROOVE_W), r_plug)]
    pts += [(x0 + sign * PLUG_LEN, r_plug), (x0 + sign * PLUG_LEN, FLANGE_BORE / 2)]
    return pts, fo

for label, sign, x0 in (("rear", 1, 0.0), ("front", -1, TUBE_LEN)):
    c = new_comp("VH-02 Flange " + label)
    pts, face_x = flange_profile(sign, x0)
    b = revolve_x(c, pts, "Flange " + label)
    cut_blind_sym(c, c.yZConstructionPlane, face_x,
                  lambda sk, fx=face_x: bolt_circle_yz(sk, fx, BOLT_PCD, BOLT_N, M4_TAP), b, TAP_DEPTH)
    if label == "rear":   # 2x M3 tapped holes in plug inner face for the tray bracket (VE-02)
        cut_blind_sym(c, c.yZConstructionPlane, PLUG_LEN,
                      lambda sk: [circle(sk, PLUG_LEN, y, -39, 2.5) for y in (-18, 18)], b, 8.0)
    note(b, "VH-02", "6061-T6 aluminum", 1)

# ---------------- VH-03 rear end cap (penetrators) ----------------
c = new_comp("VH-03 Rear end cap")
x_out, x_in = -LIP_T - CAP_T, -LIP_T
b = slab(c, c.yZConstructionPlane, x_in, x_out, lambda sk: circle(sk, x_in, 0, 0, LIP_OD), "Rear end cap")
def cap_holes(sk):
    bolt_circle_yz(sk, x_in, BOLT_PCD, BOLT_N, M4_CLR)
    bolt_circle_yz(sk, x_in, PEN_PCD, PEN_N, PEN_HOLE, phase_deg=22.5)
cut_through(c, c.yZConstructionPlane, x_in, cap_holes, b)
note(b, "VH-03", "6061-T6 aluminum", 1)

# ---------------- VH-04 front window ----------------
c = new_comp("VH-04 Front window")
x_in, x_out = TUBE_LEN + LIP_T, TUBE_LEN + LIP_T + WINDOW_T
b = slab(c, c.yZConstructionPlane, x_in, x_out, lambda sk: circle(sk, x_in, 0, 0, LIP_OD), "Front window")
cut_through(c, c.yZConstructionPlane, x_in, lambda sk: bolt_circle_yz(sk, x_in, BOLT_PCD, BOLT_N, M4_CLR), b)
note(b, "VH-04", "cast acrylic 12 mm", 1)

# ---------------- VF-01 side plates ----------------
y_in = PLATE_GAP / 2
def plate_holes(sk, y):
    for sx in SADDLE_X:                                   # saddle bolts
        for z in (-70, -25, 25, 70):
            circle(sk, sx, y, z, M5_CLR)
    for cx in (H_THRUSTER_X, V_THRUSTER_X):               # thruster pattern (through plate + spacer)
        for dx, dz in ((-T200_HOLES / 2, 0), (T200_HOLES / 2, 0), (0, -T200_HOLES / 2), (0, T200_HOLES / 2)):
            circle(sk, cx + dx, y, dz, 3.4)
        circle(sk, cx, y, 0, 6.4)
    for lx in (130.0, 270.0):                             # lightening holes
        circle(sk, lx, y, 0, 50)
    for x in range(40, 361, 40):                          # ballast / foam / handle rows
        for z in (-78, 78):
            circle(sk, x, y, z, M5_CLR)
    # carry handle slot
    poly(sk, [(150, y, 50), (250, y, 50), (250, y, 68), (150, y, 68)])

for label, s in (("port", 1), ("starboard", -1)):
    c = new_comp("VF-01 Side plate " + label)
    y0, y1 = s * y_in, s * (y_in + PLATE_T)
    b = slab(c, c.xZConstructionPlane, y0, y1,
             lambda sk, y=y0: poly(sk, [(PLATE_X[0], y, -PLATE_Z), (PLATE_X[1], y, -PLATE_Z),
                                         (PLATE_X[1], y, PLATE_Z), (PLATE_X[0], y, PLATE_Z)]),
             "Side plate " + label)
    try:
        fillet_edges_along(c, b, 1, PLATE_T, 15.0)
    except Exception as ex:
        report.append("note: plate corner fillet skipped (%s)" % ex)
    cut_through(c, c.xZConstructionPlane, y0, lambda sk, y=y0: plate_holes(sk, y), b)
    note(b, "VF-01", "HDPE 1/4 in", 1)

# ---------------- VF-02 hull saddles (4) ----------------
for sx in SADDLE_X:
    for label, zs in (("top", 1), ("bottom", -1)):
        c = new_comp("VF-02 Saddle %s x%d" % (label, sx))
        x0, x1 = sx - SADDLE_T / 2, sx + SADDLE_T / 2
        b = slab(c, c.yZConstructionPlane, x0, x1,
                 lambda sk, x=x0, z=zs: poly(sk, [(x, -y_in, 0), (x, y_in, 0), (x, y_in, z * PLATE_Z), (x, -y_in, z * PLATE_Z)]),
                 "Saddle " + label)
        cut_through(c, c.yZConstructionPlane, x0, lambda sk, x=x0: circle(sk, x, 0, 0, SADDLE_BORE), b)
        # tapped M5 holes into each saddle end (from the side plates), 15 mm deep
        for ys in (1, -1):
            cut_blind_sym(c, c.xZConstructionPlane, ys * y_in,
                          lambda sk, z=zs, y=ys * y_in: [circle(sk, sx, y, z * 25, M5_TAP), circle(sk, sx, y, z * 70, M5_TAP)],
                          b, 12.0)
        note(b, "VF-02", "HDPE 1/2 in", 1)

# ---------------- VF-03 thruster spacer blocks (4) ----------------
for label, cx, s in (("H port", H_THRUSTER_X, 1), ("H stbd", H_THRUSTER_X, -1),
                     ("V port", V_THRUSTER_X, 1), ("V stbd", V_THRUSTER_X, -1)):
    c = new_comp("VF-03 Thruster spacer " + label)
    y0, y1 = s * (y_in + PLATE_T), s * (y_in + PLATE_T + SPACER_T)
    b = slab(c, c.xZConstructionPlane, y0, y1,
             lambda sk, y=y0, x=cx: poly(sk, [(x - 25, y, -25), (x + 25, y, -25), (x + 25, y, 25), (x - 25, y, 25)]),
             "Spacer " + label)
    cut_through(c, c.xZConstructionPlane, y0,
                lambda sk, y=y0, x=cx: [circle(sk, x + dx, y, dz, 3.4) for dx, dz in
                                        ((-T200_HOLES / 2, 0), (T200_HOLES / 2, 0), (0, -T200_HOLES / 2), (0, T200_HOLES / 2))]
                                       + [circle(sk, x, y, 0, 6.4)], b)
    note(b, "VF-03", "HDPE 1/2 in", 1)

# ---------------- VE-01 electronics tray ----------------
c = new_comp("VE-01 Electronics tray")
z0, z1 = TRAY_Z, TRAY_Z + TRAY_T
w = TRAY_W / 2
b = slab(c, c.xYConstructionPlane, z0, z1,
         lambda sk: poly(sk, [(TRAY_X[0], -w, z0), (TRAY_X[1], -w, z0), (TRAY_X[1], w, z0), (TRAY_X[0], w, z0)]), "Electronics tray")
def tray_holes(sk):
    for x in (71.0, 129.0):                 # Raspberry Pi 58 x 49 mm M2.5 pattern
        for y in (-24.5, 24.5):
            circle(sk, x, y, z0, 2.7)
    for x in (36.0,):                       # mounting holes to VE-02 L-bracket
        for y in (-15.0, 15.0):
            circle(sk, x, y, z0, 3.4)
    for x in (160.0, 190.0, 220.0, 250.0, 280.0):   # strap / zip-tie slots (battery below, ESCs above)
        for y in (-40.0, 40.0):
            poly(sk, [(x - 1.5, y - 10, z0), (x + 1.5, y - 10, z0), (x + 1.5, y + 10, z0), (x - 1.5, y + 10, z0)])
cut_through(c, c.xYConstructionPlane, z0, tray_holes, b)
note(b, "VE-01", "6061 3 mm or PETG", 1)

# ---------------- VE-02 tray bracket (tray -> rear flange) ----------------
c = new_comp("VE-02 Tray bracket")
leg_v = slab(c, c.yZConstructionPlane, PLUG_LEN, PLUG_LEN + 3,
             lambda sk: poly(sk, [(PLUG_LEN, -25, -43), (PLUG_LEN, 25, -43), (PLUG_LEN, 25, -9), (PLUG_LEN, -25, -9)]), "Tray bracket")
leg_h = slab(c, c.xYConstructionPlane, -9, -6,
             lambda sk: poly(sk, [(PLUG_LEN, -25, -9), (45, -25, -9), (45, 25, -9), (PLUG_LEN, 25, -9)]), "tmp")
tools = adsk.core.ObjectCollection.create(); tools.add(leg_h)
ci = c.features.combineFeatures.createInput(leg_v, tools)
ci.operation = JOIN
c.features.combineFeatures.add(ci)
cut_through(c, c.yZConstructionPlane, PLUG_LEN, lambda sk: [circle(sk, PLUG_LEN, y, -39, 3.4) for y in (-18, 18)], leg_v)
cut_through(c, c.xYConstructionPlane, -9, lambda sk: [circle(sk, 36, y, -9, 3.4) for y in (-15, 15)], leg_v)
note(leg_v, "VE-02", "6061 3 mm", 1)

# ---------------- reference envelopes of bought parts ----------------
c = new_comp("REF Bought-part envelopes")
def ref_box(name, x0, x1, y0, y1, z0, z1):
    bb = slab(c, c.xYConstructionPlane, z0, z1,
              lambda sk: poly(sk, [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)]), name)
    return bb
ref_box("REF_Battery 4S 5200", 150, 288, -23, 23, -43.5, -6.5)
ref_box("REF_Raspberry Pi + Navigator", 57, 142, -28, 28, -3, 27)
ref_box("REF_ESC x4", 160, 290, -45, 45, -3, 12)

def ref_cyl_x(name, cx, cy, cz, d, length):
    sk = c.sketches.add(plane_at(c, c.yZConstructionPlane, cx - length / 2))
    circle(sk, cx - length / 2, cy, cz, d)
    for s in (1, -1):
        f = c.features.extrudeFeatures.addSimple(sk.profiles.item(0), VI.createByReal(mm(s * length)), NEW)
        bx = f.bodies.item(0).boundingBox
        if abs(bx.maxPoint.x - mm(cx + length / 2)) < 1e-4:
            f.bodies.item(0).name = name
            return
        f.deleteMe()

def ref_cyl_z(name, cx, cy, cz, d, length):
    sk = c.sketches.add(plane_at(c, c.xYConstructionPlane, cz - length / 2))
    circle(sk, cx, cy, cz - length / 2, d)
    for s in (1, -1):
        f = c.features.extrudeFeatures.addSimple(sk.profiles.item(0), VI.createByReal(mm(s * length)), NEW)
        bx = f.bodies.item(0).boundingBox
        if abs(bx.maxPoint.z - mm(cz + length / 2)) < 1e-4:
            f.bodies.item(0).name = name
            return
        f.deleteMe()

T200_D, T200_L = 100.0, 113.0          # approximate envelope; use vendor STEP for real geometry
off = y_in + PLATE_T + SPACER_T + T200_D / 2
for s, lab in ((1, "port"), (-1, "stbd")):
    ref_cyl_x("REF_T200 horizontal " + lab, H_THRUSTER_X, s * off, 0, T200_D, T200_L)
    ref_cyl_z("REF_T200 vertical " + lab, V_THRUSTER_X, s * off, 0, T200_D, T200_L)

print("Virion v2 built: %d components" % root.occurrences.count)
for line in report:
    print(line)
result = "\n".join(report)
