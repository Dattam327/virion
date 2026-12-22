# Virion v2 (1 m): verification pass on the assembly built by build_virion_v2_1m.py.
#
# Run with Fusion MCP run_script (timeout 300) on the open Virion document. It:
#   1. runs Fusion's interference analysis on every body; an overlap counts as expected only if it
#      matches a named rule below (body pair, location and volume limit), everything else is a collision,
#   2. sums mass, centre of gravity, displaced volume and centre of buoyancy from the body
#      volumes and centroids, using the density table below (not Fusion's material assignments),
#   3. compares a few body volumes with hand calculations,
#   4. exports .f3d and .STEP to OUT_DIR (set OUT_DIR = None to skip),
#   5. writes the results to RESULTS_JSON (and prints them) for scripts/hand_calcs.py to read.
#      Copy that file to results/check_v2_1m.json in the repo.
# Axes: X forward, Y port, Z up. Lengths in mm, masses in g.

import adsk.core, adsk.fusion, math, os, json, datetime

OUT_DIR = "~/Documents/FusionMCP/exports/virion_v2"
RESULTS_JSON = "~/Documents/FusionMCP/exports/virion_v2/check_v2_1m.json"
RHO_FRESH, RHO_SEA = 1.000, 1.025          # g/cm3

# density (g/cm3) by body-name keyword, first match wins
DENSITY = [("O-ring", 1.25), ("SHCS", 8.0), ("Penetrator nut", 8.0), ("Rod 8 mm", 8.0),
           ("Penetrator", 2.70), ("6061", 2.70), ("Flange", 2.70), ("thruster arm", 2.70), ("Bar30", 2.70),
           ("acrylic", 1.19), ("HDPE", 0.95), ("Lead", 11.34), ("Syntactic foam", 0.40),
           ("Sled nose ring", 1.27), ("Tail fairing", 1.07), ("VF-07", 1.07), ("VF-08", 1.07),
           ("Cable", 1.40), ("Tether", 1.40)]
# bought parts: fixed mass (g) at the body's centroid (estimates; volumes are envelopes)
FIXED_MASS = {"Battery 4S 15.6 Ah": 1150.0, "Raspberry Pi + Navigator": 100.0, "ESC x4": 120.0,
              "Camera module": 30.0, "Ethernet tether interface": 30.0, "Leak sensor": 10.0}
WIRING_G = 300.0                             # internal wiring, placed at the sled centroid
T200_AIR_G, T200_DISP_CM3 = 344.0, 188.0     # Blue Robotics: 344 g in air, 156 g in water
# bodies whose volume lies inside the sealed hull envelope (mass only, no extra displacement)
INSIDE = ("Hull tube", "Flange", "O-ring", "Rear end cap 6061", "Front dome", "Sled", "Rod 8 mm") + tuple(FIXED_MASS)

def envelope():
    """sealed pressure-hull envelope as (volume cm3, centroid x mm): cap+lip, tube, lip+rim, dome"""
    parts = [(-24.0, 0.0, 97.0), (0.0, 620.0, 79.375), (620.0, 642.0, 97.0)]
    v = sum(math.pi * r * r * (b - a) for a, b, r in parts) / 1000.0
    m = sum(math.pi * r * r * (b - a) * (a + b) / 2 for a, b, r in parts) / 1000.0
    R = 82.5; vd = 2.0 / 3.0 * math.pi * R ** 3 / 1000.0
    return v + vd, (m + vd * (642.0 + 3.0 * R / 8.0)) / (v + vd)

def centroid(b):
    c = b.physicalProperties.centerOfMass
    return (c.x * 10, c.y * 10, c.z * 10)

design = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
root = design.rootComponent
bodies, t200 = [], []
for o in root.allOccurrences:
    if o.component.name == "Blue Robotics T200":
        bb = o.boundingBox
        t200.append(((bb.minPoint.x + bb.maxPoint.x) * 5, (bb.minPoint.y + bb.maxPoint.y) * 5, (bb.minPoint.z + bb.maxPoint.z) * 5))
        continue
    if "Blue Robotics T200" in o.fullPathName:
        continue
    for b in o.bRepBodies:
        bodies.append(b)

# ---------- 1. interference ----------
# Every overlap is a collision unless it matches one of these named rules:
#   ORING_RULES: (O-ring name prefix, other body, O-ring's component must contain) -> the designed squeeze.
#     The overlap may be at most ORING_MAX_FRAC of that O-ring's own volume (observed: 7 to 11%).
#   Inside one T200: two bodies of Blue Robotics' model whose overlap lies inside the same thruster's
#     bounding box (the vendor model's own internal contacts).
#   Cable end: "Cable <aft|mid> <port|stbd>" against a body of the matching thruster only (port = +Y,
#     aft thrusters at x < 150 mm), at most CABLE_MAX_MM3.
ORING_RULES = [("O-ring AS568-256", "Hull tube 6061-T6", "Flange"),
               ("O-ring AS568-252", "Flange rear", "Flange rear"),
               ("O-ring AS568-252", "Flange front", "Flange front"),
               ("O-ring AS568-252", "Rear end cap 6061-T6", "Flange rear"),
               ("O-ring AS568-252", "Front dome cast acrylic", "Flange front")]
ORING_MAX_FRAC = 0.20
CABLE_MAX_MM3 = 600.0

col = adsk.core.ObjectCollection.create()
for o in root.allOccurrences:
    for b in o.bRepBodies: col.add(b)
ii = design.createInterferenceInput(col); ii.areCoincidentFacesIncluded = False
res = design.analyzeInterference(ii)
vendor_comps = {o.component.name for o in root.allOccurrences if "Blue Robotics T200" in o.fullPathName}
t200_boxes = [o.boundingBox for o in root.allOccurrences if o.component.name == "Blue Robotics T200"]

def inside(bb, box, tol=0.01):
    return all(getattr(box.minPoint, k) - tol <= getattr(bb.minPoint, k) and getattr(bb.maxPoint, k) <= getattr(box.maxPoint, k) + tol
               for k in "xyz")

def which_t200(bb):
    for i, box in enumerate(t200_boxes):
        if inside(bb, box): return i
    return None

def oring_rule(a, b, v_mm3):
    for ring, other in ((a, b), (b, a)):
        for prefix, other_name, comp_has in ORING_RULES:
            if ring.name.startswith(prefix) and other.name == other_name and comp_has in ring.parentComponent.name:
                return v_mm3 <= ORING_MAX_FRAC * ring.volume * 1000.0
    return False

def cable_rule(a, b, bb, v_mm3):
    for cab, other in ((a, b), (b, a)):
        if not cab.name.startswith("Cable ") or other.parentComponent.name not in vendor_comps: continue
        k = which_t200(bb)
        if k is None or v_mm3 > CABLE_MAX_MM3: return False
        box = t200_boxes[k]; cy = (box.minPoint.y + box.maxPoint.y) / 2; cx = (box.minPoint.x + box.maxPoint.x) * 5
        side_ok = ("port" in cab.name) == (cy > 0)
        loc_ok = ("aft" in cab.name) == (cx < 150.0)
        return side_ok and loc_ok
    return False

counts = {"O-ring squeeze": 0, "inside one T200 model": 0, "cable end in its thruster": 0}
worst = {k: 0.0 for k in counts}
real = []
for i in range(res.count):
    r = res.item(i); a, b = r.entityOne, r.entityTwo
    ib = r.interferenceBody; v = ib.volume * 1000.0; bb = ib.boundingBox
    va, vb = a.parentComponent.name in vendor_comps, b.parentComponent.name in vendor_comps
    if oring_rule(a, b, v): k = "O-ring squeeze"
    elif va and vb and which_t200(bb) is not None: k = "inside one T200 model"
    elif cable_rule(a, b, bb, v): k = "cable end in its thruster"
    else:
        real.append({"a": a.name, "b": b.name, "volume_mm3": round(v, 1)}); continue
    counts[k] += 1; worst[k] = max(worst[k], v)
print("INTERFERENCE: %d overlaps; matched named rules: %s; %d collisions" % (
    res.count, ", ".join("%d %s (largest %.0f mm3)" % (counts[k], k, worst[k]) for k in counts), len(real)))
for c in real: print("  COLLISION %s <-> %s (%.1f mm3)" % (c["a"], c["b"], c["volume_mm3"]))

# ---------- 2. mass and balance ----------
M = 0.0; Mm = [0.0, 0.0, 0.0]; V = 0.0; Vm = [0.0, 0.0, 0.0]; unknown = []
def add_mass(g, c):
    global M
    M += g
    for k in range(3): Mm[k] += g * c[k]
def add_disp(v, c):
    global V
    V += v
    for k in range(3): Vm[k] += v * c[k]
ve, xe = envelope(); add_disp(ve, (xe, 0.0, 0.0))
sled = None
for b in bodies:
    n = b.name; c = centroid(b)
    if n.startswith("Sled plate"): sled = c
    fixed = next((g for k, g in FIXED_MASS.items() if n.startswith(k)), None)
    if fixed is not None:
        add_mass(fixed, c); continue
    rho = next((d for k, d in DENSITY if k.lower() in n.lower()), None)
    if rho is None:
        unknown.append(n); continue
    add_mass(rho * b.volume, c)
    if not any(k.lower() in n.lower() for k in INSIDE):   # outside the sealed hull: it displaces water too
        add_disp(b.volume, c)
if sled: add_mass(WIRING_G, sled)
for c in t200:
    add_mass(T200_AIR_G, c); add_disp(T200_DISP_CM3, c)
cg = [m / M for m in Mm]; cb = [m / V for m in Vm]
print("MASS: %.0f g dry (%d T200 counted, wiring %.0f g)" % (M, len(t200), WIRING_G))
print("DISPLACED: %.0f cm3 (sealed envelope %.0f cm3)" % (V, ve))
print("NET BUOYANCY: fresh %+.0f g, sea %+.0f g" % (V * RHO_FRESH - M, V * RHO_SEA - M))
print("CG (mm): x %.1f  y %.1f  z %.1f" % tuple(cg))
print("CB (mm): x %.1f  y %.1f  z %.1f" % tuple(cb))
bg = cb[2] - cg[2]; dx = cg[0] - cb[0]
print("BG = %.1f mm, CG-CB along x = %+.1f mm, static pitch about %.1f deg" % (bg, dx, math.degrees(math.atan2(dx, bg))))
if unknown: print("NO DENSITY FOR: " + ", ".join(sorted(set(unknown))))

# ---------- 3. volumes against hand calculations ----------
HAND = {"Hull tube 6061-T6": math.pi / 4 * (158.75 ** 2 - 152.4 ** 2) * 620.0 / 1000.0,   # annulus x length
        "Lead ballast bar": 250.0 * 31.0 * 20.0 / 1000.0,                               # box, each
        "Skid rail HDPE": 670.0 * 20.0 * 25.0 / 1000.0}                                 # box, each
for key, hand in HAND.items():
    vols = [b.volume for b in bodies if b.name.startswith(key)]
    for v in vols:
        print("VOLUME %-18s model %8.2f cm3, hand %8.2f cm3, diff %+.3f%%" % (key, v, hand, 100.0 * (v - hand) / hand))

# ---------- 4. export ----------
if OUT_DIR:
    out = os.path.expanduser(OUT_DIR); os.makedirs(out, exist_ok=True)
    em = design.exportManager; base = os.path.join(out, "Virion_v2_1m_CAD")
    ok1 = em.execute(em.createFusionArchiveExportOptions(base + ".f3d"))
    ok2 = em.execute(em.createSTEPExportOptions(base + ".step"))
    print("EXPORT: f3d %s, step %s -> %s" % (ok1, ok2, out))

# ---------- 5. results file for scripts/hand_calcs.py ----------
doc = adsk.core.Application.get().activeDocument
results = {
    "generated": datetime.datetime.now().isoformat(timespec="seconds"),
    "document": doc.name,
    "document_version": doc.dataFile.versionNumber if doc.dataFile else None,
    "mass_g": round(M, 1), "displaced_cm3": round(V, 1), "envelope_cm3": round(ve, 1),
    "cg_mm": [round(c, 2) for c in cg], "cb_mm": [round(c, 2) for c in cb],
    "lead_g": round(sum(11.34 * b.volume for b in bodies if b.name.startswith("Lead ballast bar")), 1),
    "fixed_mass_g": FIXED_MASS, "wiring_g": WIRING_G, "t200_count": len(t200),
    "interference": {"overlaps": res.count, "matched": counts, "largest_mm3": {k: round(v, 1) for k, v in worst.items()},
                     "collisions": real},
}
if RESULTS_JSON:
    path = os.path.expanduser(RESULTS_JSON); os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f: json.dump(results, f, indent=2)
    print("RESULTS: " + path)
print("RESULTS_JSON_BEGIN"); print(json.dumps(results, indent=2)); print("RESULTS_JSON_END")
