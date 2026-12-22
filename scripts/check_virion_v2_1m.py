# Virion v2 (1 m): verification pass on the assembly built by build_virion_v2_1m.py.
#
# Run with Fusion MCP run_script (timeout 300) on the open Virion document. It:
#   1. runs Fusion's interference analysis on every body and sorts the results into
#      expected overlaps (O-ring squeeze, contacts inside the vendor T200 model) and real collisions,
#   2. sums mass, centre of gravity, displaced volume and centre of buoyancy from the body
#      volumes and centroids, using the density table below (not Fusion's material assignments),
#   3. compares a few body volumes with hand calculations,
#   4. exports .f3d and .STEP to OUT_DIR (set OUT_DIR = None to skip).
# Axes: X forward, Y port, Z up. Lengths in mm, masses in g.

import adsk.core, adsk.fusion, math, os

OUT_DIR = "~/Documents/FusionMCP/exports/virion_v2"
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
col = adsk.core.ObjectCollection.create()
for o in root.allOccurrences:
    for b in o.bRepBodies: col.add(b)
ii = design.createInterferenceInput(col); ii.areCoincidentFacesIncluded = False
res = design.analyzeInterference(ii)
vendor_comps = {o.component.name for o in root.allOccurrences if "Blue Robotics T200" in o.fullPathName}
expected, cable_ends, real = 0, 0, []
for i in range(res.count):
    r = res.item(i); a, b = r.entityOne, r.entityTwo
    va, vb = a.parentComponent.name in vendor_comps, b.parentComponent.name in vendor_comps
    if "O-ring" in a.name or "O-ring" in b.name or (va and vb):
        expected += 1
    elif (va or vb) and ("Cable" in a.name or "Cable" in b.name):
        cable_ends += 1
    else:
        real.append("%s <-> %s (%.3f cm3)" % (a.name, b.name, r.interferenceBody.volume))
print("INTERFERENCE: %d overlaps: %d expected (O-ring squeeze, contacts inside the vendor T200 model), "
      "%d thruster cables ending in the T200 cable entry, %d collisions" % (res.count, expected, cable_ends, len(real)))
for s in real: print("  COLLISION " + s)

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
