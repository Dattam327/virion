"""Virion v2 (1 m): hand calculations behind the numbers in the README and docs/DESIGN_1m.md.

Plain Python, no Fusion needed:  python3 scripts/hand_calcs.py
Inputs are the design dimensions from build_virion_v2_1m.py and the results file written by
check_virion_v2_1m.py (results/check_v2_1m.json: mass, displaced volume, CG, CB, lead mass).
Pass another results file as the first argument. Everything here is calculated, not measured.
"""
import json, math, os, sys

G = 9.81
# ---------------- inputs ----------------
DEPTH_M = 20.0
RHO_FRESH, RHO_SEA = 1000.0, 1025.0        # kg/m3
P = 0.2                                    # MPa gauge at 20 m (rho*g*h = 0.196, rounded up)

E_AL, NU_AL, SY_AL = 68.9e3, 0.33, 276.0   # 6061-T6, MPa
E_PMMA = 3.2e3                             # cast acrylic, MPa
TUBE_ID, TUBE_OD = 152.4, 158.75           # mm
CAP_T, FACE_SEAL_ID, FACE_SEAL_W = 12.0, 132.94, 4.75
DOME_R, DOME_T = 82.5, 6.0
KNOCKDOWN = 0.2                            # imperfection knockdown on classical sphere buckling

# O-ring glands as modeled (AS568, cross-section 3.53 mm = 0.139 in)
CS = 3.53
BORE, RAD_GROOVE_D, RAD_GROOVE_W = 152.4, 146.56, 4.75     # -256 radial, on the flange plug
FACE_DEPTH, FACE_W = 2.54, 4.75                            # -252 face seal

# from check_virion_v2_1m.py, read from its results file so the numbers follow the model
RESULTS = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "check_v2_1m.json")
with open(RESULTS) as f:
    R = json.load(f)
MASS_G, DISP_CM3 = R["mass_g"], R["displaced_cm3"]
(CG_X, _, CG_Z), (CB_X, _, CB_Z) = R["cg_mm"], R["cb_mm"]
LEAD_G = R["lead_g"]

# drag (docs/CFD.md)
U = 1.0
HULL_CFD_N, HULL_FAIRED_N = 7.90, 6.56     # axisymmetric RANS, hull only
FRONTAL_M2, WETTED_M2, LENGTH_M, NU_W = 0.032, 0.55, 0.975, 1.0e-6
APPENDAGE_CDA = {"mid T200 pair (side-on)": 0.0176, "aft T200 pair": 0.0074,
                 "skids, ballast, keel pads": 0.0070, "arms and pads": 0.0040}   # m2, Hoerner-style
T200_BOLLARD_N = 51.5                      # per thruster, 16 V, Blue Robotics data

def row(name, val, note=""):
    print("  %-46s %12s  %s" % (name, val, note))

print("Model results: %s (document %s v%s, %s)" % (os.path.relpath(RESULTS), R["document"], R["document_version"], R["generated"]))
if R["interference"]["collisions"]:
    print("WARNING: the check found %d collisions" % len(R["interference"]["collisions"]))
print("Design pressure at %.0f m: %.2f MPa gauge" % (DEPTH_M, P))

print("\n1. Pressure hull")
t = (TUBE_OD - TUBE_ID) / 2; Dm = (TUBE_OD + TUBE_ID) / 2
hoop = P * TUBE_OD / (2 * t)
row("hoop stress P*Do/2t", "%.1f MPa" % hoop, "margin on yield %.0fx" % (SY_AL / hoop))
pcr = 2 * E_AL / (1 - NU_AL ** 2) * (t / Dm) ** 3
row("long-tube buckling 2E/(1-v^2)*(t/Dm)^3", "%.2f MPa" % pcr, "%.1fx, about %.0f m" % (pcr / P, pcr * 1e6 / (RHO_FRESH * G)))
a = FACE_SEAL_ID / 2 + FACE_SEAL_W / 2      # load radius: face seal mean radius
cap = 3 * (3 + NU_AL) / 8 * P * a ** 2 / CAP_T ** 2
row("rear cap, simply supported plate at seal", "%.1f MPa" % cap, "margin on yield %.0fx" % (SY_AL / cap))
dome = 0.365 * E_PMMA * (DOME_T / DOME_R) ** 2
row("dome buckling 0.365E(t/R)^2", "%.1f MPa" % dome, "%.0fx, %.0fx with %.1f knockdown" % (dome / P, dome * KNOCKDOWN / P, KNOCKDOWN))

print("\n2. O-ring glands as modeled (compare with Parker ORD 5700 before machining)")
rad_depth = (BORE - RAD_GROOVE_D) / 2
row("radial -256: gland depth", "%.2f mm" % rad_depth, "squeeze %.0f%%" % (100 * (CS - rad_depth) / CS))
row("radial -256: groove fill", "%.0f%%" % (100 * math.pi / 4 * CS ** 2 / (rad_depth * RAD_GROOVE_W)))
row("face -252: groove depth", "%.2f mm" % FACE_DEPTH, "squeeze %.0f%%" % (100 * (CS - FACE_DEPTH) / CS))
row("face -252: groove fill", "%.0f%%" % (100 * math.pi / 4 * CS ** 2 / (FACE_DEPTH * FACE_W)))

print("\n3. Buoyancy and trim")
for name, rho in (("fresh", RHO_FRESH), ("sea", RHO_SEA)):
    net = DISP_CM3 * rho / 1000.0 - MASS_G
    row("net buoyancy, %s water" % name, "%+.0f g" % net)
net_sea = DISP_CM3 * RHO_SEA / 1000.0 - MASS_G
extra = (net_sea - 100.0) / (1 - RHO_SEA / 11340.0)
row("extra lead for +100 g in sea water", "%.0f g" % extra)
bg = CB_Z - CG_Z
row("BG (CB above CG)", "%.1f mm" % bg)
row("CG - CB along x", "%+.1f mm" % (CG_X - CB_X), "pitch %.1f deg" % math.degrees(math.atan2(CG_X - CB_X, bg)))
row("lead slide per 1 mm of CG shift", "%.1f mm" % (MASS_G / LEAD_G))
row("pitch per 100 g moved 100 mm", "%.1f deg" % math.degrees(math.atan2(100 * 100 / MASS_G, bg)))
row("battery +300 g at same x: net fresh", "%+.0f g" % (DISP_CM3 - MASS_G - 300))

print("\n4. Drag at %.1f m/s" % U)
q = 0.5 * RHO_FRESH * U ** 2
row("hull Cd from CFD (on frontal area)", "%.2f" % (HULL_CFD_N / (q * FRONTAL_M2)))
row("hull, Cd 0.3 to 0.5 hand range", "%.1f to %.1f N" % (0.3 * q * FRONTAL_M2, 0.5 * q * FRONTAL_M2))
Re = U * LENGTH_M / NU_W
cf = 0.075 / (math.log10(Re) - 2) ** 2
fric = cf * q * WETTED_M2
row("ITTC-57 friction allowance", "%.1f N" % fric, "Re %.1e, Cf %.4f" % (Re, cf))
app = sum(APPENDAGE_CDA.values()) * q
for k, v in APPENDAGE_CDA.items():
    row("  " + k, "%.1f N" % (v * q))
total = HULL_CFD_N + fric + app
row("whole vehicle before fairings", "%.1f N" % total, "%.0f%% of 2x T200 bollard" % (100 * total / (2 * T200_BOLLARD_N)))
save = HULL_CFD_N - HULL_FAIRED_N
row("fairing saving", "%.2f N" % save, "%.0f%% of hull, %.0f%% of whole vehicle" % (100 * save / HULL_CFD_N, 100 * save / total))

print("\n5. Buoyancy uncertainty budget (fresh water). Every range below is an ASSUMPTION, not a measurement")
# (item, bias g: + makes the vehicle heavier, +/- range g, basis)
BUDGET = [
    ("battery (not chosen; 1150 g assumed)",          0, 150, "assumed +/-150 g across 4S ~15 Ah packs"),
    ("wiring allowance (300 g assumed)",             0, 100, "assumed +/-100 g"),
    ("bought electronics: Pi, ESCs, camera, boards", 0, 0.2 * 290, "assumed +/-20% of 290 g"),
    ("screw shanks, washers (only heads modeled)",   70, 20, "32 M5 shanks about 2.2 g each, estimated"),
    ("adhesive, sealant, grease, heat shrink",       30, 30, "assumed"),
    ("hard anodize build-up",                        20, 20, "assumed, about 1 m2 at 25 um"),
    ("hull tube wall tolerance",                     0, 0.05 * 962.1 * 2.70, "assumed +/-5% wall on 2.60 kg tube"),
    ("printed ASA density (solid assumed)",          0, 0.05 * 1.07 * 1190, "assumed +/-5% on about 1.2 kg of prints"),
    ("lead bar size and density",                    0, 0.02 * LEAD_G, "assumed +/-2%"),
    ("syntactic foam density (0.40 assumed)",        0, 0.05 * 420, "assumed +/-0.05 g/cm3 on 420 cm3"),
    ("pool water at 25 C (0.997 g/cm3, not 1.000)",  0.003 * DISP_CM3, 0, "density of water at 25 C"),
]
net = DISP_CM3 - MASS_G
bias = sum(b for _, b, _, _ in BUDGET)
rss = math.sqrt(sum(r * r for _, _, r, _ in BUDGET))
for name, b, r, basis in BUDGET:
    print("  %-46s bias %+5.0f g  range +/-%4.0f g  (%s)" % (name, b, r, basis))
low, high = net - bias - 2 * rss, net - bias + 2 * rss
row("calculated margin (model)", "%+.0f g" % net)
row("expected margin after biases", "%+.0f g" % (net - bias))
row("range: biases +/- 2 x RSS (ranges as 1 sigma)", "%+.0f to %+.0f g" % (low, high))
if low < 0:
    shave = (100.0 - low) / (1 - RHO_FRESH / 11340.0)
    print("  The +%.0f g margin does not cover this. The lead is the adjustment: weigh the built vehicle,\n"
          "  then remove lead to suit (each gram removed adds %.2f g of buoyancy). Covering the low end\n"
          "  with +100 g left over takes about %.0f g out of the %.0f g of lead, then slide the bars to re-level.\n"
          "  At the high end, add lead instead; sea water needs about 0.55 kg more lead anyway."
          % (net, 1 - RHO_FRESH / 11340.0, shave, LEAD_G))
