"""Dimensioned drawing with GD&T for VH-03 Rear end cap (Virion v2, 1 m).

python3 scripts/draw_end_cap.py  ->  docs/drawings/VH-03_rear_end_cap.pdf and .png
Geometry matches build_virion_v2_1m.py (LIP_OD, CAP_T, BOLT_PCD, PEN_PCD, PEN_HOLE).
"""
import math, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Wedge

OD, T = 194.0, 12.0
BOLT_PCD, BOLT_N, BOLT_D = 175.0, 8, 5.5
PEN_PCD, PEN_N, PEN_D, PEN_PHASE = 100.0, 10, 10.2, 18.0
SEAL_IN, SEAL_OUT = 128.0, 146.0       # seal-contact annulus on datum A (face groove 132.9 to 142.4)

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "drawings")
os.makedirs(out, exist_ok=True)
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 7})
fig = plt.figure(figsize=(16.54, 11.69))          # A3 landscape
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 420); ax.set_ylim(0, 297); ax.axis("off")
K = "k"; LW = 0.6

def line(p, q, lw=LW, ls="-", c=K): ax.plot([p[0], q[0]], [p[1], q[1]], c=c, lw=lw, ls=ls)
def text(x, y, s, size=7, ha="left", va="center", **kw): ax.text(x, y, s, fontsize=size, ha=ha, va=va, **kw)
def arrow(p, q):
    ax.annotate("", xy=q, xytext=p, arrowprops=dict(arrowstyle="<|-|>", lw=0.5, mutation_scale=6, color=K))
def leader(p, q, s, size=7):
    ax.annotate(s, xy=p, xytext=q, fontsize=size, va="center",
                arrowprops=dict(arrowstyle="-|>", lw=0.5, mutation_scale=6, color=K))
def fcf(x, y, cells, h=5.0):
    """feature control frame: list of cell strings, drawn left to right from (x, y) bottom-left"""
    for s in cells:
        mmc = s.endswith(" (M)"); s = s[:-4] if mmc else s
        w = max(6.0, 1.55 * len(s) + 2.0) + (4.5 if mmc else 0)
        ax.add_patch(Rectangle((x, y), w, h, fill=False, lw=0.6))
        xm, ym = x + (w - (4.5 if mmc else 0)) / 2, y + h / 2
        if s == "POS":          # position symbol: circle with a cross
            ax.add_patch(Circle((xm, ym), 1.3, fill=False, lw=0.6))
            line((xm - 2.2, ym), (xm + 2.2, ym), lw=0.6); line((xm, ym - 2.2), (xm, ym + 2.2), lw=0.6)
        else:
            text(xm, ym, s, ha="center")
        if mmc:                 # MMC modifier: M in a circle
            ax.add_patch(Circle((x + w - 3.0, ym), 1.6, fill=False, lw=0.5)); text(x + w - 3.0, ym, "M", size=5.5, ha="center")
        x += w
    return x
def datum(x, y, letter):
    ax.add_patch(Rectangle((x - 2.5, y - 2.5), 5, 5, fill=False, lw=0.6)); text(x, y, letter, ha="center", weight="bold")

# border and title block
ax.add_patch(Rectangle((10, 10), 400, 277, fill=False, lw=1.0))
tb = [("PART", "VH-03 Rear end cap"), ("PROJECT", "Virion v2 (1 m underwater vehicle)"), ("MATERIAL", "6061-T6 plate, ASTM B209"),
      ("FINISH", "Hard anodize, MIL-A-8625 Type III, 25 µm"), ("UNITS / SCALE", "mm  /  1:1.25 on A3"),
      ("STANDARD", "ASME Y14.5-2018"), ("REV", "A  (design, 2026-12-22)")]
for i, (k, v) in enumerate(tb):
    y0 = 10 + 7 * i
    ax.add_patch(Rectangle((290, y0), 120, 7, fill=False, lw=0.6)); line((318, y0), (318, y0 + 7))
    text(292, y0 + 3.5, k, size=5.5); text(320, y0 + 3.5, v, size=7)

# ---------------- front view (on datum A face) ----------------
S = 0.8; cx, cy = 115, 165
def P(u, v): return (cx + S * u, cy + S * v)
ax.add_patch(Circle((cx, cy), S * OD / 2, fill=False, lw=1.0))
ax.add_patch(Wedge((cx, cy), S * SEAL_OUT / 2, 0, 360, width=S * (SEAL_OUT - SEAL_IN) / 2, facecolor="0.88", edgecolor="0.5", lw=0.4))
for r in (BOLT_PCD, PEN_PCD):
    ax.add_patch(Circle((cx, cy), S * r / 2, fill=False, lw=0.4, ls="-.", color="0.3"))
line(P(-OD / 2 - 8, 0), P(OD / 2 + 8, 0), lw=0.4, ls="-.", c="0.3"); line(P(0, -OD / 2 - 8), P(0, OD / 2 + 8), lw=0.4, ls="-.", c="0.3")
for i in range(BOLT_N):
    a = math.radians(360.0 * i / BOLT_N); ax.add_patch(Circle(P(BOLT_PCD / 2 * math.cos(a), BOLT_PCD / 2 * math.sin(a)), S * BOLT_D / 2, fill=False, lw=0.8))
for i in range(PEN_N):
    a = math.radians(PEN_PHASE + 360.0 * i / PEN_N); ax.add_patch(Circle(P(PEN_PCD / 2 * math.cos(a), PEN_PCD / 2 * math.sin(a)), S * PEN_D / 2, fill=False, lw=0.8))
text(cx, cy + S * OD / 2 + 14, "VIEW ON FACE A (inner, sealing face), looking aft. +Y (port) to the right, +Z up", size=8, ha="center", weight="bold")
# diameters
leader(P(OD / 2 * math.cos(math.radians(135)), OD / 2 * math.sin(math.radians(135))), P(-OD / 2 - 10, OD / 2 + 4), "Ø194 ±0.1", 8)
b0 = P(BOLT_PCD / 2 * math.cos(math.radians(45)), BOLT_PCD / 2 * math.sin(math.radians(45)))
leader(b0, (cx + 70, cy + 92), "8X Ø5.5 +0.12/0 THRU\nEQ SP ON Ø175 BSC, FIRST ON +Y (DATUM C)", 7)
fcf(cx + 70, cy + 80, ["POS", "Ø0.25 (M)", "A", "B"])
p0 = P(PEN_PCD / 2 * math.cos(math.radians(PEN_PHASE)), PEN_PCD / 2 * math.sin(math.radians(PEN_PHASE)))
leader(p0, (cx + 95, cy + 40), "10X Ø10.2 +0.10/0 THRU\nEQ SP 36° ON Ø100 BSC, 18° BSC FROM C", 7)
fcf(cx + 95, cy + 28, ["POS", "Ø0.10", "A", "B", "C"])
leader(P(0, -(SEAL_IN + SEAL_OUT) / 4), (cx + 70, cy - 70), "SEAL ZONE Ø128 TO Ø146 (shaded):\nRa 0.8 µm max, lay circular, no radial scratches", 7)
# datum C marker on first bolt hole
cpt = P(BOLT_PCD / 2, 0); line(cpt, (cpt[0] + 12, cpt[1] - 10)); datum(cpt[0] + 14, cpt[1] - 12, "C")
# angle note
leader(P(PEN_PCD / 2 * math.cos(math.radians(9)), PEN_PCD / 2 * math.sin(math.radians(9))), (cx + 40, cy - 25), "18° BSC", 7)
# datum B on OD
bpt = P(-OD / 2 * math.cos(math.radians(30)), -OD / 2 * math.sin(math.radians(30))); line(bpt, (bpt[0] - 14, bpt[1] - 10)); datum(bpt[0] - 16, bpt[1] - 12, "B")

# ---------------- section A-A ----------------
sx, sy = 325, 165          # centre of the section (thickness horizontal, diameter vertical)
TS = 2.0                   # thickness drawn at 2x for clarity
x0, x1 = sx - TS * T / 2, sx + TS * T / 2
def Y(v): return sy + S * v
ax.add_patch(Rectangle((x0, Y(-OD / 2)), x1 - x0, S * OD, fill=False, lw=1.0))
cuts = [(BOLT_PCD / 2, BOLT_D), (-BOLT_PCD / 2, BOLT_D), (PEN_PCD / 2, PEN_D), (-PEN_PCD / 2, PEN_D)]
segs = sorted([(-OD / 2, None)] + [(c - d / 2, c + d / 2) for c, d in cuts] + [(OD / 2, None)], key=lambda s: s[0])
edges = [-OD / 2] + sorted([v for c, d in cuts for v in (c - d / 2, c + d / 2)]) + [OD / 2]
for i in range(0, len(edges) - 1, 2):
    lo, hi = edges[i], edges[i + 1]
    ax.add_patch(Rectangle((x0, Y(lo)), x1 - x0, S * (hi - lo), facecolor="none", edgecolor=K, hatch="////", lw=0.6))
for c, d in cuts:
    line((x0 - 3, Y(c)), (x1 + 3, Y(c)), lw=0.3, ls="-.", c="0.3")
line((sx, Y(-OD / 2 - 6)), (sx, Y(OD / 2 + 6)), lw=0.3, ls="-.", c="0.3")
text(sx, Y(OD / 2) + 14, "SECTION A-A on the Z axis (top and bottom bolt holes and penetrators), thickness 2:1", size=8, ha="center", weight="bold")
text(x0 - 2, Y(OD / 2) + 5, "A (inner face)", size=7, ha="right")
text(x1 + 2, Y(OD / 2) + 5, "outer face", size=7)
# thickness dim
arrow((x0, Y(-OD / 2) - 8), (x1, Y(-OD / 2) - 8)); line((x0, Y(-OD / 2)), (x0, Y(-OD / 2) - 10), lw=0.3); line((x1, Y(-OD / 2)), (x1, Y(-OD / 2) - 10), lw=0.3)
text(sx, Y(-OD / 2) - 12, "12 ±0.1", size=8, ha="center")
# datum A on inner face
line((x0, Y(-60)), (x0 - 12, Y(-60))); datum(x0 - 15, Y(-60), "A")
fcf(x0 - 52, Y(-75), ["⏥", "0.03"])
text(x0 - 52, Y(-75) - 4, "FLATNESS OF A", size=6)
fcf(x1 + 6, Y(-60), ["∥", "0.05", "A"])
text(x1 + 6, Y(-60) - 4, "OUTER FACE", size=6)
fcf(x1 + 6, Y(OD / 2) - 14, ["⊥", "0.10", "A"])
text(x1 + 6, Y(OD / 2) - 18, "OD (DATUM B) TO A", size=6)
leader((x1, Y(PEN_PCD / 2)), (x1 + 6, Y(PEN_PCD / 2) + 12), "OUTER FACE, Ø22 AROUND EACH Ø10.2:\nRa 0.8 µm, penetrator O-ring seat", 6.5)

# ---------------- notes ----------------
notes = ["NOTES",
         "1. Interpret per ASME Y14.5-2018. Unless otherwise stated: linear ±0.2, angular ±0.5°, Ra 3.2 µm.",
         "2. Datum A is the inner face that seats on the rear flange lip and closes the AS568-252 face seal.",
         "3. Finish the seal zone and penetrator seats before anodize. Anodize thickness is included in all sizes.",
         "4. Break all edges 0.2 to 0.5 except the seal zone; no burrs in the Ø10.2 holes (penetrator O-rings).",
         "5. Ø10.2 holes suit M10 bulkhead penetrators (10 in use: 4 thrusters, tether, Bar30, vent, 3 spare).",
         "6. Inspect: flatness of A and seal-zone Ra on 100%; hole positions by CMM on first article.",
         "7. Calculated stress at 20 m (0.2 MPa), simply supported at the seal: 8.2 MPa, about 34x on yield."]
for i, s in enumerate(notes):
    text(20, 70 - 6.5 * i, s, size=7.5 if i else 8.5, weight="bold" if i == 0 else "normal")

fig.savefig(os.path.join(out, "VH-03_rear_end_cap.pdf"))
fig.savefig(os.path.join(out, "VH-03_rear_end_cap.png"), dpi=150)
print("wrote", out)
