# Virion v2 (1 m): design package

A 1 m underwater vehicle design generated in Autodesk Fusion through [Fusion MCP](https://github.com/Dattam327/fusion-mcp). Ratings below are design targets and hand-calculated values. This is a new design from 2026-12-22, separate from the original Virion that started in June 2025.

Files:
- Renders: `../renders/Virion_v2_hero.png`, `../renders/Virion_v2_exploded.png`
- Rebuild script: `../scripts/build_virion_v2_1m.py`. Run it with Fusion MCP `run_script`. It uses Blue Robotics' T200 STEP if you download it (see `../vendor/README.md`), otherwise simple thruster envelopes

Axes: X forward (dome at +X), Y port, Z up. Units: mm.

## 1. Requirements (design targets)

| Item | Target | Design result |
|---|---|---|
| Length | about 1 m | 975 mm (tail x = -250 to dome tip x = 724.5) |
| Width / height | | 423 mm across thrusters, 243 mm tall including skids |
| Design depth | 20 m working (2 bar gauge) | Calculated margins in section 4 |
| Mass | under 20 kg | 19.7 kg dry (estimate) |
| Buoyancy | slightly positive, fails safe | +0.11 kg in fresh water (assumption range -0.58 to +0.43 kg, see below). +0.60 kg in sea water, so add about 0.55 kg of lead to get back to about +0.1 kg |
| Trim | CG directly below CB | CG directly under CB along the length (0.0 mm) after moving the lead 5 mm forward. BG = 24.5 mm |
| Control | depth, heading, surge | 4x T200: 2 aft horizontal (surge, yaw) and 2 mid vertical (heave, roll) |
| Service | open the hull in minutes | The rear cap, flange and electronics sled slide out as one unit |

## 2. Parts

| ID | Part | Material | Key features |
|---|---|---|---|
| VH-01 | Hull tube | 6061-T6, hard anodized | ID 152.4 (6 in), wall 3.175 (1/8 in), 620 long. Bore the ends to Ra 0.8 µm for the O-rings |
| VH-02 | Flanges (2) | 6061-T6 | Plug Ø152.2 x 28 with 2 radial AS568-256 O-rings. Lip Ø194 x 12 with an AS568-252 face seal. 8x M5 on PCD 175. Rear only: 4 blind radial M4 holes for the fairing and 2x M8 sockets for the sled rods |
| VH-03 | Rear end cap | 6061-T6, 12 mm | 8x M5. 10x M10 penetrators on PCD 100: 4 thrusters, tether, Bar30, vent, 3 spare |
| VH-04 | Front dome | Cast acrylic | Hemisphere R82.5 x 6 mm, integral Ø194 x 10 rim, Ø120 camera opening |
| VF-01 | Hull collars (2) | 6061, black anodized | Split clamp ring with an M5 clamp bolt, side pads for the thruster arms and a keel pad for the skids. At x = 50 and 280 |
| VF-02/03 | Thruster arms (4) | 6061, 10 mm, black anodized | Bolt to the collar pads with 4x M5 countersunk screws. The T200 bolts to the outer face |
| VF-04 | Skid rails (2) | HDPE | 670 x 20 x 25 (x = 10 to 680). They protect the dome and carry the ballast |
| VF-05 | Lead ballast (2) | Lead | 250 x 31 x 20, about 1.76 kg each, slides along the skids for trim |
| VF-06 | Tail fairing | ASA (printed) | Flooded cone with cable slots and flood holes. Held by 4 radial M4 screws |
| VF-07 | Nose fairing ring | ASA (printed) | Tangent from the Ø194 rim onto the dome (r 70 to 97), leaves the Ø120 camera opening clear. 8x Ø10 access holes over the dome screws |
| VF-08 | Collar and lip fairings (5) | ASA (printed) | 20° ramps ahead of and behind both collars and the flange lips, sitting on the tube with a 0.25 mm gap |
| — | Syntactic foam trim block | Syntactic foam, about 0.4 g/cm³ | Top half of the tail, 420 cm³. Lifts the tail and raises the CB |
| VE-01-03 | Electronics sled | 6061 plate, SS316 rods, PETG nose ring | Slides out with the rear cap |
| VC-01 | Cables | | Routed from the penetrators, out through the fairing slots, to the thrusters. Tether exits through the tail |

**T200 mount (from Blue Robotics' own STEP file and drawing):** 4x M3x0.5 threaded inserts, 6 mm deep, on a **19 mm diamond**, at ±9.5 mm along and across the thrust axis, plus a centre M6x1.0 that is 8 mm deep. The mounting face is **49.0 mm from the thrust axis**, and the body is Ø97.3 x 113.4 mm. The arm plates carry exactly this pattern.

**Bought parts:** 4x Blue Robotics T200 with ESCs, Raspberry Pi + Navigator (IMU, compass, barometer, running ArduSub/BlueOS), Bar30 depth sensor, 4S 15.6 Ah battery, leak sensor, camera, Ethernet tether, M10 penetrators, vent plug, O-rings, SS316 screws.

## 3. Checks in Fusion (2026-12-22)
- **Interference analysis** (`scripts/check_virion_v2_1m.py`): Fusion's interference analysis finds 100 overlaps. The check script treats an overlap as expected only if it matches a named rule: an O-ring against its own gland or sealing face, at most 20% of the O-ring's volume (8 overlaps, largest 492 mm³, the designed squeeze of an uncompressed ring); two bodies of Blue Robotics' thruster model inside the same thruster (88); and each thruster cable entering its own thruster only, at most 600 mm³ (4, largest 423 mm³). Anything else is reported as a collision, and there are 0.
- **Mass and balance** (`scripts/check_virion_v2_1m.py`): mass from each body's volume and centroid with the script's density table (6061 2.70, lead 11.34, HDPE 0.95, ASA 1.07, PETG 1.27, syntactic foam 0.40 g/cm³), plus fixed estimates for bought parts (battery 1.15 kg, Pi + Navigator 0.10 kg, ESCs 0.12 kg, wiring 0.30 kg, each T200 344 g in air and 188 cm³ displaced). Displaced volume is the sealed hull envelope (14.81 L) plus every external part. Result: 19.68 kg against 19.79 L, so +0.11 kg in fresh water. CG and CB both at x 301.3 mm, BG 24.5 mm. The script writes these to `../results/check_v2_1m.json`, which `../scripts/hand_calcs.py` reads.
- **Buoyancy uncertainty** (`scripts/hand_calcs.py`, section 5; every range is an assumption): battery ±150 g (not chosen), wiring ±100 g, other electronics ±20%, tube wall ±5% (±130 g), prints ±5% (±64 g), lead ±2%, foam ±0.05 g/cm³; biases +70 g screw shanks (only heads are modeled), +30 g adhesive and sealant, +20 g anodize, and +59 g from 25 °C pool water (0.997 g/cm³). Expected margin -71 g; range -576 to +434 g (biases ± 2 × root-sum-square, each range taken as one standard deviation). The +108 g margin does not cover that, so the plan is to weigh the built vehicle and trim the lead: removing about 0.74 kg of the 3.5 kg covers the low end with +100 g left, and the bars then slide to re-level. Before the last lead move the CG was 0.8 mm aft of the CB (about 2° nose-up); moving both lead bars 5 mm forward (x 420 to 670) levels it.
- **Volumes against hand calculations:** hull tube 962.11 cm³ both ways, lead bars 155.00 cm³, skids 333.8 against 335.0 cm³ (the two M5 holes).

## 4. Pressure calculations (hand calcs at 20 m, 0.2 MPa)

Reproduced by `python3 ../scripts/hand_calcs.py`.

| Part | Check | Result | Margin |
|---|---|---|---|
| Hull tube | Hoop stress P·D/2t | 5.0 MPa (6061-T6 yields at 276) | about 55x |
| Hull tube | Long-tube buckling 2E/(1-ν²)·(t/D)³ | 1.31 MPa, about 130 m | **about 6.6x**. This is the governing case |
| Rear cap | Flat plate over the seal | 8.2 MPa | about 34x |
| Dome | Sphere buckling 0.365E(t/R)² | 6.2 MPa | about 30x before knockdown, about 6x with a 0.2 knockdown |

## 5. Design choices to explain
1. **Aluminum tube, not acrylic.** At 1 m an acrylic tube gets heavy and fragile. A 1/8 in 6061 wall gives about 6.6x on buckling, and buckling is the case that sets the wall.
2. **Two radial O-rings plus a face seal at each end.** The radial seals are redundant. The face seal is sized so that external pressure pushes the ring onto the groove ID.
3. **Everything leaves through one cap.** The rear cap, flange and sled come out together, and all penetrators sit on one face, which keeps leak points in one place for inspection.
4. **The thrusters mount straight onto arm plates** using the T200's own pattern and its 49 mm face-to-axis offset, so no adapters are needed. The vertical pair sits near the CB, so heave doesn't pitch the vehicle.
5. **Trim is designed in, not fixed in the pool.** The first mass pass put the CG 55 mm aft of the CB with BG only about 24 mm, which would have pitched it steeply nose-up (atan(55/24) is roughly 65°, though that small-offset estimate overstates large angles). Moving the battery and lead forward and adding tail foam brought it to within 1 mm, and a final 5 mm lead move levels it. Sensitivities from `scripts/hand_calcs.py`: sliding the lead 5.6 mm moves the CG 1 mm, and a battery 300 g heavier than assumed would leave the vehicle 0.19 kg negative in fresh water, so the lead would come down by that much. Sliding the lead along the skids handles fine trim.
6. **What it can't do yet:** navigate on its own. GPS doesn't work underwater, so long-range autonomy needs a DVL or acoustic positioning. Pool tests use the tether.
7. **Test plan before any depth claim:** a vacuum leak test through the vent at -0.5 bar for 15 min, then a pressure test to 1.5x (30 m equivalent), then pool trim and depth and heading hold.

8. **Fairings from the CFD.** A first-pass axisymmetric CFD of the hull ([CFD.md](CFD.md)) showed the step from the dome up to the Ø194 rim separating the flow along most of the tube. A printed nose ring tangent to the dome plus 20° ramps on the collars and lips cut predicted hull drag from 7.9 N to 6.6 N at 1 m/s (17%). The ramps alone only gave 5%, so the nose ring does most of the work. For the whole vehicle (about 27 N at 1 m/s with hand-estimated thruster, frame and skid drag) the saving is about 5%, so the next drag target is the mid thrusters, which sit side-on to the flow.

## 6. Open items
- Verify O-ring glands (AS568-256 radial, -252 face) against the Parker ORD 5700 tables before machining. As modeled: radial gland depth 2.92 mm (17% squeeze, 71% fill); face groove 2.54 x 4.75 mm (28% squeeze, 81% fill). The face groove is the tighter of the two.
- Drawings for the other machined parts (VH-03 rear end cap is done: `drawings/VH-03_rear_end_cap.pdf`). Bill of materials: [BOM.md](BOM.md).
- Pick the actual penetrator model (M10 assumed) and the battery (1.15 kg assumed).
- Collar clamp preload, and an FEA check of the arm plates under full T200 thrust.
- Fairing retention: the collar and lip fairings are split rings; pick bonded or clip retention. Run the CFD again in 3D with the thrusters and skids.
