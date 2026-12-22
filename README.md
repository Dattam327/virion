# Virion v2

![Virion v2 hero render](renders/Virion_v2_hero.png)

Virion v2 is the design of a 1 m underwater vehicle: a 6061 pressure hull, acrylic dome, four Blue Robotics T200 thrusters and an ArduSub electronics stack, sized for 20 m working depth. It is laid out to run tethered first, with depth and heading hold from ArduSub; autonomous navigation is a later stage. The whole design is code: a parametric build spec generates the full assembly through [Fusion MCP](https://github.com/Dattam327/fusion-mcp), and a check script verifies and exports it.

## How it works

`scripts/build_virion_v2_1m.py` defines every part by coordinates: hull, seal glands, hole patterns, frame, thruster mounts and ballast. Run through Fusion MCP, it builds the assembly in a new Fusion document. `scripts/check_virion_v2_1m.py` then runs on that document: Fusion interference analysis on every body, mass, CG, displaced volume and CB from each body's volume and centroid (with its own density table), body volumes against hand calculations, and .f3d/STEP export. The hull shape was then run through an axisymmetric OpenFOAM model (`cfd/`), and the fairings it suggested were added back into the build script.

## Status

| Done (design and analysis) | Not done yet |
|---|---|
| Full assembly generated in Fusion from `scripts/build_virion_v2_1m.py` | Manufacturing and assembly |
| Interference, mass, CG/CB, volume checks and export (`scripts/check_virion_v2_1m.py`) | Vacuum leak test, 1.5x pressure test, pool trim |
| Pressure, seal, buoyancy, trim and drag hand calculations (`scripts/hand_calcs.py`) | Measured mass, buoyancy and drag to compare with these numbers |
| Axisymmetric hull CFD and the fairings it led to (`cfd/`) | 3D CFD with thrusters and skids |
| Bill of materials and a GD&T drawing of the rear end cap (`docs/`) | Drawings for the other machined parts |
| | Autonomy software: navigation needs a DVL or acoustic positioning, and none is in the design yet |

## Results

### At a glance

| | |
|---|---|
| Length | 975 mm (tail to dome tip) |
| Width / height | 423 mm across thrusters, 243 mm with skids |
| Pressure hull | 6061-T6 tube, 6 in ID, 1/8 in wall, 620 mm long, hard anodized |
| Seals | 2 radial AS568-256 O-rings plus an AS568-252 face seal at each end |
| Front | Cast acrylic hemispherical dome with camera opening |
| Fairings | Printed ASA nose ring and tapered collar and lip fairings, added after the CFD |
| Propulsion | 4x Blue Robotics T200: 2 aft (surge, yaw), 2 mid (heave, roll) |
| Electronics | Raspberry Pi + Navigator (ArduSub / BlueOS), Bar30 depth sensor, 4S 15.6 Ah battery, Ethernet tether |
| Design depth | 20 m working |
| Mass (calculated) | 19.7 kg dry, +0.11 kg buoyant in fresh water (+0.60 kg in sea water). Assumption range -0.58 to +0.43 kg, covered by trimming the lead |
| Trim (calculated) | CG directly under CB along the length (0.0 mm), BG 24.5 mm |

### Exploded view

![Virion v2 exploded view](renders/Virion_v2_exploded.png)

The rear end cap, flange and electronics sled slide out of the hull as one unit, and every penetrator sits on that one cap.

### Hand calculations at 20 m (0.2 MPa)

All of these come from `python3 scripts/hand_calcs.py`, which also prints the O-ring squeeze and fill, buoyancy and trim sensitivities, the drag build-up and a buoyancy uncertainty budget. It reads mass, displacement, CG and CB from `results/check_v2_1m.json`, the file the check script writes, so the hand calculations follow the model.

**Buoyancy margin.** +0.11 kg is 0.55% of the vehicle's mass, so it is smaller than the uncertainty in the estimate. With assumed ranges for the battery, wiring, electronics, tube wall, prints, lead and foam, plus estimated biases for screw shanks, adhesive, anodize and 25 °C pool water, the expected margin is -0.07 kg and the range is -0.58 to +0.43 kg. The design does not rely on the margin: the vehicle gets weighed once built and the 3.5 kg of lead is trimmed to suit (up to about 0.74 kg removed at the low end), then slid along the skids to re-level.

| Part | Check | Calculated | Margin |
|---|---|---|---|
| Hull tube | Hoop stress, P·D/2t | 5.0 MPa | about 55x on yield |
| Hull tube | Long-tube buckling, 2E/(1-ν²)·(t/D)³ | 1.31 MPa (about 130 m) | about 6.6x, governing case |
| Rear cap | Flat plate over the seal | 8.2 MPa | about 34x |
| Dome | Sphere buckling, 0.365E(t/R)² | 6.2 MPa | about 6x with a 0.2 knockdown |

Fusion's interference analysis finds 100 overlaps. The check script treats an overlap as expected only if it matches a named rule: an O-ring against its own gland or sealing face, at most 20% of the O-ring's volume (8 overlaps, largest 492 mm³, the designed squeeze of an uncompressed ring); two bodies of Blue Robotics' thruster model inside the same thruster (88); and each thruster cable entering its own thruster only, at most 600 mm³ (4, largest 423 mm³). Anything else is reported as a collision, and there are 0. The hull tube, lead bars and skids match their hand-calculated volumes (the skids differ by 0.36%, which is their two bolt holes).

### First-pass CFD

![CFD velocity field at 1 m/s](renders/Virion_v2_CFD_velocity_1ms.png)

An axisymmetric RANS model of the hull (OpenFOAM, k-omega SST) predicts **7.9 N of hull drag at 1 m/s** (2.0 N at 0.5 m/s, 17.8 N at 1.5 m/s), and a finer mesh changed it by 0.6%. The step where the dome meets its rim separates the flow along most of the tube. A nose ring tangent to the dome plus tapered collar fairings cut hull drag by 17% (7.9 N to 6.6 N), so both are now part of the design (the hero render shows them). With the thrusters, frame and skids added by hand estimate, the whole vehicle comes to about 27 N at 1 m/s before the fairings, so the 1.3 N they save is about 5% of total drag: the thrusters and frame, not the hull, dominate. That total is about a quarter of the two aft T200s' bollard thrust. Full method, limits and numbers: [docs/CFD.md](docs/CFD.md).

## Repo layout

```
docs/DESIGN_1m.md            full design write-up: parts, T200 mount, checks, design choices, open items
docs/DESIGN_compact.md       a smaller 0.5 m variant
docs/MCP_PROMPTS_compact.md  part-by-part Fusion MCP prompts for the compact variant
docs/CFD.md                  first-pass CFD: setup, drag results, faired variants, limits
cfd/                         mesh generator and OpenFOAM case for the hull CFD
scripts/build_virion_v2_1m.py       builds the full 1 m assembly in a new Fusion document
scripts/check_virion_v2_1m.py       interference, mass/CG/CB, hand-calc volume checks and export on the built model
scripts/hand_calcs.py               pressure, O-ring gland, buoyancy, trim and drag hand calculations
scripts/draw_end_cap.py             draws the VH-03 rear end cap drawing
scripts/build_virion_v2_compact.py  builds the 0.5 m variant
docs/BOM.md                  bill of materials with Blue Robotics list prices
docs/drawings/               VH-03 rear end cap drawing with GD&T (PDF, PNG)
renders/                     hero and exploded renders
vendor/README.md             where to get the Blue Robotics T200 CAD
```

## Build it

1. Install [Fusion MCP](https://github.com/Dattam327/fusion-mcp) and turn scripts on.
2. Optional: download the T200 STEP from Blue Robotics (see `vendor/README.md`) and set `T200_STEP` at the top of the script. Without it, simple thruster envelopes are used.
3. Through Fusion MCP, run `new_design`, then `run_script` with `scripts/build_virion_v2_1m.py` (timeout 300).
4. Then `run_script` with `scripts/check_virion_v2_1m.py` (timeout 300) to print the checks and export .f3d/STEP.

## Next steps

- Check the O-ring glands against the Parker O-Ring Handbook (ORD 5700) tables before machining. As modeled, the radial glands give 17% squeeze and 71% fill, and the face seal 28% squeeze and 81% fill, so the face groove is the one to look at first.
- Choose the penetrator model and battery (M10 penetrators and 1.15 kg battery assumed).
- FEA on the thruster arm plates under full T200 thrust, and collar clamp preload.
- Vacuum leak test, then a 1.5x pressure test, then pool trim.

## Credits

Blue Robotics T200 geometry comes from Blue Robotics' published CAD and is not redistributed here.
