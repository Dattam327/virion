# Virion v2: compact underwater vehicle design package

A smaller 0.5 m variant of Virion v2, designed in Fusion.
Date: 2026-12-22. Units: mm. Axes: X forward (bow at +X), Y port, Z up. The rear end cap is at x = -20 and the window is at x = 422.

## 1. Requirements

| # | Requirement | Value | Why |
|---|---|---|---|
| R1 | Depth rating | 20 m working (2 bar gauge), 30 m test (3 bar) | v1 was designed for 2 bar. This keeps the same working rating with a 1.5x test margin |
| R2 | Size | about 0.5 m long, 0.38 m wide, 0.17 m tall | Fits in a car trunk and in a pool lane. One person can carry it |
| R3 | Mass | under 8 kg dry | One person can lift it out of the pool |
| R4 | Buoyancy | +50 to +100 g (floats slightly) | If power dies it comes back up |
| R5 | Control | hold depth and heading, drive forward, turn | Enough for a first pool test |
| R6 | Endurance | 30 min or more of pool testing | 4S 5.2 Ah pack |
| R7 | Service | electronics slide out with the rear cap | Opening the hull and resealing it takes minutes |
| R8 | Comms | Ethernet tether for pool tests | GPS and radio don't work underwater. A tether is the simplest reliable link |

## 2. Architecture

- **Pressure hull:** a 4 in cast acrylic tube (ID 101.6 mm, OD 114.3 mm, 400 mm long) with an aluminum flange at each end. Each flange has 2 radial O-rings into the tube. The end cap and the window bolt to the flanges over a face O-ring.
- **Frame:** two 1/4 in HDPE side plates. Four 1/2 in HDPE saddles clamp the tube between them. HDPE is cheap, easy to machine, and about neutrally buoyant in water.
- **Propulsion (4x Blue Robotics T200):** 2 horizontal thrusters at the stern drive forward and steer by differential thrust (yaw). 2 vertical thrusters sit at mid-length, near the centre of buoyancy, and handle heave (depth) plus roll. Pitch and roll stay stable passively because the CG sits below the CB.
- **Electronics:** a Raspberry Pi with a Blue Robotics Navigator flight-controller board (IMU, magnetometer and barometer), running ArduSub on BlueOS (Linux). Also 4x Basic ESC, a Bar30 depth sensor through the end cap, and an Ethernet tether.
- **Power:** a 4S LiPo, 5200 mAh, about 138 x 46 x 37 mm, strapped under the electronics tray.

## 3. Parts you design (built by `../scripts/build_virion_v2_compact.py`)

| Part | Name | Qty | Material | Key dimensions | How it's made |
|---|---|---|---|---|---|
| VH-01 | Hull tube | 1 | Cast acrylic | ID 101.6, OD 114.3, L 400 | Buy, cut to length, chamfer the inside edge 1 mm x 15° so the O-rings slide in |
| VH-02 | Flange (rear and front) | 2 | 6061-T6 | Lip Ø126 x 10. Plug Ø101.4 x 24. Bore Ø80. 2 radial grooves Ø95.76 x 4.75 wide, 4 and 14 mm from the lip. Face groove ID 85.3, 4.75 wide, 2.54 deep. 6x M4 tapped 8 deep on PCD 112. Rear only: 2x M3 tapped in the plug inner face at (y ±18, z -39) | Lathe and drill |
| VH-03 | Rear end cap | 1 | 6061-T6 | Ø126 x 10. 6x Ø4.5 on PCD 112. 8x Ø10.2 penetrator holes on PCD 56, rotated 22.5° | Lathe or waterjet, then drill |
| VH-04 | Front window | 1 | Cast acrylic | Ø126 x 12. 6x Ø4.5 on PCD 112 | Laser or mill. Polish the edges |
| VF-01 | Side plate (port and starboard) | 2 | HDPE 1/4 in | 500 x 170, R15 corners. 8x Ø5.5 saddle-bolt holes. 2x Ø50 lightening holes at x 130 and 270. Handle slot 100 x 18. 2 rows of 9 ballast holes (Ø5.5 at z ±78). 2 thruster patterns of 4 holes | CNC router or a jigsaw with a printed template |
| VF-02 | Hull saddle (top and bottom, front and rear) | 4 | HDPE 1/2 in | 140 x 85 x 12.7, Ø118.4 half-bore (tube plus 2 mm neoprene liner). 2x M5 tapped 12 deep in each end | CNC router or bandsaw, then drill and tap |
| VF-03 | Thruster spacer | 4 | HDPE 1/2 in | 50 x 50 x 10, 4 holes matching the T200 | Saw and drill |
| VE-01 | Electronics tray | 1 | 6061 3 mm (or printed PETG) | 300 x 98. Pi holes 58 x 49 (M2.5). 10 strap slots. 2x Ø3.4 mount holes | Waterjet, laser or 3D print |
| VE-02 | Tray bracket | 1 | 6061 3 mm | L shape, 50 wide, joins the tray to the rear flange | Bend or print |

Bodies named REF_* in the model are clearance boxes for bought parts. Swap in the vendors' STEP files before you finalize.

**Verify before you cut anything:**
1. ~~T200 hole pattern~~ **Done 2026-12-22 from the vendor STEP:** 4x M3x0.5 (6 mm deep inserts) on a 19 mm diamond, at ±9.5 mm along and across the thrust axis, plus a centre M6x1.0 (8 mm). The mounting face is 49.0 mm from the thrust axis. Body is Ø97.3 x 113.4 mm.
2. **O-ring sizes and gland dimensions** against the Parker O-Ring Handbook (ORD 5700): radial AS568-240, face AS568-237.
3. **Penetrator hole size** for the penetrators you buy. M10 is shown.

## 4. Bought parts (BOM)

| Item | Qty | Notes |
|---|---|---|
| Blue Robotics T200 thruster | 4 | About 344 g in air, 156 g in water (check the datasheet) |
| Basic ESC (or equivalent) | 4 | |
| Raspberry Pi 4/5 + Navigator board | 1 | Runs BlueOS / ArduSub |
| Bar30 depth/pressure sensor | 1 | Goes through one penetrator hole |
| 4S LiPo, 5200 mAh | 1 | Under 46 x 37 mm cross-section |
| Cable penetrators, M10 | 6 | 4 thrusters, 1 tether, 1 spare. A Bar30 uses one hole and the vent plug uses one |
| Vent plug | 1 | For leak-checking with a vacuum pump |
| O-rings AS568-240 (Buna-N 70A) | 4 + spares | Radial, 2 per flange |
| O-rings AS568-237 | 2 + spares | Face seals |
| Ethernet tether + strain relief | 1 | Pool use |
| Neoprene sheet, 2 mm | 1 | Saddle liner |
| SS316 M4 x 16 cap screws | 12 | Cap and window |
| SS316 M5 x 20 cap screws | 16 + 18 | Saddles, ballast and foam |
| Lead trim weights | about 300 g | Bolt to the bottom ballast row |
| Silicone grease, leak sensor | 1 each | |

## 5. Checks (hand calcs, run 2026-12-22)

**Hull stress at 3 bar test pressure** (0.3 MPa, 1.5x the working rating):
- Tube hoop stress, thin-wall at OD, at 2 bar: **1.8 MPa**. Cast acrylic yields at about 70 MPa.
- Long-tube buckling: Pcr = 2E/(1-ν²)·(t/Dm)³ with E = 3 GPa, ν = 0.37. That gives **1.41 MPa (about 140 m)**, so the margin is **about 7x** over 20 m.
- Rear cap, 10 mm 6061, simply supported over the Ø85 seal: **4.5 MPa** at 2 bar against a 276 MPa yield. The 10 mm thickness is set by penetrator thread engagement, not by strength.
- Front window, 12 mm acrylic: **3.2 MPa**, about 22x margin.

**Buoyancy and mass (fresh water, estimates):**

| Item | Mass (kg) | Displaced (L) | In-water (kg, + floats) |
|---|---|---|---|
| Sealed hull (tube, flanges, cap, window) | 2.25 | 4.63 | |
| Inside the hull (battery 0.55, Pi+Navigator 0.10, ESCs 0.08, tray+bracket 0.29, wiring 0.20, penetrators+screws 0.12) | 1.34 | | |
| **Hull subtotal** | 3.59 | 4.63 | **+1.04** |
| 4x T200 | 1.38 | | -0.62 |
| HDPE plates, saddles, spacers | 1.36 | 1.43 | +0.07 |
| Screws, Bar30, tether gland | 0.20 | | -0.13 |
| **Before ballast** | 6.5 | | **+0.36** |
| Lead trim, bottom row | 0.30 | 0.03 | -0.27 |
| **Total** | **about 6.8** | | **about +0.09 (floats slightly)** |

**Stability:** the battery (centre at z ≈ -25) and the lead (z = -78) are low, and the hull volume is centred at z = 0. The CG ends up a few mm below the CB, so the vehicle rights itself in roll and pitch. Trim fore and aft in the pool by moving lead along the 9-hole row. If it rolls too slowly, add foam to the top row.

Verify in Fusion: after building, run `get_body_properties` on each body with materials assigned (acrylic 1.19, 6061 2.70, HDPE 0.95 g/cm³). Then compare the assembly centre of mass with the hull centroid (x ≈ 200, z = 0).

## 6. Design choices you should be able to explain

1. **Why a stock tube with custom flanges?** Custom seals are where leaks and delays come from. A standard 4 in tube with Parker-sized glands is a known-good sealing surface. Two radial O-rings per flange give redundancy, and the face seal is sized so external pressure pushes the ring against the groove ID.
2. **Why electronics on the rear cap?** You open the hull by pulling one end. The tray, Pi, ESCs and battery come out together and the wiring stays connected.
3. **Why 4 thrusters, not 6 or 8?** The first goal is depth hold plus heading hold. 2 vertical and 2 horizontal thrusters cover heave, yaw and surge. Passive stability (CG below CB) handles pitch and roll, which means fewer parts, less power and simpler tuning. Add lateral thrusters in v3 if station-keeping needs them.
4. **Why vertical thrusters near the CB?** Thrust there changes depth without pitching the nose.
5. **Why HDPE?** It's near-neutral in water, easy to machine, won't corrode, and absorbs knocks against the pool wall.
6. **Why slightly positive buoyancy?** It fails safe. A dead vehicle floats to the surface.
7. **Why a tether?** GPS doesn't work underwater and radio dies within centimetres. For pool testing, Ethernet gives live video, logs and a kill switch. Untethered autonomy (DVL or acoustic positioning) is the expensive next step.
8. **What would you test first?** A dry vacuum leak test through the vent plug: pull about -0.5 bar and watch for 15 min. Then sink it empty with ballast, then a powered pool test with logged depth and heading.

## 7. Build order (6 to 8 weeks)

Week 1: verify the parameters above, order long-lead parts (thrusters, tube, penetrators), run the script and check clearances. Weeks 2-3: machine the flanges, caps, plates and saddles, then vacuum leak test the empty hull. Weeks 3-4: wire the ESCs, Navigator, Bar30 and tether, then bench test BlueOS. Weeks 5-6: ballast and trim in the pool, depth hold, heading hold, and log the data.
