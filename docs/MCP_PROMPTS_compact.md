# Virion v2: Fusion MCP prompts, one part at a time (compact 0.5 m version)

For the 1 m production-style version, use `../scripts/build_virion_v2_1m.py` and see DESIGN_1m.md.

Use these when `run_script` is off (scripts_enabled = false). Each part becomes its own design: send the prompt through an MCP client with Fusion MCP connected, check it with a screenshot, then export a STEP file. Assemble the parts in Fusion with joints afterward. All dimensions are in mm. See DESIGN.md for the reasons behind each one.

If scripts are on, skip this file. Instead ask: "new_design, then run_script with build_virion_v2_compact.py, timeout 300". That builds every part in assembly position.

---

### VH-01 Hull tube
> new_design. On the XZ plane, sketch a rectangle from (0, 50.8) to (400, 57.15). Revolve it 360° about the X axis. Run get_body_properties (volume should be about 861 cm³). Export STEP "virion/VH-01_hull_tube".

### VH-02 Flange (make 2. The rear one also gets the tray holes)
> new_design. On the XZ plane, sketch this closed outline with sketch_line, as (x, r) points in order:
> (-10,40) (-10,42.65) (-7.46,42.65) (-7.46,47.4) (-10,47.4) (-10,63) (0,63) (0,50.7) (4,50.7) (4,47.88) (8.75,47.88) (8.75,50.7) (14,50.7) (14,47.88) (18.75,47.88) (18.75,50.7) (24,50.7) (24,40), then back to (-10,40).
> Revolve 360° about the X axis. On the face at x = -10, cut 6 holes of Ø3.3, 8 mm deep, on a 112 mm bolt circle (M4 tap drill). For the rear flange only: on the face at x = 24, cut 2 holes of Ø2.5, 8 mm deep, at (y = ±18, z = -39). Check the volume (about 135 cm³). Export "virion/VH-02_flange".

### VH-03 Rear end cap
> new_design. Sketch a Ø126 circle on the YZ plane and extrude it 10 mm. Cut 6 through-holes of Ø4.5 on a 112 mm bolt circle. Cut 8 through-holes of Ø10.2 on a 56 mm bolt circle, rotated 22.5° from the bolt holes. Fillet the outer edge 1 mm. Export "virion/VH-03_rear_cap".

### VH-04 Front window
> new_design. Sketch a Ø126 circle on the YZ plane and extrude it 12 mm. Cut 6 through-holes of Ø4.5 on a 112 mm bolt circle. Chamfer the outer edge 0.5 mm. Export "virion/VH-04_window".

### VF-01 Side plate (make 2, mirrored)
> new_design. On the XZ plane, sketch a rectangle from (-70, -85) to (430, 85) and extrude it 6.35 mm. Fillet the 4 corner edges R15. Cut these through-holes:
> - Saddle bolts, Ø5.5, at x = 60 and x = 340, each at z = -70, -25, 25 and 70 (4 per saddle position, 8 per plate).
> - Thruster patterns (T200, from the vendor STEP): 4x Ø3.4 on a 19 mm diamond, at ±9.5 mm along x and ±9.5 mm along z, plus 1x Ø6.4 in the centre. Centred at (x = -15, z = 0) and (x = 200, z = 0).
> - Lightening holes, Ø50, at (130, 0) and (270, 0).
> - Ballast and foam rows, Ø5.5, at x = 40, 80, ... 360 (9 holes), at z = -78 and z = 78.
> - Handle slot: a rectangle from (150, 50) to (250, 68).
> Export "virion/VF-01_side_plate".

### VF-02 Hull saddle (make 4)
> new_design. On the YZ plane, sketch a rectangle from (y -70, z 0) to (y 70, z 85) and extrude it 12.7 mm. Cut a Ø118.4 circle centred at (0, 0) through the part, which leaves the half-bore. On each end face (y = ±70), cut 2 holes of Ø4.2, 12 mm deep (M5 tap drill), at z = 25 and z = 70. Export "virion/VF-02_saddle".

### VF-03 Thruster spacer (make 4)
> new_design. Sketch a 50 x 50 rectangle centred on the origin and extrude it 10 mm. Cut 4 Ø3.4 through-holes at (±9.5, 0) and (0, ±9.5), the T200's 19 mm diamond, plus a Ø6.4 centre hole. Export "virion/VF-03_spacer". Note: the T200 mounting face sits 49 mm from its thrust axis, so the spacer is optional.

### VE-01 Electronics tray
> new_design. On the XY plane, sketch a rectangle from (30, -49) to (330, 49) and extrude it 3 mm. Cut these through-holes:
> - Raspberry Pi pattern, Ø2.7, at x = 71 and 129, y = ±24.5.
> - Mount holes, Ø3.4, at (36, ±15).
> - Strap slots, 3 x 20 mm rectangles centred at x = 160, 190, 220, 250 and 280, at y = ±40.
> Export "virion/VE-01_tray".

### VE-02 Tray bracket
> new_design. On the YZ plane, sketch a rectangle from (y -25, z -43) to (y 25, z -9) and extrude it 3 mm toward +X. That is the vertical leg, at x = 24 to 27. On the XY plane at z = -9, sketch a rectangle from (24, -25) to (45, 25) and extrude it 3 mm up, joined to the leg. Cut Ø3.4 holes through the vertical leg at (y ±18, z -39) and through the horizontal leg at (x 36, y ±15). Export "virion/VE-02_tray_bracket".

---

## Assembly positions (for joints)

| Part | Where it goes |
|---|---|
| Tube | x = 0 to 400 |
| Rear flange | Lip face at x = -10. Plug inside the tube from x = 0 to 24 |
| Front flange | Mirrored: lip face at x = 410, plug from x = 376 to 400 |
| Rear cap | x = -20 to -10 |
| Window | x = 410 to 422 |
| Side plates | Inner faces at y = ±70 |
| Saddles | Centred at x = 60 and 340, top and bottom |
| Spacers | On the plate outer faces, at (x -15, z 0) and (x 200, z 0) |
| Tray | z = -6 to -3. Bolted to the rear flange with the bracket, so it slides out with the cap |
