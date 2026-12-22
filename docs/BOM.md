# Virion v2 (1 m): bill of materials

Prices are Blue Robotics list prices in USD as shown on bluerobotics.com in December 2026, before shipping, tax and tariff surcharges. Custom parts have no price until they are quoted. Masses are the values used by `scripts/check_virion_v2_1m.py`.

## Bought parts

| Qty | Part | Source | Unit price | Line | Mass used |
|---:|---|---|---:|---:|---|
| 4 | T200 thruster with penetrator | Blue Robotics | $260.00 | $1,040.00 | 344 g each (in air) |
| 4 | Basic ESC (bidirectional, for T200) | Blue Robotics | $44.00 | $176.00 | 120 g for 4 |
| 1 | Navigator flight controller | Blue Robotics | $220.00 | $220.00 | 100 g with the Pi |
| 1 | Raspberry Pi 4, 2 GB | Blue Robotics | $80.00 | $80.00 | (above) |
| 1 | BlueOS microSD card | Blue Robotics | $32.00 | $32.00 | |
| 1 | Bar30 depth/pressure sensor | Blue Robotics (Bar sensor listing) | $80.00 to $90.00 | $80.00 to $90.00 | in the penetrator ring |
| 10 | WetLink penetrator (M10) | Blue Robotics | $13.00 to $20.00 | $130.00 to $200.00 | modeled |
| 1 | Low-light HD USB camera | Blue Robotics | $125.00 | $125.00 | 30 g |
| 1 | Fathom tether with WetLink connector | Blue Robotics (length sets price) | from $350.00 | from $350.00 | not counted |
| 1 | 4S battery, 15.6 Ah assumed | not chosen yet | | | 1,150 g assumed |
| 1 | Leak sensor | not priced | | | 10 g |
| 1 | Tether interface board | not priced | | | 30 g |
| 2 | AS568-256 O-ring, 70A nitrile (radial, per end) x 2 ends | any AS568 supplier | | | |
| 2 | AS568-252 O-ring, 70A nitrile (face seal) | any AS568 supplier | | | |
| 32 | M5 socket head cap screw, SS316 (cap, dome, collars) | any | | | modeled |
| | Wiring, connectors, heat shrink | | | | 300 g allowance |

Priced subtotal (bought parts with a listed price): about **$2,230 to $2,310**, with the tether at its lowest listed price. The battery, leak sensor, tether interface, O-rings and fasteners are not in that figure. Blue Robotics' Li-ion 14.8 V 18 Ah pack ($450.00) is the nearest listed battery; its mass and fit in the sled would need checking against the 1.15 kg assumed here.

## Custom parts

| ID | Part | Qty | Material and process | Drawing |
|---|---|---:|---|---|
| VH-01 | Hull tube, 6 in ID x 1/8 in wall x 620 | 1 | 6061-T6 tube, bore ends, hard anodize | |
| VH-02 | Flange (front, rear) | 2 | 6061-T6 bar, CNC turned, hard anodize | |
| VH-03 | Rear end cap, Ø194 x 12 | 1 | 6061-T6 plate, CNC, hard anodize | [VH-03](drawings/VH-03_rear_end_cap.pdf) |
| VH-04 | Front dome, R82.5 x 6 with rim | 1 | Cast acrylic, thermoformed or machined | |
| VF-01 | Hull collar | 2 | 6061, CNC, black anodize | |
| VF-02/03 | Thruster arm plate, 10 mm | 4 | 6061 plate, waterjet + drill, black anodize | |
| VF-04 | Skid rail, 670 x 20 x 25 | 2 | HDPE bar, saw + drill | |
| VF-05 | Lead ballast bar, 250 x 31 x 20 | 2 | Cast or cut lead, painted | |
| VF-06 | Tail fairing | 1 | ASA, FDM printed | |
| VF-07 | Nose fairing ring | 1 | ASA, FDM printed | |
| VF-08 | Collar and lip fairings | 5 | ASA, FDM printed | |
| — | Syntactic foam trim block, 420 cm³ | 1 | Syntactic foam, about 0.40 g/cm³, machined | |
| VE-01-03 | Electronics sled (plate, 2 rods, nose ring) | 1 | 6061 plate, SS316 rod, PETG print | |
