# Virion v2 (1 m): first-pass CFD

A first-pass prediction of drag, run on the hull. Pool or tow tests are what validate it.

![CFD velocity field](../renders/Virion_v2_CFD_velocity_1ms.png)

## Setup
- OpenFOAM v1912, simpleFoam (steady, incompressible), k-omega SST, Spalding wall function. Fresh water, nu = 1.0e-6 m²/s, rho = 1000 kg/m³.
- **Axisymmetric (5° wedge) model of the hull only.** It includes the dome, front rim and lip, both collars, the rear lip, the tail fairing (treated as solid) and the blunt base. Corners are rounded to 4 mm so the mesh stays valid.
- **Left out of the CFD:** thrusters, arm plates, skids, ballast and cables. Their drag is estimated by hand below.
- Domain: 3 body lengths upstream, 7 downstream, 3 in radius. Structured body-fitted mesh, 18.6k cells (fine mesh 39.7k). Wall y+ is about 2 to 30.
- Convergence: drag stopped changing (to 3 decimals) after about 500 of the 3000 iterations. The pressure residual levelled off at about 3e-4.

## Hull-only drag (CFD)

| Speed | Pressure | Friction | Total | Cd (on max frontal 0.032 m²) |
|---|---|---|---|---|
| 0.5 m/s | 1.94 N | 0.03 N | 1.97 N | 0.49 |
| 1.0 m/s | 7.79 N | 0.11 N | 7.90 N | 0.49 |
| 1.5 m/s | 17.58 N | 0.23 N | 17.81 N | 0.50 |

- **Mesh check (1.0 m/s):** 39.7k cells gave 7.85 N against 7.90 N, a 0.6% change.
- **Hand check:** Cd of 0.3 to 0.5 for a blunt, stepped cylinder gives 4.8 to 8.0 N at 1 m/s. The CFD is at the top of that range.
- **Where the drag comes from (1.0 m/s, pressure):** dome 3.75 N, tube and front lip 2.80 N, aft lip and collar 0.70 N, forward collar 0.40 N, tail cone 0.34 N, base -0.20 N.
- The step from the dome (r 82.5) up to the rim (r 97) trips a separation bubble that runs along most of the tube. That bubble is also why the CFD friction is so low. A fully attached turbulent boundary layer (ITTC-57, 0.55 m² wetted area) would add about 1.2 N at 1 m/s, so the totals below include that allowance.

## Design variants (1.0 m/s, hull only)

| Variant | Drag | Change |
|---|---|---|
| As designed | 7.90 N | |
| 20° ramps on the collars and lip steps | 7.53 N | -5% |
| Same, plus a nose ring tangent to the dome (r 70 to 97, keeps the Ø120 camera opening clear) | 6.56 N | -17% |

The last variant is now in the design (parts VF-07 and VF-08). Hull-only means the 17% is of hull drag: against the whole-vehicle estimate below (about 27 N at 1 m/s) the 1.3 N saving is about 5%. The whole-vehicle table below is for the design as it was before the fairings, so the hull share drops by about 1.3 N at 1 m/s with them.

## Whole vehicle (CFD hull + friction allowance + hand-estimated appendages)

Appendage CdA is about 0.036 m² (Hoerner-style coefficients). Drag at 1 m/s:
- Mid T200 pair, side-on to the flow: 8.8 N
- Aft T200 pair: 3.7 N
- Skids, ballast and keel pads: 3.5 N
- Arms and pads: 2.0 N

| Speed | Hull | Friction allowance | Appendages | Total | Share of 2x T200 at 16 V (103 N bollard) |
|---|---|---|---|---|---|
| 0.5 m/s | 2.0 N | 0.4 N | 4.5 N | about 7 N | 7% |
| 1.0 m/s | 7.9 N | 1.2 N | 18.0 N | about 27 N | 26% |
| 1.5 m/s | 17.8 N | 2.5 N | 40.6 N | about 61 N | 59% |

T200 bollard thrust is 5.25 kgf (51.5 N) forward at 16 V, per Blue Robotics. A 4S pack runs 14.8 V nominal, so expect somewhat less, and thrust also falls as forward speed rises. 1.0 m/s is comfortable. 1.5 m/s is near the top end.

## Limits
- 2D axisymmetric steady RANS. Separation off sharp steps is only approximate in RANS.
- Appendage drag is a hand estimate (about ±30%) and is larger than the hull's own drag.
- The tail fairing is modelled solid. The real one is flooded, with slots.
- Not validated. Next step is a 3D run with the thrusters and skids, then a tow or pool coast-down test.

## Reproduce
The mesh generator and case files are in `../cfd/`. With OpenFOAM v1912 sourced:
`cd cfd && ./mkcase.sh v10 1.0 1.0 && cd v10 && simpleFoam && cd .. && python3 forces.py v10`.
`PROF=clean KS=4.0 ./mkcase.sh clean10 1.0 1.0` builds the faired variant.
