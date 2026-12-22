# Blue Robotics T200 CAD

The build script places Blue Robotics' own T200 thruster model. That file belongs to Blue Robotics and is not included in this repo.

Download it from Blue Robotics: https://cad.bluerobotics.com/T200_THRUSTER_BR-100545_BR-100228.zip

Unzip it, then set `T200_STEP` at the top of `scripts/build_virion_v2_1m.py` to the STEP file's path.

Mount pattern used by the arm plates (from the vendor drawing): 4x M3x0.5 inserts on a 19 mm diamond (±9.5 mm along and across the thrust axis) plus a centre M6x1.0. The mounting face is 49.0 mm from the thrust axis.
