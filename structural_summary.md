# First-pass link structural estimate

## Model and assumptions

Section: 20×10×1.5 mm rectangular hollow tube; area 81.0 mm²; weak-axis I 1180.8 mm⁴.
Material: Aluminium 6061-T6; E=69 GPa; minimum yield input=241 MPa. Yield minimum is based on the Aluminum Association extruded-tube table (6061-T6, 35 ksi; wall up to 0.249 in).
Loads: 1.5× panel weight plus 50 N horizontal wind. Axial force shares vertical load between the crossed members; wind is split equally and represented as transverse UDL on each member. Euler buckling assumes pin-pin ends (K=1).
The model omits actuator-joint load redistribution, wind overturning couple, holes, pins, sliders, welds/heat-affected zones, local wall buckling, fatigue, and dynamic impacts. It is not a finite-element result or a build/load-test approval.

## Governing results

Stress-governing configuration: 0.0% stroke; actuator estimate 2646 N; worst member S1-A.
Maximum combined stress: 15.85 MPa; yield safety factor 15.21.
Minimum Euler buckling safety factor: 3.77; minimum combined (yield/buckling) factor: 3.77.
Estimated panel mounting plane deflection: vertical 1.02 mm; lateral 1.38 mm; resultant 1.72 mm.
Maximum single-link lateral beam deflection: 0.69 mm.
At the peak actuator-force configuration (0.0% stroke), the estimate is 2646 N actuator force, 15.85 MPa maximum member stress, and 1.72 mm panel-plane deflection.
Project checks in this idealization: stress ≤120 MPa — PASS; panel-plane deflection ≤4 mm — PASS.

## Link table at the stress-governing configuration

| Link ID | Axial force (N, compression magnitude) | Bending moment (N·m) | Max stress (MPa) | Yield SF | Euler SF | Governing SF |
|---|---:|---:|---:|---:|---:|---:|
| S1-A | 685.9 | 1.742 | 15.85 | 15.21 | 3.77 | 3.77 |
| S1-B | 685.9 | 1.742 | 15.85 | 15.21 | 3.77 | 3.77 |
| S2-A | 685.9 | 1.742 | 15.85 | 15.21 | 3.77 | 3.77 |
| S2-B | 685.9 | 1.742 | 15.85 | 15.21 | 3.77 | 3.77 |

Yield source: [Aluminum Association, Mechanical Property Limits—Extruded Tube, Table 12.1](https://www.aluminum.org/sites/default/files/2022-12/Table_12.1.pdf#page=2).

These numbers describe only the stated simplified model. They do not account for stress concentrations or manufacturing effects and must not be used to size or approve a real lift.
