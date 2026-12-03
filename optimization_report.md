# Scissor lift optimization record

Method: SciPy SLSQP; objective = RMS horizontal drift (mm) + 0.01 × peak actuator force (N).

Variables: link length L, stowed gap (L − B), span contraction fraction, and actuator anchor x.

Hard constraints: stowed height ≤ 179 mm and deployed height ≥ 851 mm as a 1 mm numerical margin inside the project limits; transmission angle 15°–165°; minimum link length 80 mm; panel planform limits; actuator anchor within the allowed 40 mm base overhang.

Solver success: True — Optimization terminated successfully

Objective: 103.691 → 76.974 (25.8% improvement; positive means lower is better).

Starting design: L=0.5000 m, B=0.4950 m, D=0.2200 m, actuator anchor x=-0.0400 m.

Max absolute drift: 137.5 → 87.6 mm (30 mm target).

RMS horizontal drift: 79.1 → 50.6 mm.

Peak actuator force: 2460.1 → 2634.0 N (400 N target).

Mean mechanical advantage in upper third: 0.683 → 0.430 (3.5 target).

Actuator stroke: 265.7 → 171.8 mm.

Stowed/deployed height: 0.1711/0.9280 m → 0.1790/0.8510 m.

Final design: L=0.5575 m, B=0.5525 m, D=0.3773 m, actuator anchor x=-0.0400 m.

Hard-constraint check: True; minimum scaled margin -6.83471e-07 with 1e-6 numerical tolerance.

The weighted objective improved because the drift reduction outweighed the higher force term; the optimized candidate is not yet within the drift, actuator-force, or mechanical-advantage targets.

Force and tilt remain simplified estimates; this is a geometry study, not a build-ready verification.
