# Technical Report: Parametric Scissor Lift for a Deployable Solar Panel

## Abstract

This project builds a compact Python workflow for a two-stage scissor-lift concept intended to deploy a 1.0 × 0.6 m solar panel. The workflow includes parametric forward kinematics, a stroke-based motion sweep, a weighted SciPy optimization, a live-metrics animation, and a first-pass analytical structural estimate. The optimized geometry meets the modeled height range and improves the selected objective by 25.8%. It does not meet the key motion and actuator goals: maximum horizontal drift remains 87.6 mm against a 30 mm limit, RMS horizontal drift is 50.6 mm against a 25 mm target, and peak actuator force is about 2.63 kN against a 400 N target. Estimated upper-third mechanical advantage is 0.430 against a 3.5 target.

For a nominal 20 × 10 × 1.5 mm 6061-T6 rectangular tube, the simplified model estimates 15.85 MPa maximum combined axial and bending stress, a yield factor of 15.21, a pinned-end Euler buckling factor of 3.77, and 1.72 mm panel-plane deflection. These structural numbers are favorable only under idealized load-sharing and member assumptions. They do not represent detailed finite-element analysis or a build-ready design.

## 1. Introduction and requirements

The intended concept raises a framed solar module from a compact transport position to an inclined operating position. The design brief specifies a 12 kg panel-and-mount payload, 1.5× static load factor, 50 N horizontal wind load, a final inclination between 30° and 45°, a stowed height no greater than 180 mm, and a deployed panel-centre height between 850 and 950 mm. It also sets a 30 mm maximum horizontal-drift limit, a 400 N actuator-force target, and an upper-third mechanical advantage of at least 3.5.

The initial hand-selected dimensions were a 0.50 m link length, 0.495 m stowed pivot span, and 0.220 m deployed span. A single actuator was represented between a fixed base anchor and a moving lower slider. The optimized version uses two equal 0.5575 m stages, a 0.5525 m stowed span, a 0.3773 m deployed span, and an actuator anchor 40 mm outside the left base pivot. The prescribed final panel tilt is 38°.

This is an educational geometry and preliminary sizing study. The model intentionally simplifies the actuator, joints, guides, panel support, and loads. It cannot predict the behavior of a manufactured lift with sufficient confidence for construction or lifting real loads.

## 2. Kinematic model

### 2.1 Geometry and stroke mapping

Each stage is represented as two equal-length crossed links between left and right pivot locations. For stage link length \(L_i\) and horizontal pivot span \(B\), the vertical rise is

\[
h_i = \sqrt{L_i^2 - B^2}, \qquad H = h_0 + \sum_i h_i,
\]

where \(h_0\) is the base mounting height. The link angle and included angle at the crossing are derived from the same geometry. The two stages use identical span and are assumed synchronized.

Actuator length is calculated between its base anchor and the moving slider. A bisection inversion maps actuator stroke to pivot span. Stroke zero is the stowed state; the maximum stroke corresponds to the selected deployed span. The panel centre is placed at the upper platform centre, whose x-coordinate is half the span in this simplified layout. Therefore the model naturally predicts horizontal drift as the span contracts.

The panel tilt is prescribed as a linear function of normalized stroke, reaching 38° at full deployment. No physical tilt linkage is solved. The animation shows a 1.0 m panel section with 40 mm thickness; the 0.6 m panel width points out of the 2-D side-view plane.

### 2.2 Motion metrics

The motion sweep records panel-centre height, horizontal drift, panel tilt, crossing angle, actuator length, estimated actuator force, and mechanical advantage. Actuator force is estimated by virtual work using the derivative of panel height and horizontal centre position with respect to actuator stroke. The load is 1.5 times panel weight plus resisting work from the 50 N horizontal force. Friction, inertia, pin and slider losses, actuator-column buckling, and tilt torque are omitted.

The nominal optimized sweep predicts 179 mm stowed height, 851 mm deployed height, 171.8 mm actuator stroke, 87.6 mm maximum horizontal drift, and 2,634 N peak actuator force in the 101-sample optimization report. The animation and structural sweep use 121 samples and report approximately 2,646 N at the same near-stowed condition. The small force difference comes from sweep resolution and numerical differentiation.

## 3. Optimization

### 3.1 Variables and objective

SciPy SLSQP varied four parameters:

1. Common scissor-link length \(L\).
2. Stowed gap \(L-B\), which keeps the stowed pivot span below link length.
3. Fractional span contraction from stowed to deployed.
4. Horizontal actuator-anchor position, bounded to the specified 40 mm left-side overhang.

The weighted objective follows the project suggestion:

\[
J = e_{\mathrm{RMS}}\;[\mathrm{mm}] + 0.01\,F_{\mathrm{peak}}\;[\mathrm{N}].
\]

The constrained run used interior margins of 1 mm for stowed height (≤179 mm) and deployed height (≥851 mm), transmission angles from 15° to 165°, minimum link length of 80 mm, panel planform limits, and actuator-anchor overhang. The path-drift and actuator-force objectives were not hard constraints, so a successful SLSQP status does not mean every project requirement was met.

### 3.2 Result and trade-off

| Metric | Hand-selected start | SLSQP candidate | Target |
|---|---:|---:|---:|
| Link length | 0.5000 m | 0.5575 m | — |
| Stowed span | 0.4950 m | 0.5525 m | — |
| Deployed span | 0.2200 m | 0.3773 m | — |
| Actuator anchor x | −0.0400 m | −0.0400 m | ≥−0.040 m |
| Stowed / deployed height | 171 / 928 mm | 179 / 851 mm | ≤180 / 850–950 mm |
| Maximum drift | 137.5 mm | 87.6 mm | ≤30 mm |
| RMS drift | 79.1 mm | 50.6 mm | ≤25 mm |
| Peak actuator force | 2,460 N | 2,634 N | ≤400 N |
| Upper-third mechanical advantage | 0.683 | 0.430 | ≥3.5 |
| Weighted objective | 103.691 | 76.974 | minimize |

The weighted objective decreased by 25.8%. Drift improved, while peak force increased by about 7% and mean mechanical advantage in the upper third declined. The force contribution is only 0.01 times the force in newtons, so the drift reduction dominates this chosen trade-off. This is a valid optimizer result for the stated objective, but it is not a compliant mechanism design.

![Optimization comparison](../outputs/optimization_comparison.png)

## 4. Motion animation

The animation precomputes 121 configurations before rendering. Existing line, patch, and text artists are updated for each frame. The 1000 × 562 pixel GIF runs at 16 fps for approximately 8.5 seconds, including a short pause in the deployed state. Its metrics panel shows current height, signed drift, current and peak actuator-force estimates, critical crossing angle, mechanical advantage, and stroke completion. Red values identify exceeded drift/force/advantage thresholds or angles approaching the chosen warning band. A height-versus-stroke inset fills over the loop, and a dashed trail shows panel-centre drift.

![Optimized deployment animation](../outputs/optimized_deployment.gif)

The animation makes two limitations visible: the centre path moves more than the allowed 30 mm, and force is highest close to the stowed geometry. The panel tilt in the animation is scheduled, not generated by a modeled tilt linkage.

## 5. Preliminary structural analysis

### 5.1 Assumed member and material

Links are modeled as 20 × 10 × 1.5 mm rectangular hollow sections. The material inputs are \(E=69\) GPa and 241 MPa minimum yield strength for 6061-T6 extruded tube. The yield input uses the Aluminum Association table value of 35 ksi for 6061-T6 extruded tube with wall thickness up to 0.249 in ([Table 12.1](https://www.aluminum.org/sites/default/files/2022-12/Table_12.1.pdf#page=2)). The section area is 81.0 mm² and weak-axis second moment is 1180.8 mm⁴.

### 5.2 Calculation approach

At each stroke point, the design vertical load is \(1.5(12\,\mathrm{kg})g\), and the 50 N horizontal load is included. Each crossed pair shares vertical load equally. The estimated axial force in the more highly loaded diagonal is

\[
N \approx \frac{F_v}{2\sin\alpha} + \frac{|F_w|}{2\cos\alpha},
\]

where \(\alpha\) is the link angle to horizontal. Wind is also split between the two members of each stage and represented as a uniform transverse beam load. The resulting simply supported peak bending moment is \(M=qL^2/8\). Combined normal stress is estimated conservatively as axial stress magnitude plus bending stress, \(N/A + Mc/I\). Pinned-pin Euler critical load is \(P_{cr}=\pi^2EI/(KL)^2\) with \(K=1\). Member lateral deflection uses the standard simply supported uniform-load beam formula; panel vertical deflection estimates stage-height change from elastic axial shortening.

### 5.3 Results

The stress-governing configuration is at 0% stroke, where the actuator-force estimate is approximately 2,646 N. Each idealized link carries about 686 N axial compression and 1.742 N·m bending moment. The maximum combined link stress is 15.85 MPa. Yield factor is 15.21, Euler buckling factor is 3.77, and the lower (governing) factor is 3.77. Estimated panel-plane deflection is 1.02 mm vertical and 1.38 mm lateral, for a 1.72 mm resultant; the maximum lateral deflection of a single link is 0.69 mm.

| Link | Axial force (N) | Bending moment (N·m) | Combined stress (MPa) | Yield SF | Euler SF |
|---|---:|---:|---:|---:|---:|
| S1-A | 685.9 | 1.742 | 15.85 | 15.21 | 3.77 |
| S1-B | 685.9 | 1.742 | 15.85 | 15.21 | 3.77 |
| S2-A | 685.9 | 1.742 | 15.85 | 15.21 | 3.77 |
| S2-B | 685.9 | 1.742 | 15.85 | 15.21 | 3.77 |

Within these assumptions, stress is below the 120 MPa project threshold and panel-plane deflection is below 4 mm. The repeated values reflect symmetric stages and equal load sharing in the idealization, not a detailed joint-by-joint solution.

![Stress-colored scissor mechanism](../outputs/structural_stress_mechanism.png)

![Stress and deflection over stroke](../outputs/structural_stress_deflection_sweep.png)

## 6. Discussion

The workflow successfully connects parameterized geometry, a numerical objective, visualization, and basic structural estimates in one reproducible Python project. The height ratio and stowed/deployed heights meet their modeled targets. The objective improves by 25.8%, and the stress/deflection estimates meet the selected screening limits for the assumed tube.

The most important result is that objective improvement did not deliver force or path compliance. The final geometry still drifts 87.6 mm, has 2.63 kN peak actuator force, and has an upper-third mechanical advantage of 0.430. This points to a topology and load-path limitation that cannot be fixed by small link-length tuning alone. A physically guided platform and a defined actuator/tilt linkage are needed before another optimization can be trusted.

The structural estimate also has major gaps. It assumes ideal pin joints, equal sharing, a uniform tube, and a simple wind distribution. Real load concentrations at cross pins, actuator attachments, slider blocks, holes, fasteners, and panel supports are absent. Manufacturing tolerances, local wall buckling, fatigue, impact, and the panel’s wind overturning moment are omitted. The apparent safety factors therefore apply only to this simplified member model.

## 7. Conclusion and future work

The project is a useful portfolio demonstration of pure-Python mechanism modeling, constrained optimization, animation, and transparent engineering evaluation. The current candidate is not ready to build or use as a load-bearing lift. The next technical steps would be to define the actual slider and guide topology, derive a tilt linkage, solve joint reactions and actuator forces from that geometry, and then repeat structural sizing with pins, bearing stresses, local tube effects, wind moment, and realistic boundary conditions. Any physical prototype requires qualified engineering review and adult supervision.

## Reproducibility

From the project root in PowerShell:

```powershell
.\venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python examples/optimize.py
python examples/structural_check.py
python examples/animate.py --optimized --save
```

The optimizer writes `outputs/optimized_design.json`, which is read by the structural and animation scripts. Numerical results may vary slightly with dependency versions and sweep resolution.
