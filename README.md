# Scissor-Lift Mechanism for Deployable Solar Panel

Parametric two-stage scissor-lift designed and optimised in pure Python for a deployable solar panel application.

## Demo

<img width="1440" height="1760" alt="optimized_verification_plots" src="https://github.com/user-attachments/assets/45a788ff-9986-49f6-9b42-b3614ffd34be" />
<img width="1600" height="1120" alt="structural_stress_mechanism" src="https://github.com/user-attachments/assets/e09c0288-ac11-465c-8afb-aa88ec097834" />


## Key Results
- Stowed height: ~171 mm
- Deployed height: ~928 mm
- Objective improved 25.8% after optimisation
- Still exceeds original drift (30 mm) and peak-force (400 N) targets
- Structural estimate (6061-T6 tube) shows acceptable stress & deflection under simplified assumptions

## Features
- Full kinematic model driven by actuator stroke
- SciPy optimisation (SLSQP)
- Live-metric animation


- First-pass structural & buckling check

## Limitations

- The optimised design improved the objective by ~26%, but still exceeds the original targets for horizontal drift (30 mm) and peak actuator force (400 N).
- The structural analysis is a simplified first-pass estimate only (axial + basic bending + Euler buckling). It does **not** include joint/pin stresses, detailed wind loading, or local tube effects.
- This project is a kinematics, optimisation and preliminary sizing study — it is **not** a ready-to-build design.

## How to Run
```bash
python -m venv venv
source venv/bin/activate          # or venv\Scripts\activate on Windows
pip install -r requirements.txt
python examples/optimize.py
