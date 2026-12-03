"""Run the first-pass analytical/truss-beam structural estimate."""
from __future__ import annotations

import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
from matplotlib.cm import ScalarMappable
from matplotlib.patches import Polygon
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from kinematics import Design, simulate_motion  # noqa: E402
from structure import RectangularTube, structural_sweep  # noqa: E402

STRESS_TARGET_PA = 120e6
PANEL_DEFLECTION_TARGET_M = 0.004


def save_stress_diagram(params: Design, geometry: dict, check: dict,
                        section: RectangularTube, output: Path) -> None:
    """Save a worst-configuration side view colored by per-stage stress."""
    stress_by_stage = {}
    for member in check["members"]:
        stress_by_stage[member["stage"]] = member["max_stress_Pa"] / 1e6
    vmax = max(max(stress_by_stage.values()), STRESS_TARGET_PA / 1e6)
    norm = Normalize(0, vmax)
    cmap = plt.get_cmap("RdYlGn_r")
    sm = ScalarMappable(norm=norm, cmap=cmap)

    fig, ax = plt.subplots(figsize=(10, 7), constrained_layout=True)
    ax.set_aspect("equal", adjustable="box")
    span = float(geometry["span"])
    height = float(geometry["height"])
    ax.set_xlim(params.actuator_anchor_x - 0.18, max(1.0, span + 0.65))
    ax.set_ylim(-0.10, max(1.25, height + 0.42))
    ax.axhspan(-0.10, 0, color="#e7ebef", zorder=0)
    ax.axhline(0, color="#243247", lw=2)
    ax.plot([0, span], [params.base_height, params.base_height], color="#243247", lw=7,
            solid_capstyle="round", label="Base")
    for stage_index, stage in enumerate(geometry["stages"], start=1):
        color = cmap(norm(stress_by_stage[stage_index]))
        for arm_name in ("arm_a", "arm_b"):
            coords = np.asarray(stage[arm_name])
            ax.plot(coords[:, 0], coords[:, 1], color=color, lw=5,
                    solid_capstyle="round")
        points = [stage[key] for key in
                  ("lower_left", "lower_right", "upper_left", "upper_right", "cross")]
        points = np.asarray(points)
        ax.scatter(points[:, 0], points[:, 1], s=28, color="#243247",
                   edgecolors="white", linewidths=0.6, zorder=5)
    anchor, end = geometry["actuator_anchor"], geometry["actuator_end"]
    ax.plot([anchor[0], end[0]], [anchor[1], end[1]], color="#7252a3", lw=3,
            label="Actuator")
    center = np.asarray(geometry["panel_center"])
    angle = float(geometry["tilt_rad"])
    direction = np.array([np.cos(angle), np.sin(angle)])
    normal = np.array([-direction[1], direction[0]])
    corners = [center + a * params.panel_length / 2 * direction
               + b * params.panel_thickness / 2 * normal
               for a, b in [(-1, -1), (1, -1), (1, 1), (-1, 1)]]
    ax.add_patch(Polygon(corners, closed=True, facecolor="#f2c94c", edgecolor="#725d16",
                         lw=2, alpha=0.9, label="Panel section"))
    colorbar = fig.colorbar(sm, ax=ax, pad=0.03)
    colorbar.set_label("Combined axial + bending stress (MPa)")
    colorbar.ax.axhline(STRESS_TARGET_PA / 1e6, color="#343434", lw=2, ls="--")
    stroke_pct = 100 * geometry["actuator_stroke"] / params.actuator_stroke
    ax.set_title(f"Link stress at worst configuration · {stroke_pct:.1f}% stroke\n"
                 f"20×10×1.5 mm tube · {section.material_name} · idealized estimate")
    ax.set_xlabel("Side-view position (m)")
    ax.set_ylabel("Height (m)")
    ax.legend(loc="upper left")
    ax.grid(True, alpha=0.2)
    fig.savefig(output, dpi=160)
    plt.close(fig)


def save_stress_sweep(motion: dict, sweep: dict, output: Path) -> None:
    """Save maximum stress and deflection estimates over actuator stroke."""
    stroke_mm = motion["stroke"] * 1000
    stress_mpa = np.array([c["max_stress_Pa"] for c in sweep["checks"]]) / 1e6
    panel_deflection_mm = np.array([
        c["panel_resultant_deflection_m"] for c in sweep["checks"]
    ]) * 1000
    link_deflection_mm = np.array([
        c["max_link_lateral_deflection_m"] for c in sweep["checks"]
    ]) * 1000
    fig, axes = plt.subplots(2, 1, figsize=(9, 7), sharex=True, constrained_layout=True)
    axes[0].plot(stroke_mm, stress_mpa, color="#c43d3d", lw=2)
    axes[0].axhline(STRESS_TARGET_PA / 1e6, color="#344054", ls="--", lw=1.2,
                    label="120 MPa project limit")
    axes[0].axhline(sweep["section"].yield_strength / 1e6, color="#7252a3", ls=":", lw=1.2,
                    label="6061-T6 minimum yield")
    axes[0].set_ylabel("Maximum member stress (MPa)")
    axes[0].legend(loc="best")
    axes[1].plot(stroke_mm, panel_deflection_mm, color="#2878b5", lw=2,
                 label="Panel-plane resultant estimate")
    axes[1].plot(stroke_mm, link_deflection_mm, color="#3a9d70", lw=1.8,
                 label="Maximum single-link lateral")
    axes[1].axhline(PANEL_DEFLECTION_TARGET_M * 1000, color="#344054", ls="--", lw=1.2,
                    label="4 mm project limit")
    axes[1].set_ylabel("Deflection estimate (mm)")
    axes[1].set_xlabel("Actuator stroke from stowed (mm)")
    axes[1].legend(loc="best")
    for ax in axes:
        ax.grid(True, alpha=0.25)
    fig.suptitle("Structural estimate across the optimized stroke")
    fig.savefig(output, dpi=160)
    plt.close(fig)


def main() -> None:
    """Run the optimized-design structural sweep and write portfolio results."""
    design_file = ROOT / "outputs" / "optimized_design.json"
    optimized = Design(**__import__("json").loads(design_file.read_text(encoding="utf-8")))
    motion = simulate_motion(optimized, n_steps=121)
    section = RectangularTube()
    sweep = structural_sweep(optimized, motion, section)
    worst_index = sweep["max_stress_index"]
    worst_state = motion["states"][worst_index]
    worst = sweep["checks"][worst_index]
    max_force_index = int(np.argmax(motion["force"]))

    out = ROOT / "outputs"
    out.mkdir(exist_ok=True)
    diagram = out / "structural_stress_mechanism.png"
    stress_plot = out / "structural_stress_deflection_sweep.png"
    save_stress_diagram(optimized, worst_state, worst, section, diagram)
    save_stress_sweep(motion, sweep, stress_plot)

    stroke_pct = 100 * motion["stroke"][worst_index] / motion["stroke"][-1]
    worst_member = max(worst["members"], key=lambda member: member["max_stress_Pa"])
    force_state_check = sweep["checks"][max_force_index]
    lines = [
        "# First-pass link structural estimate",
        "",
        "## Model and assumptions",
        "",
        f"Section: 20×10×1.5 mm rectangular hollow tube; area {section.area * 1e6:.1f} mm²; "
        f"weak-axis I {section.weak_moment * 1e12:.1f} mm⁴.",
        f"Material: {section.material_name}; E={section.elastic_modulus / 1e9:.0f} GPa; "
        f"minimum yield input={section.yield_strength / 1e6:.0f} MPa. "
        "Yield minimum is based on the Aluminum Association extruded-tube table "
        "(6061-T6, 35 ksi; wall up to 0.249 in).",
        "Loads: 1.5× panel weight plus 50 N horizontal wind. Axial force shares vertical load "
        "between the crossed members; wind is split equally and represented as transverse UDL "
        "on each member. Euler buckling assumes pin-pin ends (K=1).",
        "The model omits actuator-joint load redistribution, wind overturning couple, holes, pins, "
        "sliders, welds/heat-affected zones, local wall buckling, fatigue, and dynamic impacts. "
        "It is not a finite-element result or a build/load-test approval.",
        "",
        "## Governing results",
        "",
        f"Stress-governing configuration: {stroke_pct:.1f}% stroke; "
        f"actuator estimate {worst['actuator_force_N']:.0f} N; "
        f"worst member {worst_member['link_id']}.",
        f"Maximum combined stress: {sweep['max_stress_Pa'] / 1e6:.2f} MPa; "
        f"yield safety factor {sweep['min_yield_safety_factor']:.2f}.",
        f"Minimum Euler buckling safety factor: {sweep['min_euler_safety_factor']:.2f}; "
        f"minimum combined (yield/buckling) factor: {sweep['min_overall_safety_factor']:.2f}.",
        f"Estimated panel mounting plane deflection: "
        f"vertical {worst['panel_vertical_deflection_m'] * 1000:.2f} mm; "
        f"lateral {worst['panel_lateral_deflection_m'] * 1000:.2f} mm; "
        f"resultant {worst['panel_resultant_deflection_m'] * 1000:.2f} mm.",
        f"Maximum single-link lateral beam deflection: "
        f"{sweep['max_link_lateral_deflection_m'] * 1000:.2f} mm.",
        f"At the peak actuator-force configuration ({100 * motion['stroke'][max_force_index] / motion['stroke'][-1]:.1f}% stroke), "
        f"the estimate is {motion['force'][max_force_index]:.0f} N actuator force, "
        f"{force_state_check['max_stress_Pa'] / 1e6:.2f} MPa maximum member stress, and "
        f"{force_state_check['panel_resultant_deflection_m'] * 1000:.2f} mm panel-plane deflection.",
        f"Project checks in this idealization: stress ≤120 MPa — "
        f"{'PASS' if sweep['max_stress_Pa'] <= STRESS_TARGET_PA else 'FAIL'}; "
        f"panel-plane deflection ≤4 mm — "
        f"{'PASS' if sweep['max_deflection_m'] <= PANEL_DEFLECTION_TARGET_M else 'FAIL'}.",
        "",
        "## Link table at the stress-governing configuration",
        "",
        "| Link ID | Axial force (N, compression magnitude) | Bending moment (N·m) | Max stress (MPa) | Yield SF | Euler SF | Governing SF |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for member in worst["members"]:
        lines.append(
            f"| {member['link_id']} | {member['axial_force_N']:.1f} | "
            f"{member['bending_moment_Nm']:.3f} | {member['max_stress_Pa'] / 1e6:.2f} | "
            f"{member['yield_safety_factor']:.2f} | {member['buckling_safety_factor']:.2f} | "
            f"{member['safety_factor']:.2f} |"
        )
    lines += [
        "",
        "Yield source: [Aluminum Association, Mechanical Property Limits—Extruded Tube, Table 12.1](https://www.aluminum.org/sites/default/files/2022-12/Table_12.1.pdf#page=2).",
        "",
        "These numbers describe only the stated simplified model. They do not account for stress concentrations or manufacturing effects and must not be used to size or approve a real lift.",
    ]
    report = out / "structural_summary.md"
    report.write_text("\n".join(lines) + "\n", encoding="utf-8")

    print(f"Worst stress at {stroke_pct:.1f}% stroke; actuator {worst['actuator_force_N']:.1f} N")
    print(f"Maximum combined stress: {sweep['max_stress_Pa'] / 1e6:.2f} MPa")
    print(f"Yield SF {sweep['min_yield_safety_factor']:.2f}; Euler SF {sweep['min_euler_safety_factor']:.2f}; "
          f"governing SF {sweep['min_overall_safety_factor']:.2f}")
    print(f"Panel deflection vertical/lateral/resultant: "
          f"{worst['panel_vertical_deflection_m']*1000:.2f}/"
          f"{worst['panel_lateral_deflection_m']*1000:.2f}/"
          f"{worst['panel_resultant_deflection_m']*1000:.2f} mm")
    print("Link ID | Axial N | Moment N·m | Stress MPa | Yield SF | Euler SF | Governing SF")
    for member in worst["members"]:
        print(f"{member['link_id']:6} | {member['axial_force_N']:8.1f} | "
              f"{member['bending_moment_Nm']:10.3f} | {member['max_stress_Pa']/1e6:10.2f} | "
              f"{member['yield_safety_factor']:8.2f} | {member['buckling_safety_factor']:8.2f} | "
              f"{member['safety_factor']:11.2f}")
    print(f"Saved {report}, {diagram}, and {stress_plot}")


if __name__ == "__main__":
    main()
