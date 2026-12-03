"""Metrics-rich side-view animation for the two-stage scissor-lift concept."""
from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter
from matplotlib.patches import Polygon
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from kinematics import Design, simulate_motion, summarize  # noqa: E402


BLUE = "#2878b5"
ORANGE = "#ee8a24"
GOLD = "#f2c94c"
PURPLE = "#7252a3"
GREEN = "#3a9d70"
RED = "#c43d3d"
INK = "#243247"
MUTED = "#667085"


def load_design(optimized: bool) -> Design:
    """Load the optimized JSON candidate or return the hand-selected baseline."""
    if not optimized:
        return Design()
    design_file = Path(__file__).resolve().parents[1] / "outputs" / "optimized_design.json"
    return Design(**json.loads(design_file.read_text(encoding="utf-8")))


def save_verification_plots(motion: dict[str, np.ndarray], output: Path) -> None:
    """Save height, drift, force, and transmission-angle sweeps."""
    stroke_mm = motion["stroke"] * 1000
    fig, axes = plt.subplots(4, 1, figsize=(9, 11), sharex=True, constrained_layout=True)
    axes[0].plot(stroke_mm, motion["height"] * 1000, color=BLUE, lw=2)
    axes[0].set_ylabel("Height (mm)")
    axes[1].plot(stroke_mm, motion["horizontal_drift"] * 1000, color=GREEN, lw=2)
    axes[1].axhline(30, color=RED, ls="--", lw=1)
    axes[1].axhline(-30, color=RED, ls="--", lw=1, label="±30 mm target")
    axes[1].set_ylabel("Drift (mm)")
    axes[1].legend(loc="best")
    axes[2].plot(stroke_mm, motion["force"], color=RED, lw=2)
    axes[2].axhline(400, color="gray", ls="--", lw=1, label="400 N target")
    axes[2].set_ylabel("Actuator force (N)")
    axes[2].legend(loc="best")
    axes[3].plot(stroke_mm, motion["transmission_angle_deg"], color=ORANGE, lw=2)
    axes[3].axhline(15, color="gray", ls="--", lw=1)
    axes[3].axhline(165, color="gray", ls="--", lw=1, label="15°–165° band")
    axes[3].set_ylabel("Critical angle (°)")
    axes[3].set_xlabel("Actuator stroke from stowed (mm)")
    axes[3].legend(loc="best")
    for ax in axes:
        ax.grid(True, alpha=0.25)
    fig.suptitle("Optimised Two-Stage Scissor Lift — performance sweep")
    fig.savefig(output, dpi=160)
    plt.close(fig)


def panel_corners(center: np.ndarray, angle: float, length: float, width: float) -> np.ndarray:
    """Return the four panel-section corners for a side-view pose."""
    direction = np.array([np.cos(angle), np.sin(angle)])
    normal = np.array([-direction[1], direction[0]])
    return np.array([
        center + a * length / 2 * direction + b * width / 2 * normal
        for a, b in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
    ])


def make_animation(params: Design, motion: dict[str, np.ndarray], tag: str,
                   output_dir: Path, export: bool) -> FuncAnimation:
    """Build a fast redraw animation from the already-computed motion sweep."""
    fig = plt.figure(figsize=(10, 5.625), dpi=100, facecolor="#f5f7fa")
    grid = fig.add_gridspec(1, 2, width_ratios=(3.05, 1.0), left=0.06, right=0.97,
                            bottom=0.10, top=0.87, wspace=0.08)
    ax = fig.add_subplot(grid[0, 0])
    right = grid[0, 1].subgridspec(2, 1, height_ratios=(2.25, 1.0), hspace=0.04)
    metrics_ax = fig.add_subplot(right[0, 0])
    curve_ax = fig.add_subplot(right[1, 0])
    label = "Optimised" if tag else "Baseline"
    title = f"{label} Two-Stage Scissor Lift – Solar Panel Deployment"
    fig.suptitle(title, fontsize=16, fontweight="bold", color=INK, y=0.96)

    # Fixed drawing bounds include the panel's swept envelope and actuator anchor.
    max_height = float(np.max(motion["height"]))
    panel_sweep = np.array([
        panel_corners(np.asarray(state["panel_center"]), float(state["tilt_rad"]),
                      params.panel_length, params.panel_thickness)
        for state in motion["states"]
    ])
    ax.set_xlim(float(np.min(panel_sweep[:, :, 0]) - 0.12),
                float(np.max(panel_sweep[:, :, 0]) + 0.12))
    ax.set_ylim(-0.12, max(1.25, max_height + 0.38))
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("Side-view position (m)", color=INK)
    ax.set_ylabel("Height (m)", color=INK)
    ax.set_facecolor("#fbfcfe")
    ax.grid(True, color="#dce3eb", alpha=0.7)
    x_ground = ax.get_xlim()
    ax.axhspan(-0.12, 0, color="#e7ebef", zorder=0)
    ax.plot(x_ground, [0, 0], color=INK, lw=2.2, zorder=2)
    ax.text(x_ground[0] + 0.02, 0.015, "GROUND", fontsize=8, color=MUTED,
            va="bottom", fontweight="bold")
    base_line, = ax.plot([], [], color=INK, lw=7, solid_capstyle="round", zorder=3)
    ax.set_title("Side elevation", loc="left", fontsize=11, color=MUTED, pad=8)

    # Dynamic artists are created once; frames only update their coordinates.
    arm_lines = []
    for color in (BLUE, ORANGE):
        for _ in params.link_lengths:
            (line,) = ax.plot([], [], color=color, lw=3.0, solid_capstyle="round", zorder=4)
            arm_lines.append(line)
    joint_scatter = ax.scatter([], [], s=22, c=INK, edgecolors="white", linewidths=0.55,
                               zorder=6)
    actuator_line, = ax.plot([], [], color=PURPLE, lw=4, solid_capstyle="round", zorder=5)
    trail_line, = ax.plot([], [], color=GREEN, lw=1.7, alpha=0.65, ls="--", zorder=2)
    center_dot, = ax.plot([], [], marker="o", ms=5, color=GREEN, zorder=7)
    panel = Polygon(np.zeros((4, 2)), closed=True, facecolor=GOLD, edgecolor="#725d16",
                    linewidth=2.2, alpha=0.95, zorder=8)
    ax.add_patch(panel)

    metrics_ax.set_xlim(0, 1)
    metrics_ax.set_ylim(0, 1)
    metrics_ax.axis("off")
    metrics_ax.set_facecolor("#f5f7fa")
    metrics_ax.text(0.02, 0.98, "LIVE PERFORMANCE", transform=metrics_ax.transAxes,
                    fontsize=11, fontweight="bold", color=INK, va="top")

    metric_rows = [
        ("HEIGHT", "height", "mm"),
        ("HORIZONTAL DRIFT", "drift", "mm"),
        ("FORCE NOW / PEAK · EST.", "force", "N"),
        ("CRITICAL TRANSMISSION ANGLE", "angle", "°"),
        ("MECHANICAL ADVANTAGE", "ma", "×"),
        ("STROKE COMPLETE", "stroke", "%"),
    ]
    metric_values = {}
    y = 0.87
    for label, key, _unit in metric_rows:
        metrics_ax.text(0.02, y, label, transform=metrics_ax.transAxes,
                        fontsize=7.2, color=MUTED, va="top", fontweight="bold")
        value = metrics_ax.text(0.98, y - 0.018, "—", transform=metrics_ax.transAxes,
                                fontsize=14, color=INK, va="top", ha="right",
                                fontweight="bold")
        metric_values[key] = value
        metrics_ax.plot([0.02, 0.98], [y - 0.09, y - 0.09], transform=metrics_ax.transAxes,
                        color="#dce3eb", lw=0.8, clip_on=False)
        y -= 0.145
    curve_ax.set_facecolor("#fbfcfe")
    curve_ax.set_title("Height through stroke", fontsize=9, color=MUTED, loc="left", pad=4)
    curve_ax.set_xlabel("Stroke (mm)", fontsize=8, color=INK)
    curve_ax.set_ylabel("Height (mm)", fontsize=8, color=INK)
    curve_ax.tick_params(labelsize=7)
    curve_ax.grid(True, color="#dce3eb", alpha=0.65)
    stroke_mm = motion["stroke"] * 1000
    height_mm = motion["height"] * 1000
    curve_ax.set_xlim(float(stroke_mm[0]), max(float(stroke_mm[-1]), 1.0))
    curve_pad = max(25.0, 0.08 * float(np.ptp(height_mm)))
    curve_ax.set_ylim(float(np.min(height_mm) - curve_pad), float(np.max(height_mm) + curve_pad))
    curve_line, = curve_ax.plot([], [], color=BLUE, lw=1.8)
    curve_dot, = curve_ax.plot([], [], marker="o", ms=5, color=ORANGE)

    states = motion["states"]
    center_path = np.array([state["panel_center"] for state in states], dtype=float)
    frame_count = len(states)
    peak_force = float(np.max(motion["force"]))
    # 121 deployment frames plus a brief deployed pause; exported at 16 fps ≈ 8.8 s.
    frame_schedule = np.r_[np.arange(frame_count), np.full(20, frame_count - 1)]

    def update(frame: int) -> tuple:
        index = int(frame_schedule[frame])
        state = states[index]
        critical_angle = float(motion["transmission_angle_deg"][index])
        drift_mm = float(motion["horizontal_drift"][index] * 1000)
        force_n = float(motion["force"][index])
        ma = float(motion["mechanical_advantage"][index])
        stroke_percent = 100 * float(motion["stroke"][index] / motion["stroke"][-1])

        angle_poor = min(critical_angle, 180 - critical_angle) < 20
        link_color = RED if angle_poor else None
        line_index = 0
        for stage in state["stages"]:
            for arm_key in ("arm_a", "arm_b"):
                line = arm_lines[line_index]
                coords = np.asarray(stage[arm_key])
                line.set_data(coords[:, 0], coords[:, 1])
                # Keep crossed arms visually distinct unless an angle warning is active.
                line.set_color(link_color or (BLUE if arm_key == "arm_a" else ORANGE))
                line_index += 1
        joints = []
        for stage in state["stages"]:
            joints.extend([stage["lower_left"], stage["lower_right"],
                           stage["upper_left"], stage["upper_right"], stage["cross"]])
        joint_scatter.set_offsets(np.asarray(joints))
        joint_scatter.set_facecolor(RED if angle_poor else INK)
        base_line.set_data([0, state["span"]], [params.base_height, params.base_height])
        actuator_line.set_data(
            [state["actuator_anchor"][0], state["actuator_end"][0]],
            [state["actuator_anchor"][1], state["actuator_end"][1]],
        )
        center = np.asarray(state["panel_center"])
        panel.set_xy(panel_corners(center, float(state["tilt_rad"]),
                                   params.panel_length, params.panel_thickness))
        trail_line.set_data(center_path[:index + 1, 0], center_path[:index + 1, 1])
        center_dot.set_data([center[0]], [center[1]])

        metric_data = {
            "height": (f"{float(state['height']) * 1000:,.0f} mm", INK),
            "drift": (f"{drift_mm:+.1f} mm", RED if abs(drift_mm) > 30 else GREEN),
            "force": (f"{force_n:,.0f} / {peak_force:,.0f} N",
                      RED if peak_force > 400 else GREEN),
            "angle": (f"{critical_angle:.1f}°", RED if angle_poor else GREEN),
            "ma": (f"{ma:.2f}×", RED if ma < 3.5 else GREEN),
            "stroke": (f"{stroke_percent:.0f}%", INK),
        }
        for key, (text, color) in metric_data.items():
            metric_values[key].set_text(text)
            metric_values[key].set_color(color)
        curve_line.set_data(stroke_mm[:index + 1], height_mm[:index + 1])
        curve_dot.set_data([stroke_mm[index]], [height_mm[index]])
        return tuple(arm_lines + [joint_scatter, base_line, actuator_line, trail_line,
                                  center_dot, panel, curve_line, curve_dot,
                                  *metric_values.values()])

    animation = FuncAnimation(fig, update, frames=len(frame_schedule), interval=50,
                              repeat=True, blit=True, cache_frame_data=False)
    if export:
        output_dir.mkdir(parents=True, exist_ok=True)
        gif_path = output_dir / f"{tag}deployment.gif"
        animation.save(gif_path, writer=PillowWriter(fps=16), dpi=100)
        print(f"Saved {gif_path.resolve()} (1000×562, 16 fps, approximately 8.5 s loop)")
        if shutil.which("ffmpeg"):
            mp4_path = output_dir / f"{tag}deployment.mp4"
            animation.save(mp4_path, writer=FFMpegWriter(fps=16, bitrate=1800), dpi=100)
            print(f"Saved {mp4_path.resolve()}")
        else:
            print("MP4 skipped: ffmpeg is not installed.")
        plt.close(fig)
    else:
        plt.show()
    return animation


def main() -> None:
    """Precompute motion, save verification curves, and show or export the animation."""
    optimized = "--optimized" in sys.argv
    export = "--save" in sys.argv
    params = load_design(optimized)
    motion = simulate_motion(params, n_steps=121)
    print("Precomputed concept-model sweep:")
    for name, value in summarize(params, motion).items():
        print(f"  {name}: {value:.4f}")

    output_dir = Path(__file__).resolve().parents[1] / "outputs"
    tag = "optimized_" if optimized else ""
    plot_path = output_dir / f"{tag}verification_plots.png"
    save_verification_plots(motion, plot_path)
    print(f"Saved {plot_path.resolve()}")
    make_animation(params, motion, tag, output_dir, export)


if __name__ == "__main__":
    main()
