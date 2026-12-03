"""Parametric geometry and quasi-static estimates for a stacked scissor lift.

This is a concept model. Identical stages are assumed synchronized, and panel
tilt follows a prescribed schedule. The model does not replace a force analysis
of a detailed, buildable linkage.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import numpy as np


@dataclass(frozen=True)
class Design:
    # Linkage geometry (metres)
    link_lengths: tuple[float, ...] = (0.50, 0.50)
    base_span: float = 0.495
    deployed_span: float = 0.22
    base_height: float = 0.03
    # Linear actuator anchor relative to the left base pivot, metres
    actuator_anchor_x: float = -0.04
    actuator_anchor_z: float = 0.10
    moving_attach_x: float = 0.0  # offset from the right lower slider
    moving_attach_z: float = 0.0
    # Panel and load
    panel_length: float = 1.00
    panel_width: float = 0.60
    panel_thickness: float = 0.04
    panel_mass: float = 12.0
    design_factor: float = 1.5
    wind_force: float = 50.0
    gravity: float = 9.81
    tilt_degrees: float = 38.0
    singular_angle_limit_deg: float = 15.0

    @property
    def stages(self) -> int:
        return len(self.link_lengths)

    @property
    def stowed_actuator_length(self) -> float:
        return self._actuator_length(self.base_span)

    @property
    def deployed_actuator_length(self) -> float:
        return self._actuator_length(self.deployed_span)

    @property
    def actuator_stroke(self) -> float:
        """Available stroke, defined positive in the raising direction."""
        return self.stowed_actuator_length - self.deployed_actuator_length

    def _actuator_length(self, span: float) -> float:
        x = span + self.moving_attach_x - self.actuator_anchor_x
        z = self.moving_attach_z - self.actuator_anchor_z
        return math.hypot(x, z)

    def __post_init__(self) -> None:
        if not self.link_lengths or any(length <= 0 for length in self.link_lengths):
            raise ValueError("link_lengths must contain positive lengths")
        if not 0 < self.deployed_span < self.base_span:
            raise ValueError("deployed_span must be positive and less than base_span")
        for span in (self.base_span, self.deployed_span):
            if any(span >= length for length in self.link_lengths):
                raise ValueError("each pivot span must be shorter than every arm")
        if self.panel_mass <= 0 or self.design_factor <= 0 or self.gravity <= 0:
            raise ValueError("mass, design factor, and gravity must be positive")
        if self._actuator_length(self.base_span) <= self._actuator_length(self.deployed_span):
            raise ValueError("actuator length must decrease as the lift deploys")


def _span_from_stroke(params: Design, actuator_stroke: float) -> float:
    """Invert actuator length geometry by bisection for the slider span."""
    if not 0 <= actuator_stroke <= params.actuator_stroke:
        raise ValueError(f"actuator_stroke must lie in [0, {params.actuator_stroke:.4f}] m")
    target_length = params.stowed_actuator_length - actuator_stroke
    lo, hi = params.deployed_span, params.base_span
    for _ in range(60):
        mid = (lo + hi) / 2
        # Cylinder length grows with span; target determines a unique span.
        if params._actuator_length(mid) < target_length:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def compute_configuration(params: Design, actuator_stroke: float) -> dict[str, Any]:
    """Return all side-view joints and derived pose at an actuator stroke.

    ``actuator_stroke`` is zero when stowed and reaches ``params.actuator_stroke``
    when deployed. The scissor stages are identical and synchronized.
    """
    span = _span_from_stroke(params, actuator_stroke)
    joints: dict[str, np.ndarray] = {
        "base_left": np.array([0.0, params.base_height]),
        "base_right": np.array([span, params.base_height]),
    }
    stages = []
    z = params.base_height
    for index, length in enumerate(params.link_lengths):
        rise = math.sqrt(length**2 - span**2)
        stage = {
            "lower_left": np.array([0.0, z]),
            "lower_right": np.array([span, z]),
            "upper_left": np.array([0.0, z + rise]),
            "upper_right": np.array([span, z + rise]),
            "cross": np.array([span / 2, z + rise / 2]),
        }
        stage["arm_a"] = np.stack((stage["lower_left"], stage["upper_right"]))
        stage["arm_b"] = np.stack((stage["lower_right"], stage["upper_left"]))
        for name, point in stage.items():
            if isinstance(point, np.ndarray) and point.shape == (2,):
                joints[f"stage_{index + 1}_{name}"] = point
        stages.append(stage)
        z += rise

    center = np.array([span / 2, z])
    deployment = actuator_stroke / params.actuator_stroke
    tilt = math.radians(params.tilt_degrees) * deployment
    # Included angle between the crossed arms at each stage center joint.
    transmission_angles = [
        2 * math.degrees(math.atan2(math.sqrt(length**2 - span**2), span))
        for length in params.link_lengths
    ]
    critical_angle = min(transmission_angles,
                         key=lambda value: min(value, 180 - value))
    actuator_end = np.array([
        span + params.moving_attach_x,
        params.base_height + params.moving_attach_z,
    ])
    actuator_anchor = np.array([params.actuator_anchor_x,
                                params.base_height + params.actuator_anchor_z])
    return {
        "actuator_stroke": float(actuator_stroke),
        "span": span,
        "height": z,
        "panel_center": center,
        "tilt_rad": tilt,
        "horizontal_drift": float(center[0] - params.base_span / 2),
        "transmission_angles_deg": transmission_angles,
        "transmission_angle_deg": critical_angle,
        "near_singular": min(critical_angle, 180 - critical_angle)
                          < params.singular_angle_limit_deg,
        "actuator_anchor": actuator_anchor,
        "actuator_end": actuator_end,
        "actuator_length": params._actuator_length(span),
        "joints": joints,
        "stages": stages,
    }


def simulate_motion(params: Design, n_steps: int = 100) -> dict[str, np.ndarray]:
    """Sweep actuator stroke and return pose, force, and transmission arrays.

    Actuator force uses virtual work on the 1.5x gravity load plus the worst
    resisting work from the specified horizontal wind force. It is a quasi-static
    estimate and omits friction, inertia, joint losses, and panel tilt torque.
    """
    if n_steps < 3:
        raise ValueError("n_steps must be at least 3")
    strokes = np.linspace(0.0, params.actuator_stroke, n_steps)
    states = [compute_configuration(params, float(s)) for s in strokes]
    heights = np.array([state["height"] for state in states])
    centers_x = np.array([state["panel_center"][0] for state in states])
    angles = np.array([state["transmission_angle_deg"] for state in states])
    # Derivatives with respect to actuator stroke are the virtual-work ratios.
    dh_ds = np.gradient(heights, strokes, edge_order=2)
    dx_ds = np.gradient(centers_x, strokes, edge_order=2)
    output_load = params.design_factor * params.panel_mass * params.gravity
    force = output_load * np.abs(dh_ds) + params.wind_force * np.abs(dx_ds)
    ma = np.divide(output_load, force, out=np.full_like(force, np.inf), where=force > 0)
    path_error = centers_x - centers_x[0]
    return {
        "stroke": strokes,
        "height": heights,
        "horizontal_drift": centers_x - centers_x[0],
        "force": force,
        "mechanical_advantage": ma,
        "transmission_angle_deg": angles,
        "near_singular": np.array([s["near_singular"] for s in states]),
        "path_error": path_error,
        "states": np.array(states, dtype=object),
    }


def summarize(params: Design, motion: dict[str, np.ndarray] | None = None) -> dict[str, float]:
    motion = motion or simulate_motion(params)
    return {
        "stowed_height_m": float(motion["height"][0]),
        "deployed_height_m": float(motion["height"][-1]),
        "actuator_stroke_m": float(motion["stroke"][-1]),
        "max_actuator_force_N": float(np.max(motion["force"])),
        "max_horizontal_drift_m": float(np.max(np.abs(motion["horizontal_drift"]))),
        "min_transmission_angle_deg": float(np.min(motion["transmission_angle_deg"])),
        "near_singular_samples": float(np.count_nonzero(motion["near_singular"])),
        "mean_mechanical_advantage_upper_third": float(
            np.mean(motion["mechanical_advantage"][int(2 * len(motion["stroke"]) / 3):])
        ),
    }
