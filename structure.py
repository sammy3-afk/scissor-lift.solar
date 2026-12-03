"""First-pass beam/truss estimates for scissor-lift links.

This module uses idealized two-force scissor members plus a conservative beam
bending estimate. It is a learning aid, not finite-element validation.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import numpy as np

from kinematics import Design


@dataclass(frozen=True)
class RectangularTube:
    """Rectangular hollow section; dimensions are SI units."""
    outer_width: float = 0.010       # m, in-plane weak dimension
    outer_height: float = 0.020      # m
    wall: float = 0.0015            # m
    elastic_modulus: float = 69e9    # Pa, aluminium alloy nominal value
    yield_strength: float = 241e6    # Pa, conservative minimum for 6061-T6 extrusion
    material_name: str = "Aluminium 6061-T6"
    end_factor: float = 1.0          # pinned-pinned Euler model

    def __post_init__(self) -> None:
        if self.outer_width <= 0 or self.outer_height <= 0 or self.wall <= 0:
            raise ValueError("Tube dimensions must be positive")
        if 2 * self.wall >= min(self.outer_width, self.outer_height):
            raise ValueError("Tube wall must leave a hollow interior")
        if self.elastic_modulus <= 0 or self.yield_strength <= 0 or self.end_factor <= 0:
            raise ValueError("Material and end-factor values must be positive")

    @property
    def area(self) -> float:
        wi, hi = self.outer_width - 2 * self.wall, self.outer_height - 2 * self.wall
        return self.outer_width * self.outer_height - wi * hi

    @property
    def moments_of_inertia(self) -> tuple[float, float]:
        wi, hi = self.outer_width - 2 * self.wall, self.outer_height - 2 * self.wall
        ix = (self.outer_width * self.outer_height**3 - wi * hi**3) / 12
        iy = (self.outer_height * self.outer_width**3 - hi * wi**3) / 12
        return ix, iy

    @property
    def weak_moment(self) -> float:
        return min(self.moments_of_inertia)

    @property
    def worst_bending_section_modulus(self) -> float:
        ix, iy = self.moments_of_inertia
        # Take the more conservative c/I of the two section orientations.
        return max((self.outer_height / 2) / ix, (self.outer_width / 2) / iy)


def structural_check(
    params: Design,
    forces: dict[str, float],
    geometry: dict[str, Any],
    section: RectangularTube = RectangularTube(),
) -> dict[str, Any]:
    """Estimate member loads, stress, buckling, and platform deflection.

    ``forces`` requires ``vertical_N`` (design-factor weight) and
    ``horizontal_N`` (wind estimate); ``actuator_N`` is recorded for context.
    ``geometry`` is one precomputed state from ``compute_configuration``.

    Assumptions: each X pair shares vertical and horizontal forces equally; links
    are pin-ended two-force members for axial stress; half the wind load per stage
    acts as a uniformly distributed transverse load on each member. The wind
    overturning couple, holes, pins, slider friction, joints, welds, local wall
    buckling, and dynamic effects are not represented.
    """
    vertical = float(forces["vertical_N"])
    horizontal = abs(float(forces.get("horizontal_N", 0.0)))
    actuator_force = float(forces.get("actuator_N", 0.0))
    span = float(geometry["span"])
    if vertical < 0 or span <= 0:
        raise ValueError("Vertical design force must be nonnegative and span positive")

    members = []
    vertical_deflection = 0.0
    lateral_deflection = 0.0
    for stage_index, length in enumerate(params.link_lengths, start=1):
        rise = math.sqrt(length**2 - span**2)
        sin_angle, cos_angle = rise / length, span / length
        # Worst wind sign increases the axial load in one diagonal.
        axial = vertical / (2 * sin_angle) + horizontal / (2 * cos_angle)
        transverse_per_member = horizontal / 2
        moment = transverse_per_member * length / 8  # UDL: Mmax = q L^2 / 8
        axial_stress = axial / section.area
        bending_stress = moment * section.worst_bending_section_modulus
        combined_stress = abs(axial_stress) + abs(bending_stress)
        euler_load = (math.pi**2 * section.elastic_modulus * section.weak_moment
                      / (section.end_factor * length)**2)
        yield_sf = section.yield_strength / combined_stress if combined_stress else math.inf
        buckling_sf = euler_load / axial if axial else math.inf
        member_lateral = (5 * transverse_per_member * length**3
                          / (384 * section.elastic_modulus * section.weak_moment))
        stage_vertical = axial * length**2 / (section.area * section.elastic_modulus * rise)
        vertical_deflection += stage_vertical
        lateral_deflection += member_lateral
        for diagonal in ("A", "B"):
            members.append({
                "link_id": f"S{stage_index}-{diagonal}",
                "stage": stage_index,
                "axial_force_N": axial,
                "bending_moment_Nm": moment,
                "axial_stress_Pa": axial_stress,
                "bending_stress_Pa": bending_stress,
                "max_stress_Pa": combined_stress,
                "yield_safety_factor": yield_sf,
                "euler_load_N": euler_load,
                "buckling_safety_factor": buckling_sf,
                "safety_factor": min(yield_sf, buckling_sf),
                "lateral_deflection_m": member_lateral,
                "length_m": length,
            })

    max_stress = max(member["max_stress_Pa"] for member in members)
    max_link_deflection = max(member["lateral_deflection_m"] for member in members)
    platform_resultant = math.hypot(vertical_deflection, lateral_deflection)
    return {
        "members": members,
        "max_stress_Pa": max_stress,
        "max_yield_safety_factor": min(m["yield_safety_factor"] for m in members),
        "min_euler_safety_factor": min(m["buckling_safety_factor"] for m in members),
        "min_overall_safety_factor": min(m["safety_factor"] for m in members),
        "panel_vertical_deflection_m": vertical_deflection,
        "panel_lateral_deflection_m": lateral_deflection,
        "panel_resultant_deflection_m": platform_resultant,
        "max_link_lateral_deflection_m": max_link_deflection,
        "actuator_force_N": actuator_force,
        "design_vertical_force_N": vertical,
        "horizontal_force_N": horizontal,
        "span_m": span,
    }


def structural_sweep(
    params: Design,
    motion: dict[str, np.ndarray],
    section: RectangularTube = RectangularTube(),
) -> dict[str, Any]:
    """Apply ``structural_check`` to every precomputed motion state."""
    design_vertical = params.design_factor * params.panel_mass * params.gravity
    checks = []
    for index, geometry in enumerate(motion["states"]):
        checks.append(structural_check(
            params,
            {"vertical_N": design_vertical,
             "horizontal_N": params.wind_force,
             "actuator_N": float(motion["force"][index])},
            geometry,
            section,
        ))
    max_stress_index = int(np.argmax([c["max_stress_Pa"] for c in checks]))
    max_deflection_index = int(np.argmax([c["panel_resultant_deflection_m"] for c in checks]))
    return {
        "checks": checks,
        "max_stress_index": max_stress_index,
        "max_deflection_index": max_deflection_index,
        "max_stress_Pa": checks[max_stress_index]["max_stress_Pa"],
        "max_deflection_m": max(c["panel_resultant_deflection_m"] for c in checks),
        "max_link_lateral_deflection_m": max(c["max_link_lateral_deflection_m"] for c in checks),
        "min_yield_safety_factor": min(c["max_yield_safety_factor"] for c in checks),
        "min_euler_safety_factor": min(c["min_euler_safety_factor"] for c in checks),
        "min_overall_safety_factor": min(c["min_overall_safety_factor"] for c in checks),
        "section": section,
    }
