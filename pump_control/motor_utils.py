"""
Pure calculation utilities for syringe/stepper motor conversions.
No ROS dependencies - safe to import anywhere.
"""
import math
from pathlib import Path
from pump_control.motor_config import (
    STEPS_PER_REV,
    MICROSTEPS_PER_STEP,
    LEAD_PITCH_MM,
    SYRINGE_DIAMETER_MM,
)


def _steps_per_mm(
    steps_per_rev: int = STEPS_PER_REV,
    microsteps_per_step: int = MICROSTEPS_PER_STEP,
    lead_pitch_mm: float = LEAD_PITCH_MM,
) -> float:
    """Microsteps per millimetre of linear travel."""
    return (steps_per_rev * microsteps_per_step) / lead_pitch_mm


def ml_to_steps(
    volume_ml: float,
    syringe_diameter_mm: float = SYRINGE_DIAMETER_MM,
    steps_per_rev: int = STEPS_PER_REV,
    microsteps_per_step: int = MICROSTEPS_PER_STEP,
    lead_pitch_mm: float = LEAD_PITCH_MM,
) -> int:
    """Convert a syringe volume (ml) to motor microsteps."""
    area_mm2 = math.pi * (syringe_diameter_mm / 2.0) ** 2
    travel_mm = (volume_ml * 1000.0) / area_mm2
    return round(travel_mm * _steps_per_mm(steps_per_rev, microsteps_per_step, lead_pitch_mm))


def mm_to_steps(
    distance_mm: float,
    steps_per_rev: int = STEPS_PER_REV,
    microsteps_per_step: int = MICROSTEPS_PER_STEP,
    lead_pitch_mm: float = LEAD_PITCH_MM,
) -> int:
    """Convert a linear distance (mm) to motor microsteps."""
    return round(distance_mm * _steps_per_mm(steps_per_rev, microsteps_per_step, lead_pitch_mm))


def steps_to_mm(
    steps: int,
    steps_per_rev: int = STEPS_PER_REV,
    microsteps_per_step: int = MICROSTEPS_PER_STEP,
    lead_pitch_mm: float = LEAD_PITCH_MM,
) -> float:
    """Convert motor microsteps back to linear distance (mm)."""
    return steps / _steps_per_mm(steps_per_rev, microsteps_per_step, lead_pitch_mm)


def steps_to_ml(
    steps: int,
    syringe_diameter_mm: float = SYRINGE_DIAMETER_MM,
    steps_per_rev: int = STEPS_PER_REV,
    microsteps_per_step: int = MICROSTEPS_PER_STEP,
    lead_pitch_mm: float = LEAD_PITCH_MM,
) -> float:
    """Convert motor microsteps back to syringe volume (ml)."""
    travel_mm = steps_to_mm(steps, steps_per_rev, microsteps_per_step, lead_pitch_mm)
    area_mm2 = math.pi * (syringe_diameter_mm / 2.0) ** 2
    volume_ml = (travel_mm * area_mm2) / 1000.0
    return volume_ml


def get_pkg_src_root() -> Path:
    """Return the pump_control source root (contains package.xml + pump_control/).

    Always returns the source directory, not the install directory.
    """
    # Start from this file's location
    candidate = Path(__file__).resolve().parent
    
    # Walk up to find src/pump_control (not install/pump_control)
    for _ in range(10):
        # Check if this is the package root (has package.xml and pump_control/)
        if (candidate / 'package.xml').exists() and (candidate / 'pump_control').is_dir():
            # Make sure we're in the src tree, not install tree
            # Check if path contains 'src/pump_control'
            if '/src/pump_control' in str(candidate):
                return candidate
        candidate = candidate.parent
    
    # Fallback: hardcode source path as last resort
    # Assumes standard ROS2 workspace layout
    fallback = Path.home() / 'ros2_ws' / 'src' / 'pump_control'
    if fallback.exists():
        return fallback
    
    # Final fallback: two levels up from __file__ 
    return Path(__file__).resolve().parent.parent
