"""
Stability classification for drill-string simulations.

Classifies each run as STABLE, OSCILLATORY, STICK_SLIP, or TRANSIENT
based on configurable, documented thresholds. Clearly states that any
threshold is an engineering convention, not a physical constant.
"""

from enum import Enum
from dataclasses import dataclass
from typing import Optional
import numpy as np


class StabilityClass(Enum):
    """Stability classification."""
    
    STABLE = "STABLE"
    """Smooth, near-setpoint rotation. Low velocity variation, minimal sticking."""
    
    OSCILLATORY = "OSCILLATORY"
    """Regular, sustained oscillation. No sticking, but clear oscillatory behavior."""
    
    STICK_SLIP = "STICK_SLIP"
    """Intermittent sticking with sudden slips. Clear stick fraction and large variation."""
    
    TRANSIENT = "TRANSIENT"
    """Simulation did not reach steady state. Classification uncertain."""


@dataclass
class StabilityResult:
    """Result of stability classification."""
    
    classification: StabilityClass
    """Primary classification (STABLE, OSCILLATORY, STICK_SLIP, TRANSIENT)."""
    
    reason: str
    """Human-readable explanation of classification."""
    
    diagnostics: dict
    """Thresholds and metrics used in decision logic."""
    
    confidence: float
    """Confidence level 0–1. Lower if thresholds are borderline."""


def classify_stability(
    steady_state_reached: bool,
    normalized_velocity_variation: float,
    stick_fraction: float,
    omega_bit_std: float,
    dominant_frequency: float,
    dominant_amplitude: float,
    omega_bit_mean: float,
    # Configurable thresholds (engineering conventions)
    threshold_stable_variation: float = 0.05,
    threshold_oscillatory_variation: float = 0.20,
    threshold_stick_fraction_high: float = 0.10,
    threshold_stick_fraction_low: float = 0.01,
    threshold_dominant_amplitude: float = 0.30,
) -> StabilityResult:
    """
    Classify stability based on metrics.
    
    **IMPORTANT:** All thresholds are ENGINEERING CONVENTIONS, not physical constants.
    Different drilling operations may require different thresholds.
    
    Parameters
    ----------
    steady_state_reached : bool
        True if steady state was detected.
    
    normalized_velocity_variation : float
        (omega_max - omega_min) / |omega_mean|. Dimensionless measure of variation.
        0 = perfect stability, ~0.1 = smooth, ~1 = large oscillation, >2 = extreme.
    
    stick_fraction : float
        Fraction of samples with |omega_bit| < stick_threshold. 0 = never stuck, 1 = always.
    
    omega_bit_std : float
        Standard deviation of omega_bit [rad/s].
    
    dominant_frequency : float
        Dominant oscillation frequency [Hz]. -1.0 if none detected.
    
    dominant_amplitude : float
        Amplitude of dominant frequency (0–1, normalized to spectrum peak).
    
    omega_bit_mean : float
        Mean bit angular velocity [rad/s].
    
    # Thresholds (all configurable)
    threshold_stable_variation : float
        Max normalized variation for STABLE classification. Default 0.05 (5%).
        Engineering convention; may vary by drill type and formation.
    
    threshold_oscillatory_variation : float
        Max normalized variation for OSCILLATORY classification. Default 0.20 (20%).
        Anything higher may be classified as STICK_SLIP if sticking is present.
    
    threshold_stick_fraction_high : float
        Threshold for "significant sticking" (STICK_SLIP indicator). Default 0.10 (10%).
    
    threshold_stick_fraction_low : float
        Threshold for "minimal sticking" (OSCILLATORY indicator). Default 0.01 (1%).
    
    threshold_dominant_amplitude : float
        Minimum amplitude of dominant frequency to indicate oscillation. Default 0.30.
    
    Returns
    -------
    StabilityResult
        Classification and supporting diagnostics.
    
    Notes
    -----
    Decision logic:
    1. If steady_state_reached=False → TRANSIENT (uncertain).
    2. If steady_state_reached=True:
       a. If normalized_velocity_variation < threshold_stable_variation:
          → STABLE (smooth rotation)
       b. Else if stick_fraction > threshold_stick_fraction_high:
          → STICK_SLIP (evident sticking)
       c. Else if (dominant_frequency > 0) and (dominant_amplitude > threshold_dominant_amplitude):
          → OSCILLATORY (clear oscillation, minimal sticking)
       d. Else if normalized_velocity_variation < threshold_oscillatory_variation:
          → OSCILLATORY (moderate variation, likely from oscillation)
       e. Else:
          → STICK_SLIP (high variation, unknown cause; assume sticking)
    """
    
    diagnostics = {
        "steady_state_reached": steady_state_reached,
        "normalized_velocity_variation": normalized_velocity_variation,
        "stick_fraction": stick_fraction,
        "omega_bit_std": omega_bit_std,
        "dominant_frequency": dominant_frequency,
        "dominant_amplitude": dominant_amplitude,
        "threshold_stable_variation": threshold_stable_variation,
        "threshold_oscillatory_variation": threshold_oscillatory_variation,
        "threshold_stick_fraction_high": threshold_stick_fraction_high,
        "threshold_stick_fraction_low": threshold_stick_fraction_low,
        "threshold_dominant_amplitude": threshold_dominant_amplitude,
    }
    
    # Step 1: Check steady state
    if not steady_state_reached:
        return StabilityResult(
            classification=StabilityClass.TRANSIENT,
            reason="Simulation did not reach steady state; classification uncertain.",
            diagnostics=diagnostics,
            confidence=0.0,
        )
    
    # Step 2: STABLE check
    if normalized_velocity_variation < threshold_stable_variation:
        return StabilityResult(
            classification=StabilityClass.STABLE,
            reason=f"Smooth rotation. Normalized velocity variation {normalized_velocity_variation:.4f} < {threshold_stable_variation}.",
            diagnostics=diagnostics,
            confidence=0.95,
        )
    
    # Step 3: STICK_SLIP check (high sticking)
    if stick_fraction > threshold_stick_fraction_high:
        return StabilityResult(
            classification=StabilityClass.STICK_SLIP,
            reason=f"Stick-slip behavior detected. Stick fraction {stick_fraction:.3f} > {threshold_stick_fraction_high}. " +
                   f"Bit exhibits frequent periods of near-zero velocity followed by sudden acceleration.",
            diagnostics=diagnostics,
            confidence=0.90,
        )
    
    # Step 4: OSCILLATORY check (clear oscillation signal)
    if dominant_frequency > 0 and dominant_amplitude > threshold_dominant_amplitude:
        return StabilityResult(
            classification=StabilityClass.OSCILLATORY,
            reason=f"Sustained oscillation detected. Dominant frequency {dominant_frequency:.2f} Hz (period {1.0/dominant_frequency:.3f} s). " +
                   f"Amplitude {dominant_amplitude:.3f}. Low sticking (fraction {stick_fraction:.3f}).",
            diagnostics=diagnostics,
            confidence=0.85,
        )
    
    # Step 5: OSCILLATORY check (moderate variation)
    if normalized_velocity_variation < threshold_oscillatory_variation:
        return StabilityResult(
            classification=StabilityClass.OSCILLATORY,
            reason=f"Moderate oscillatory variation. Normalized velocity variation {normalized_velocity_variation:.4f} < {threshold_oscillatory_variation}. " +
                   f"Stick fraction {stick_fraction:.3f} < {threshold_stick_fraction_high} (minimal sticking).",
            diagnostics=diagnostics,
            confidence=0.70,
        )
    
    # Step 6: STICK_SLIP (default for high variation with minimal clear sticking)
    return StabilityResult(
        classification=StabilityClass.STICK_SLIP,
        reason=f"High velocity variation ({normalized_velocity_variation:.4f}) without clear oscillation or high stick fraction. " +
               f"Classified as stick-slip with uncertain mechanism. Recommend manual inspection.",
        diagnostics=diagnostics,
        confidence=0.50,
    )


def print_classification_summary(
    stability_result: StabilityResult,
    rpm_setpoint: float,
    wob: float,
    metrics: Optional[dict] = None,
):
    """
    Print a human-readable classification summary.
    
    Parameters
    ----------
    stability_result : StabilityResult
        Result from classify_stability.
    
    rpm_setpoint : float
        Speed setpoint [RPM].
    
    wob : float
        Weight on bit [kN].
    
    metrics : dict, optional
        Additional metrics to include (e.g., solver diagnostics).
    """
    
    print("\n" + "=" * 70)
    print(f"STABILITY CLASSIFICATION")
    print("=" * 70)
    print(f"RPM Setpoint:           {rpm_setpoint:.1f} RPM")
    print(f"Weight on Bit:          {wob:.1f} kN")
    print(f"Classification:         {stability_result.classification.value}")
    print(f"Confidence:             {stability_result.confidence:.1%}")
    print(f"Reason:                 {stability_result.reason}")
    print()
    
    if metrics:
        diag = stability_result.diagnostics
        print("Metrics:")
        print(f"  Velocity variation:   {diag.get('normalized_velocity_variation', -1):.4f}")
        print(f"  Stick fraction:       {diag.get('stick_fraction', -1):.3f}")
        print(f"  Velocity std:         {diag.get('omega_bit_std', -1):.6f} rad/s")
        if diag.get('dominant_frequency', -1) > 0:
            print(f"  Dominant freq:        {diag['dominant_frequency']:.2f} Hz (period {1.0/diag['dominant_frequency']:.3f} s)")
        print()
    
    print("=" * 70 + "\n")
