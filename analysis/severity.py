"""
Stick-slip severity metrics computed over steady-state region.

Computes multiple diagnostics without collapsing to a single number:
- Standard deviation of omega_bit
- Normalized variation (omega_max - omega_min) / |omega_mean|
- Torque amplitude (friction torque max - min)
- Stick fraction (fraction of samples with |omega_bit| below threshold)
- Dominant oscillation frequency (FFT analysis)
"""

import numpy as np
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass
class SeverityMetrics:
    """Stick-slip severity metrics."""
    
    # Velocity statistics
    omega_bit_mean: float
    """Mean bit angular velocity over steady-state region [rad/s]."""
    
    omega_bit_std: float
    """Standard deviation of bit angular velocity [rad/s]."""
    
    omega_bit_min: float
    """Minimum bit angular velocity [rad/s]."""
    
    omega_bit_max: float
    """Maximum bit angular velocity [rad/s]."""
    
    normalized_velocity_variation: float
    """(omega_max - omega_min) / |omega_mean|, dimensionless. 
    0 = perfectly stable rotation, large = high variation."""
    
    # Torque statistics
    T_friction_amplitude: float
    """Max - min of friction torque [N·m]."""
    
    T_friction_mean: float
    """Mean friction torque [N·m]."""
    
    # Stick detection
    stick_fraction: float
    """Fraction of samples with |omega_bit| < stick_threshold. 
    0 = no sticking, 1 = always stuck."""
    
    stick_threshold: float
    """Angular velocity threshold for detecting "sticking" [rad/s]."""
    
    # Frequency content
    dominant_frequency: float
    """Dominant oscillation frequency [Hz]. -1.0 if no clear oscillation."""
    
    dominant_frequency_period: float
    """Period of dominant oscillation [s]. -1.0 if no clear oscillation."""
    
    dominant_amplitude: float
    """Amplitude of dominant frequency component (normalized to max spectrum value)."""
    
    # Metadata
    sample_count: int
    """Number of samples in steady-state region."""
    
    dt: float
    """Average sampling interval [s]."""


def compute_severity_metrics(
    t: np.ndarray,
    omega_bit: np.ndarray,
    T_friction: np.ndarray,
    steady_state_start_idx: Optional[int] = None,
    stick_threshold: float = 0.5,
) -> SeverityMetrics:
    """
    Compute stick-slip severity metrics over steady-state region.
    
    Parameters
    ----------
    t : np.ndarray
        Time vector [s].
    
    omega_bit : np.ndarray
        Bit angular velocity [rad/s].
    
    T_friction : np.ndarray
        Friction torque [N·m].
    
    steady_state_start_idx : int, optional
        Index where steady state begins. If None, use entire trajectory.
    
    stick_threshold : float
        Angular velocity threshold below which bit is considered "stuck" [rad/s].
        Default 0.5 rad/s. Increase for slow rotation, decrease for fast.
    
    Returns
    -------
    SeverityMetrics
        Complete set of metrics.
    
    Raises
    ------
    ValueError
        If inputs are invalid or incompatible.
    """
    
    if len(t) != len(omega_bit) or len(t) != len(T_friction):
        raise ValueError(f"Input arrays must have same length: t={len(t)}, omega_bit={len(omega_bit)}, T_friction={len(T_friction)}")
    
    if len(t) < 2:
        raise ValueError(f"Need at least 2 time points; got {len(t)}")
    
    if stick_threshold < 0:
        raise ValueError(f"stick_threshold must be >= 0, got {stick_threshold}")
    
    # Select steady-state region
    if steady_state_start_idx is None:
        steady_state_start_idx = 0
    
    if steady_state_start_idx < 0 or steady_state_start_idx >= len(t):
        raise ValueError(f"steady_state_start_idx out of bounds: {steady_state_start_idx} not in [0, {len(t)})")
    
    t_ss = t[steady_state_start_idx:]
    omega_ss = omega_bit[steady_state_start_idx:]
    T_friction_ss = T_friction[steady_state_start_idx:]
    
    # Basic velocity statistics
    omega_mean = np.mean(omega_ss)
    omega_std = np.std(omega_ss)
    omega_min = np.min(omega_ss)
    omega_max = np.max(omega_ss)
    
    # Normalized variation
    if abs(omega_mean) > 1e-6:
        normalized_var = (omega_max - omega_min) / abs(omega_mean)
    else:
        normalized_var = 0.0 if abs(omega_max - omega_min) < 1e-6 else float('inf')
    
    # Torque statistics
    T_friction_amplitude = np.max(T_friction_ss) - np.min(T_friction_ss)
    T_friction_mean = np.mean(T_friction_ss)
    
    # Stick fraction (samples where |omega| < threshold)
    stick_count = np.sum(np.abs(omega_ss) < stick_threshold)
    stick_frac = float(stick_count) / len(omega_ss) if len(omega_ss) > 0 else 0.0
    
    # Dominant frequency via FFT
    dt = np.mean(np.diff(t_ss))
    
    # Remove mean (DC component) before FFT
    omega_detrended = omega_ss - omega_mean
    
    # Compute FFT
    fft_vals = np.fft.fft(omega_detrended)
    freqs = np.fft.fftfreq(len(omega_detrended), dt)
    
    # Only look at positive frequencies
    positive_freqs = freqs[:len(freqs) // 2]
    spectrum = np.abs(fft_vals[:len(freqs) // 2])
    
    # Exclude DC bin (freq ≈ 0)
    dc_threshold = 0.1  # rad/s, exclude very low frequencies
    valid_idx = positive_freqs > dc_threshold
    
    if np.any(valid_idx):
        spectrum_valid = spectrum[valid_idx]
        freqs_valid = positive_freqs[valid_idx]
        
        # Find peak
        peak_idx = np.argmax(spectrum_valid)
        dominant_freq = float(freqs_valid[peak_idx])
        dominant_period = 1.0 / dominant_freq if dominant_freq > 0 else -1.0
        dominant_ampl = float(spectrum_valid[peak_idx]) / (np.max(spectrum_valid) + 1e-10)
    else:
        dominant_freq = -1.0
        dominant_period = -1.0
        dominant_ampl = 0.0
    
    # Sample count and metadata
    sample_count = len(omega_ss)
    
    result = SeverityMetrics(
        omega_bit_mean=float(omega_mean),
        omega_bit_std=float(omega_std),
        omega_bit_min=float(omega_min),
        omega_bit_max=float(omega_max),
        normalized_velocity_variation=float(normalized_var),
        T_friction_amplitude=float(T_friction_amplitude),
        T_friction_mean=float(T_friction_mean),
        stick_fraction=float(stick_frac),
        stick_threshold=stick_threshold,
        dominant_frequency=dominant_freq,
        dominant_frequency_period=dominant_period,
        dominant_amplitude=dominant_ampl,
        sample_count=sample_count,
        dt=float(dt),
    )
    
    return result
