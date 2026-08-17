"""
Steady-state detection for drill-string angular velocity.

Uses a sliding-window approach comparing consecutive windows of omega_bit
to detect convergence to steady state. Does not discard an arbitrary
transient; classifies the entire trajectory as STEADY or TRANSIENT.
"""

import numpy as np
from dataclasses import dataclass
from typing import Tuple, Optional


@dataclass
class SteadyStateResult:
    """Result of steady-state detection."""
    
    reached: bool
    """True if convergence detected; False if transient throughout."""
    
    start_time: float
    """Time at which steady state is detected [s]. -1.0 if not reached."""
    
    start_index: int
    """Index in omega_bit array where steady state begins. -1 if not reached."""
    
    reason: str
    """Human-readable explanation."""
    
    diagnostics: dict
    """Additional metrics: window_size, window_count, threshold, etc."""


def detect_steady_state(
    t: np.ndarray,
    omega_bit: np.ndarray,
    window_size: float = 1.0,
    tolerance: float = 0.02,
    min_windows: int = 3,
) -> SteadyStateResult:
    """
    Detect steady-state convergence using sliding-window analysis.
    
    Algorithm:
    1. Divide omega_bit into sliding windows of duration window_size [s].
    2. For each consecutive pair of windows, compute mean and std.
    3. If both windows have low relative variation AND their means are close,
       consider them "steady" windows.
    4. If min_windows consecutive steady windows are detected, flag start.
    
    Parameters
    ----------
    t : np.ndarray
        Time vector [s].
    
    omega_bit : np.ndarray
        Bit angular velocity [rad/s].
    
    window_size : float
        Duration of each sliding window [s]. Default 1.0 s.
        Increase for slow transients, decrease for fast oscillations.
    
    tolerance : float
        Convergence tolerance as a fraction of running mean. Default 0.02 (2%).
        If std(window) / mean(window) < tolerance for consecutive windows,
        consider them converged.
    
    min_windows : int
        Number of consecutive steady windows required to declare steady state.
        Default 3.
    
    Returns
    -------
    SteadyStateResult
        Steady-state detection result.
    
    Raises
    ------
    ValueError
        If inputs are invalid (wrong array sizes, negative parameters, etc.).
    """
    
    if len(t) != len(omega_bit):
        raise ValueError(f"t and omega_bit must have same length: {len(t)} vs {len(omega_bit)}")
    
    if len(t) < 2:
        raise ValueError(f"Need at least 2 time points; got {len(t)}")
    
    if window_size <= 0:
        raise ValueError(f"window_size must be > 0, got {window_size}")
    
    if tolerance <= 0 or tolerance >= 1:
        raise ValueError(f"tolerance must be in (0, 1), got {tolerance}")
    
    if min_windows < 1:
        raise ValueError(f"min_windows must be >= 1, got {min_windows}")
    
    # Compute sampling interval (assume roughly uniform)
    dt = np.mean(np.diff(t))
    window_points = max(2, int(np.ceil(window_size / dt)))
    
    # Extract sliding windows
    windows = []
    window_times = []
    
    for start_idx in range(len(omega_bit) - window_points + 1):
        end_idx = start_idx + window_points
        window_data = omega_bit[start_idx:end_idx]
        window_t = t[start_idx]
        
        windows.append(window_data)
        window_times.append(window_t)
    
    if len(windows) < 2:
        return SteadyStateResult(
            reached=False,
            start_time=-1.0,
            start_index=-1,
            reason="Simulation duration too short to resolve multiple windows",
            diagnostics={
                "window_size": window_size,
                "window_points": window_points,
                "window_count": len(windows),
                "dt": dt,
            },
        )
    
    # Analyze window sequences for convergence
    steady_window_count = 0
    steady_start_idx = -1
    
    for i in range(len(windows) - 1):
        w1 = windows[i]
        w2 = windows[i + 1]
        
        mean1 = np.mean(w1)
        std1 = np.std(w1)
        mean2 = np.mean(w2)
        std2 = np.std(w2)
        
        # Avoid division by zero
        if abs(mean1) < 1e-6 or abs(mean2) < 1e-6:
            relative_var_1 = std1 / (1e-6) if std1 > 0 else 0
            relative_var_2 = std2 / (1e-6) if std2 > 0 else 0
        else:
            relative_var_1 = std1 / abs(mean1)
            relative_var_2 = std2 / abs(mean2)
        
        # Check convergence criteria:
        # 1. Both windows have low internal variation
        # 2. Their means are close
        low_var_1 = relative_var_1 < tolerance
        low_var_2 = relative_var_2 < tolerance
        means_close = abs(mean2 - mean1) / (abs(mean1) + 1e-6) < tolerance
        
        is_steady = low_var_1 and low_var_2 and means_close
        
        if is_steady:
            steady_window_count += 1
            if steady_window_count == 1:
                # Record first steady window start
                steady_start_idx = i
        else:
            # Reset counter on non-steady window
            steady_window_count = 0
            steady_start_idx = -1
        
        # Check if we've found enough consecutive steady windows
        if steady_window_count >= min_windows:
            # Convert window index to time and state index
            start_time = window_times[steady_start_idx]
            # Find nearest time index in original t array
            start_array_idx = np.argmin(np.abs(t - start_time))
            
            return SteadyStateResult(
                reached=True,
                start_time=float(start_time),
                start_index=int(start_array_idx),
                reason=f"Steady state detected: {steady_window_count} consecutive windows " +
                       f"below {tolerance*100:.1f}% variation threshold",
                diagnostics={
                    "window_size": window_size,
                    "window_points": window_points,
                    "window_count": len(windows),
                    "steady_windows_required": min_windows,
                    "final_relative_variation": float(relative_var_2),
                    "mean_bit_velocity": float(mean2),
                    "dt": float(dt),
                },
            )
    
    # No convergence found
    return SteadyStateResult(
        reached=False,
        start_time=-1.0,
        start_index=-1,
        reason=f"No steady state detected within {t[-1]:.2f} s simulation",
        diagnostics={
            "window_size": window_size,
            "window_points": window_points,
            "window_count": len(windows),
            "tolerance": tolerance,
            "min_windows_required": min_windows,
            "dt": float(dt),
        },
    )
