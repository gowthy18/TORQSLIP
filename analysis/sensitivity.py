"""
Sensitivity analysis for drill-string model parameters.

For each parameter, computes how variations affect:
- Severity factor
- Velocity variation
- Stick fraction
- Torque amplitude
- Dominant frequency
- Classification

Methods:
- One-at-a-time parameter variation (nominal ± 50%, ± 25%)
- Compute metrics over steady-state or best available window
- Compare to nominal case
- Track changes in natural frequency and stability boundaries
"""

import numpy as np
import pandas as pd
from typing import Dict, List, Tuple, Optional
from dataclasses import dataclass, asdict
from copy import deepcopy
import sys
from pathlib import Path

# Add workspace root to path
workspace_root = Path(__file__).parent.parent
sys.path.insert(0, str(workspace_root))

from physics.parameters import DrillStringParameters
from simulation.simulation import run_simulation
from analysis.severity import compute_severity_metrics, SeverityMetrics
from analysis.stability import classify_stability, StabilityClass


@dataclass
class SensitivityResult:
    """
    Result of sensitivity analysis for a single parameter variation.
    """
    parameter_name: str
    parameter_value: float
    parameter_variation_percent: float
    rpm: float
    wob: float
    severity_factor: float
    velocity_variation: float
    stick_fraction: float
    torque_amplitude: float
    dominant_frequency: float
    classification: str
    solver_success: bool
    reason: str = ""


class SensitivityAnalyzer:
    """
    Performs one-at-a-time parameter sensitivity analysis.
    
    Usage:
        analyzer = SensitivityAnalyzer(baseline_params)
        results = analyzer.analyze_parameter(
            param_name="k_t",
            rpm=100,
            wob=100,
            variations=[-50, -25, 0, 25, 50]  # percent
        )
    """
    
    def __init__(self, baseline_params: DrillStringParameters, 
                 t_span: float = 10.0, max_step: float = 0.01):
        """
        Initialize sensitivity analyzer.
        
        Args:
            baseline_params: Nominal parameter set
            t_span: Simulation duration [s]
            max_step: Maximum solver timestep [s]
        """
        self.baseline_params = baseline_params
        self.t_span = t_span
        self.max_step = max_step
    
    def analyze_parameter(self, 
                         param_name: str, 
                         rpm: float, 
                         wob: float,
                         variations: List[float] = None) -> List[SensitivityResult]:
        """
        One-at-a-time sensitivity for a single parameter.
        
        Args:
            param_name: Parameter to vary (e.g., "k_t", "I_bit", "mu_static")
            rpm: Operating point RPM
            wob: Operating point WOB [kN]
            variations: Percentage variations [%] (default: [-50, -25, 0, 25, 50])
        
        Returns:
            List of SensitivityResult objects
        
        Raises:
            ValueError: If parameter not found or invalid variation range
        """
        if variations is None:
            variations = [-50, -25, 0, 25, 50]
        
        # Validate parameter exists
        if not hasattr(self.baseline_params, param_name):
            raise ValueError(f"Parameter '{param_name}' not found in DrillStringParameters")
        
        baseline_value = getattr(self.baseline_params, param_name)
        if baseline_value is None or baseline_value == 0:
            raise ValueError(f"Parameter '{param_name}' has invalid baseline value: {baseline_value}")
        
        results = []
        
        for variation_pct in variations:
            # Compute varied value
            varied_value = baseline_value * (1.0 + variation_pct / 100.0)
            
            # Skip invalid ranges for certain parameters
            if param_name in ["I_top", "I_bit", "k_t", "c_t", "bit_radius"] and varied_value <= 0:
                results.append(SensitivityResult(
                    parameter_name=param_name,
                    parameter_value=varied_value,
                    parameter_variation_percent=variation_pct,
                    rpm=rpm,
                    wob=wob,
                    severity_factor=np.nan,
                    velocity_variation=np.nan,
                    stick_fraction=np.nan,
                    torque_amplitude=np.nan,
                    dominant_frequency=np.nan,
                    classification="INVALID",
                    solver_success=False,
                    reason=f"Non-positive value: {varied_value}"
                ))
                continue
            
            # Create modified parameters
            from dataclasses import replace
            params = replace(self.baseline_params, **{param_name: varied_value})
            params.rpm_setpoint = rpm
            params.WOB = wob
            
            # Run simulation
            try:
                result = run_simulation(
                    rpm_setpoint=rpm,
                    wob=wob,
                    params=params,
                    t_end=self.t_span,
                    max_step=self.max_step,
                    method="RK45"
                )
                
                t = result.t
                omega_bit = result.omega_bit
                T_friction = result.T_friction
                
                # Compute metrics
                metrics_result = compute_severity_metrics(t, omega_bit, T_friction)
                
                # Call classify_stability with correct parameters
                stability_result = classify_stability(
                    steady_state_reached=False,  # Debug grid data is all transient
                    normalized_velocity_variation=metrics_result.normalized_velocity_variation,
                    stick_fraction=metrics_result.stick_fraction,
                    omega_bit_std=metrics_result.omega_bit_std,
                    dominant_frequency=metrics_result.dominant_frequency,
                    dominant_amplitude=metrics_result.dominant_amplitude,
                    omega_bit_mean=metrics_result.omega_bit_mean
                )
                classification = stability_result.classification.value
                
                # Compute severity factor
                severity_factor = np.sqrt(metrics_result.normalized_velocity_variation**2 + 
                                         (metrics_result.stick_fraction**2) * 0.25)
                
                result = SensitivityResult(
                    parameter_name=param_name,
                    parameter_value=varied_value,
                    parameter_variation_percent=variation_pct,
                    rpm=rpm,
                    wob=wob,
                    severity_factor=severity_factor,
                    velocity_variation=metrics_result.normalized_velocity_variation,
                    stick_fraction=metrics_result.stick_fraction,
                    torque_amplitude=metrics_result.T_friction_amplitude,
                    dominant_frequency=metrics_result.dominant_frequency,
                    classification=classification,
                    solver_success=True,
                    reason="OK"
                )
            except Exception as e:
                result = SensitivityResult(
                    parameter_name=param_name,
                    parameter_value=varied_value,
                    parameter_variation_percent=variation_pct,
                    rpm=rpm,
                    wob=wob,
                    severity_factor=np.nan,
                    velocity_variation=np.nan,
                    stick_fraction=np.nan,
                    torque_amplitude=np.nan,
                    dominant_frequency=np.nan,
                    classification="ERROR",
                    solver_success=False,
                    reason=str(e)[:100]
                )
            
            results.append(result)
        
        return results
    
    def compute_sensitivity_index(self, results: List[SensitivityResult],
                                  metric: str = "severity_factor") -> float:
        """
        Compute normalized sensitivity index for a parameter.
        
        Index = (max - min) / baseline, where baseline = median at 0% variation.
        
        Args:
            results: Results from analyze_parameter()
            metric: Metric to evaluate ("severity_factor", "velocity_variation", etc.)
        
        Returns:
            Normalized sensitivity index [dimensionless]
        """
        if not results or not hasattr(results[0], metric):
            return np.nan
        
        values = [getattr(r, metric) for r in results if np.isfinite(getattr(r, metric))]
        if len(values) < 2:
            return np.nan
        
        # Find baseline (0% variation)
        baseline_results = [r for r in results if r.parameter_variation_percent == 0]
        if not baseline_results:
            baseline = np.median(values)
        else:
            baseline = getattr(baseline_results[0], metric)
        
        if np.isclose(baseline, 0, atol=1e-10):
            # For metrics near zero, use absolute range instead
            return max(values) - min(values)
        
        # Normalized range
        index = (max(values) - min(values)) / abs(baseline)
        return index
    
    def to_dataframe(self, results: List[SensitivityResult]) -> pd.DataFrame:
        """Convert results to pandas DataFrame."""
        data = [asdict(r) for r in results]
        return pd.DataFrame(data)


def select_operating_points(grid_csv_path: str) -> Tuple[Optional[Dict], Optional[Dict], Optional[Dict]]:
    """
    Automatically select representative operating points from grid results.
    
    Returns:
        Tuple of (stable_case, oscillatory_case, highest_severity_case)
        Each is a dict with keys: rpm, wob, severity_factor, classification, ...
        Returns None if category not found.
    
    Raises:
        FileNotFoundError: If grid_csv_path not found
    """
    df = pd.read_csv(grid_csv_path)
    
    # Filter out INVALID/ERROR cases
    valid = df[df["classification"].isin(["STABLE", "OSCILLATORY", "STICK_SLIP", "TRANSIENT"])]
    
    if len(valid) == 0:
        raise ValueError("No valid cases found in grid results")
    
    stable_case = None
    oscillatory_case = None
    highest_severity_case = None
    
    # Find stable case (lowest severity among valid)
    stable_candidates = valid[valid["classification"] == "STABLE"]
    if len(stable_candidates) > 0:
        stable_case = stable_candidates.loc[stable_candidates["severity_factor"].idxmin()].to_dict()
    else:
        # If no STABLE, take lowest severity from TRANSIENT or OSCILLATORY
        candidates = valid[valid["classification"].isin(["TRANSIENT", "OSCILLATORY"])]
        if len(candidates) > 0:
            stable_case = candidates.loc[candidates["severity_factor"].idxmin()].to_dict()
    
    # Find oscillatory case (moderate severity)
    oscillatory_candidates = valid[valid["classification"] == "OSCILLATORY"]
    if len(oscillatory_candidates) > 0:
        oscillatory_case = oscillatory_candidates.loc[oscillatory_candidates["severity_factor"].idxmin()].to_dict()
    else:
        # If no OSCILLATORY, take mid-range severity
        if len(valid) > 2:
            mid_idx = len(valid) // 2
            oscillatory_case = valid.sort_values("severity_factor").iloc[mid_idx].to_dict()
    
    # Find highest severity case
    stick_slip_candidates = valid[valid["classification"] == "STICK_SLIP"]
    if len(stick_slip_candidates) > 0:
        highest_severity_case = stick_slip_candidates.loc[stick_slip_candidates["severity_factor"].idxmax()].to_dict()
    else:
        # No STICK_SLIP; take highest severity overall
        highest_severity_case = valid.loc[valid["severity_factor"].idxmax()].to_dict()
    
    return stable_case, oscillatory_case, highest_severity_case
