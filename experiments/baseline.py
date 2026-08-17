"""
Baseline closed-loop simulation across representative operating points.

Runs multiple cases without requiring any to produce stick-slip.
Each case represents a different combination of RPM and WOB.
Generates plots and console output summarizing stability status.
"""

import sys
sys.path.insert(0, r'c:\mech core\drill slip')

import numpy as np
from typing import List
from dataclasses import dataclass

from physics.parameters import get_default_parameters
from simulation.simulation import run_simulation
from analysis.steady_state import detect_steady_state
from analysis.severity import compute_severity_metrics
from analysis.stability import classify_stability, print_classification_summary


@dataclass
class CaseConfig:
    """Configuration for one simulation case."""
    rpm_setpoint: float
    wob: float
    t_end: float = 10.0
    case_name: str = ""


def run_baseline_experiment(
    cases: List['CaseConfig'] = None,
    t_end: float = 10.0,
    dt_log: float = 0.01,
) -> List[dict]:
    """
    Run baseline experiments across multiple operating points.
    
    Parameters
    ----------
    cases : list of CaseConfig, optional
        Operating points to simulate. If None, uses defaults.
    
    t_end : float
        Simulation duration [s] per case. Default 10.0.
    
    dt_log : float
        Logging sample rate [s]. Default 0.01 (100 Hz).
    
    Returns
    -------
    list of dict
        Results for each case with stability classification and metrics.
    """
    
    if cases is None:
        # Default representative cases
        cases = [
            CaseConfig(rpm_setpoint=50.0, wob=50.0, case_name="Low RPM, Low WOB"),
            CaseConfig(rpm_setpoint=100.0, wob=100.0, case_name="Medium RPM, Medium WOB"),
            CaseConfig(rpm_setpoint=150.0, wob=150.0, case_name="High RPM, High WOB"),
            CaseConfig(rpm_setpoint=100.0, wob=50.0, case_name="Medium RPM, Low WOB"),
            CaseConfig(rpm_setpoint=100.0, wob=200.0, case_name="Medium RPM, High WOB"),
        ]
    
    results = []
    
    print("\n" + "=" * 80)
    print("BASELINE CLOSED-LOOP SIMULATIONS")
    print("=" * 80)
    print(f"Simulating {len(cases)} cases, {t_end} s each\n")
    
    for i, case in enumerate(cases):
        print(f"[{i+1}/{len(cases)}] {case.case_name if case.case_name else f'Case {i+1}'}")
        print(f"        RPM={case.rpm_setpoint}, WOB={case.wob} kN")
        
        try:
            # Run simulation
            sim_result = run_simulation(
                rpm_setpoint=case.rpm_setpoint,
                wob=case.wob,
                params=None,
                t_end=case.t_end or t_end,
                dt_log=dt_log,
                method="RK45",
                rtol=1e-7,
                atol=1e-9,
            )
            
            if not sim_result.success:
                print(f"        ⚠ Solver failed: {sim_result.solver_result.message}")
                continue
            
            # Detect steady state
            ss_result = detect_steady_state(
                sim_result.t,
                sim_result.omega_bit,
                window_size=1.0,
                tolerance=0.02,
                min_windows=3,
            )
            
            print(f"        Steady state: {ss_result.reached}")
            
            # Compute metrics
            ss_idx = ss_result.start_index if ss_result.reached else 0
            metrics = compute_severity_metrics(
                sim_result.t,
                sim_result.omega_bit,
                sim_result.T_friction,
                steady_state_start_idx=ss_idx,
            )
            
            # Classify stability
            stability = classify_stability(
                steady_state_reached=ss_result.reached,
                normalized_velocity_variation=metrics.normalized_velocity_variation,
                stick_fraction=metrics.stick_fraction,
                omega_bit_std=metrics.omega_bit_std,
                dominant_frequency=metrics.dominant_frequency,
                dominant_amplitude=metrics.dominant_amplitude,
                omega_bit_mean=metrics.omega_bit_mean,
            )
            
            # Print summary
            print(f"        Classification: {stability.classification.value}")
            print(f"        Velocity variation: {metrics.normalized_velocity_variation:.4f}")
            print(f"        Stick fraction: {metrics.stick_fraction:.3f}")
            if metrics.dominant_frequency > 0:
                print(f"        Dominant freq: {metrics.dominant_frequency:.2f} Hz ({1.0/metrics.dominant_frequency:.3f} s)")
            print()
            
            # Store result
            result = {
                "case_name": case.case_name or f"Case {i+1}",
                "rpm_setpoint": case.rpm_setpoint,
                "wob": case.wob,
                "t": sim_result.t,
                "omega_top": sim_result.omega_top,
                "omega_bit": sim_result.omega_bit,
                "T_motor": sim_result.T_motor,
                "T_friction": sim_result.T_friction,
                "torsional_twist": sim_result.torsional_twist,
                "steady_state_reached": ss_result.reached,
                "steady_state_start_time": ss_result.start_time,
                "metrics": metrics,
                "stability": stability,
                "solver_nfev": sim_result.solver_result.nfev,
                "solver_nsteps": sim_result.solver_result.nsteps,
            }
            results.append(result)
            
        except Exception as e:
            print(f"        ✗ Error: {e}\n")
    
    print("=" * 80)
    print(f"BASELINE COMPLETE: {len(results)}/{len(cases)} cases successful\n")
    
    return results


def print_summary_table(results: List[dict]):
    """Print a formatted summary table."""
    
    print("\n" + "=" * 120)
    print("SUMMARY TABLE")
    print("=" * 120)
    print(f"{'Case':<25} {'RPM':<8} {'WOB':<8} {'Classification':<15} {'Variation':<12} {'Stick %':<10} {'Freq (Hz)':<12}")
    print("-" * 120)
    
    for result in results:
        case_name = result["case_name"]
        rpm = result["rpm_setpoint"]
        wob = result["wob"]
        classification = result["stability"].classification.value
        variation = result["metrics"].normalized_velocity_variation
        stick = result["metrics"].stick_fraction * 100
        freq = result["metrics"].dominant_frequency if result["metrics"].dominant_frequency > 0 else -1.0
        
        freq_str = f"{freq:.2f}" if freq > 0 else "—"
        
        print(f"{case_name:<25} {rpm:<8.0f} {wob:<8.0f} {classification:<15} {variation:<12.4f} {stick:<10.1f} {freq_str:<12}")
    
    print("=" * 120 + "\n")


if __name__ == "__main__":
    # Run baseline
    results = run_baseline_experiment(t_end=10.0, dt_log=0.01)
    
    # Print summary
    if results:
        print_summary_table(results)
    
    print("\nBaseline experiment complete. Results stored in memory for plotting/analysis.")
