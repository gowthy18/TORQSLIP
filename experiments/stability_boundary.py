"""
Stability boundary study for PROMPT 4 STEP 4.

Reruns a reduced RPM×WOB map at low/nominal/high values of the most 
influential parameter (k_t) to visualize how stability boundaries shift.

Main workflow:
1. Identify most influential parameter from sensitivity analysis
2. Create reduced grid (5-6 RPM points, 5-6 WOB points)
3. Run at low (−50%), nominal, high (+50%) parameter values
4. Generate stability boundary plots showing shift
5. Save CSV results for modal connection analysis
"""

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from pathlib import Path
from typing import Dict, Optional, Tuple
import sys
from pathlib import Path as PathlibPath

# Add workspace root to path
workspace_root = PathlibPath(__file__).parent.parent
sys.path.insert(0, str(workspace_root))

from physics.parameters import DrillStringParameters, get_default_parameters
from simulation.simulation import run_simulation
from analysis.severity import compute_severity_metrics
from analysis.stability import classify_stability
from analysis.modal import compute_modal_frequencies


def run_reduced_grid(
    parameter_name: str,
    parameter_variations: Dict[str, float],  # e.g., {"low": -50, "nominal": 0, "high": 50}
    rpm_points: np.ndarray = None,
    wob_points: np.ndarray = None,
    baseline_params: Optional[DrillStringParameters] = None,
    t_end: float = 10.0,
    output_dir: Path = None
) -> Dict[str, pd.DataFrame]:
    """
    Run reduced RPM×WOB grid at different parameter values.
    
    Args:
        parameter_name: Parameter to vary (e.g., "k_t")
        parameter_variations: Dict mapping label -> percentage variation
        rpm_points: RPM values to sweep (default: [50, 75, 100, 125, 150, 200])
        wob_points: WOB values to sweep [kN] (default: [50, 100, 150, 200, 250])
        baseline_params: Nominal parameters (default: get_default_parameters())
        t_end: Simulation duration [s]
        output_dir: Output directory for CSV files
    
    Returns:
        Dict mapping variation_label -> results DataFrame
    """
    
    if baseline_params is None:
        baseline_params = get_default_parameters()
    
    if rpm_points is None:
        rpm_points = np.array([50, 75, 100, 125, 150, 200])
    
    if wob_points is None:
        wob_points = np.array([50, 100, 150, 200, 250])
    
    if output_dir is None:
        output_dir = Path("results/tables")
    
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    
    baseline_value = getattr(baseline_params, parameter_name)
    results_dict = {}
    
    print("\n" + "="*70)
    print(f"STABILITY BOUNDARY STUDY: {parameter_name}")
    print("="*70)
    print(f"Baseline {parameter_name}: {baseline_value}")
    print(f"RPM points: {rpm_points}")
    print(f"WOB points: {wob_points}")
    print(f"Total grid size per variation: {len(rpm_points)} × {len(wob_points)} = {len(rpm_points) * len(wob_points)} cases")
    print()
    
    for variation_label, variation_pct in parameter_variations.items():
        print(f"\n--- Variation: {variation_label} ({variation_pct:+d}%) ---")
        
        # Compute varied parameter value
        varied_value = baseline_value * (1.0 + variation_pct / 100.0)
        print(f"  Parameter value: {varied_value}")
        
        results_list = []
        case_num = 0
        total_cases = len(rpm_points) * len(wob_points)
        
        for rpm in rpm_points:
            for wob in wob_points:
                case_num += 1
                
                # Create modified parameters
                from dataclasses import replace
                params = replace(baseline_params, **{parameter_name: varied_value})
                params.rpm_setpoint = rpm
                params.WOB = wob
                
                try:
                    # Run simulation
                    result = run_simulation(
                        rpm_setpoint=rpm,
                        wob=wob,
                        params=params,
                        t_end=t_end,
                        max_step=0.01,
                        method="RK45"
                    )
                    
                    # Compute metrics
                    metrics_result = compute_severity_metrics(result.t, result.omega_bit, result.T_friction)
                    
                    # Classify
                    stability_result = classify_stability(
                        steady_state_reached=False,
                        normalized_velocity_variation=metrics_result.normalized_velocity_variation,
                        stick_fraction=metrics_result.stick_fraction,
                        omega_bit_std=metrics_result.omega_bit_std,
                        dominant_frequency=metrics_result.dominant_frequency,
                        dominant_amplitude=metrics_result.dominant_amplitude,
                        omega_bit_mean=metrics_result.omega_bit_mean
                    )
                    
                    # Compute severity
                    severity_factor = np.sqrt(metrics_result.normalized_velocity_variation**2 + 
                                             (metrics_result.stick_fraction**2) * 0.25)
                    
                    results_list.append({
                        "rpm": rpm,
                        "wob": wob,
                        "severity_factor": severity_factor,
                        "velocity_variation": metrics_result.normalized_velocity_variation,
                        "stick_fraction": metrics_result.stick_fraction,
                        "torque_amplitude": metrics_result.T_friction_amplitude,
                        "dominant_frequency": metrics_result.dominant_frequency,
                        "classification": stability_result.classification.value,
                        "solver_success": result.success
                    })
                    
                    print(f"  Case {case_num}/{total_cases}: RPM={rpm:3.0f}, WOB={wob:3.0f} → {stability_result.classification.value} (severity={severity_factor:.2f})")
                
                except Exception as e:
                    print(f"  Case {case_num}/{total_cases}: RPM={rpm:3.0f}, WOB={wob:3.0f} → ERROR: {str(e)[:50]}")
                    results_list.append({
                        "rpm": rpm,
                        "wob": wob,
                        "severity_factor": np.nan,
                        "velocity_variation": np.nan,
                        "stick_fraction": np.nan,
                        "torque_amplitude": np.nan,
                        "dominant_frequency": np.nan,
                        "classification": "ERROR",
                        "solver_success": False
                    })
        
        # Convert to DataFrame and save
        df = pd.DataFrame(results_list)
        results_dict[variation_label] = df
        
        csv_path = output_dir / f"stability_boundary_{parameter_name}_{variation_label}.csv"
        df.to_csv(csv_path, index=False)
        print(f"\n  [SAVED] CSV to {csv_path}")
    
    return results_dict


def plot_stability_boundary_shift(
    results_dict: Dict[str, pd.DataFrame],
    parameter_name: str,
    metric: str = "severity_factor",
    output_path: Optional[Path] = None
) -> None:
    """
    Plot stability boundaries at different parameter values.
    
    Shows how the severity map (and implied stability regions) shift
    as the parameter varies.
    """
    
    fig, axes = plt.subplots(1, len(results_dict), figsize=(15, 5))
    if len(results_dict) == 1:
        axes = [axes]
    
    for ax, (label, df) in zip(axes, results_dict.items()):
        # Create pivot table for heatmap
        pivot = df.pivot_table(
            values=metric,
            index="wob",
            columns="rpm",
            aggfunc="mean"
        )
        
        # Plot heatmap
        im = ax.contourf(pivot.columns, pivot.index, pivot.values, 
                         levels=20, cmap="RdYlGn_r")
        ax.set_xlabel("RPM", fontsize=11)
        ax.set_ylabel("WOB [kN]", fontsize=11)
        ax.set_title(f"{parameter_name} {label}", fontsize=12, fontweight="bold")
        
        # Add contour lines
        contours = ax.contour(pivot.columns, pivot.index, pivot.values,
                             levels=5, colors="black", alpha=0.3, linewidths=0.5)
        
        plt.colorbar(im, ax=ax, label=metric)
    
    plt.tight_layout()
    
    if output_path:
        plt.savefig(output_path, dpi=150, bbox_inches="tight")
        print(f"[SAVED] Stability boundary plot to {output_path}")
    
    plt.close()


def compare_modal_frequencies_at_variations(
    parameter_name: str,
    parameter_variations: Dict[str, float],
    baseline_params: Optional[DrillStringParameters] = None,
    output_dir: Path = None
) -> pd.DataFrame:
    """
    Compute and compare natural frequencies across parameter variations.
    
    Returns DataFrame with modal frequencies for each variation level.
    """
    
    if baseline_params is None:
        baseline_params = get_default_parameters()
    
    if output_dir is None:
        output_dir = Path("results/tables")
    
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    
    baseline_value = getattr(baseline_params, parameter_name)
    
    results = []
    
    print(f"\n[INFO] Computing modal frequencies for {parameter_name} variations...")
    
    for variation_label, variation_pct in parameter_variations.items():
        varied_value = baseline_value * (1.0 + variation_pct / 100.0)
        
        # Create modified parameters
        from dataclasses import replace
        params = replace(baseline_params, **{parameter_name: varied_value})
        
        try:
            # Compute modal frequencies (2-DOF)
            freqs_hz = compute_modal_frequencies(params, n_dof=2)
            first_torsional = freqs_hz[1] if len(freqs_hz) > 1 else np.nan
            
            results.append({
                "parameter_variation": variation_label,
                "parameter_percentage": variation_pct,
                "parameter_value": varied_value,
                "first_torsional_freq_hz": first_torsional
            })
            
            print(f"  {variation_label} ({variation_pct:+3}%): f = {first_torsional:.4f} Hz")
        
        except Exception as e:
            print(f"  {variation_label} ({variation_pct:+3}%): Error - {str(e)[:50]}")
    
    df = pd.DataFrame(results)
    csv_path = output_dir / f"modal_frequencies_boundary_{parameter_name}.csv"
    df.to_csv(csv_path, index=False)
    print(f"[SAVED] Modal frequencies to {csv_path}")
    
    return df


def main():
    """
    Main entry point for STEP 4: Stability boundary study.
    """
    
    print("\n" + "="*70)
    print("PROMPT 4 STEP 4: STABILITY BOUNDARY SHIFT")
    print("="*70)
    
    baseline_params = get_default_parameters()
    
    # STEP 4a: Run reduced grid at low/nominal/high k_t
    parameter_name = "k_t"  # Most influential parameter
    parameter_variations = {
        "low_minus50": -50,
        "nominal": 0,
        "high_plus50": 50
    }
    
    print(f"\n[INFO] Most influential parameter: {parameter_name}")
    print(f"[INFO] Running reduced grid at {len(parameter_variations)} parameter levels")
    
    # Reduced grid (smaller than production)
    rpm_points = np.array([50, 75, 100, 125, 150, 200])
    wob_points = np.array([50, 100, 150, 200, 250])
    
    results_dict = run_reduced_grid(
        parameter_name=parameter_name,
        parameter_variations=parameter_variations,
        rpm_points=rpm_points,
        wob_points=wob_points,
        baseline_params=baseline_params,
        t_end=10.0,
        output_dir=Path("results/tables")
    )
    
    # STEP 4b: Plot stability boundary shifts
    print(f"\n--- Generating Stability Boundary Plots ---")
    plot_dir = Path("results/plots")
    plot_dir.mkdir(parents=True, exist_ok=True)
    plot_path = plot_dir / f"stability_boundary_{parameter_name}.png"
    plot_stability_boundary_shift(results_dict, parameter_name, metric="severity_factor", output_path=plot_path)
    
    # STEP 5: Modal connection
    print(f"\n--- Computing Modal Frequencies for Connection Analysis ---")
    modal_df = compare_modal_frequencies_at_variations(
        parameter_name=parameter_name,
        parameter_variations=parameter_variations,
        baseline_params=baseline_params,
        output_dir=Path("results/tables")
    )
    
    print("\n" + "="*70)
    print("[OK] Stability boundary study complete")
    print(f"[INFO] Generated CSV files for {len(results_dict)} parameter variations")
    print(f"[INFO] Generated plot: stability_boundary_{parameter_name}.png")
    print(f"[INFO] Modal frequency shifts computed and saved")
    print("="*70)
    
    return results_dict, modal_df


if __name__ == "__main__":
    results_dict, modal_df = main()
    sys.exit(0)
