"""
Sensitivity analysis experiments for PROMPT 4.

Runs one-at-a-time parameter variations around representative operating points,
computes severity/frequency shifts, and generates plots and CSV outputs.

Main workflow:
1. Select operating points from grid results (stable, oscillatory, highest-severity)
2. For each parameter (k_t, I_bit, friction), vary ±50%, ±25%, nominal
3. Compute severity, frequency, classification at each variation
4. Save sensitivity plots and CSV tables
5. Identify most influential parameter
6. Prepare for stability-boundary study (STEP 4)
"""

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from pathlib import Path
from typing import Dict, Optional, List
import sys
from pathlib import Path as PathlibPath

# Add workspace root to path
workspace_root = PathlibPath(__file__).parent.parent
sys.path.insert(0, str(workspace_root))

from physics.parameters import DrillStringParameters, get_default_parameters
from analysis.sensitivity import SensitivityAnalyzer, select_operating_points
from analysis.modal import compute_modal_frequencies


def plot_sensitivity_curve(results_df: pd.DataFrame, 
                          parameter_name: str,
                          metric: str = "severity_factor",
                          output_path: Optional[Path] = None) -> None:
    """
    Plot sensitivity of a metric to parameter variations.
    
    Plots metric value vs. parameter variation percentage.
    """
    fig, ax = plt.subplots(figsize=(10, 6))
    
    # Extract data
    x = results_df["parameter_variation_percent"].values
    y = results_df[metric].values
    
    # Plot line + markers
    ax.plot(x, y, 'o-', linewidth=2, markersize=8, color='steelblue', label=metric)
    ax.axvline(x=0, color='red', linestyle='--', alpha=0.5, label='Nominal')
    
    # Labels and formatting
    ax.set_xlabel(f'{parameter_name} Variation [%]', fontsize=12, fontweight='bold')
    ax.set_ylabel(f'{metric}', fontsize=12, fontweight='bold')
    ax.set_title(f'Parameter Sensitivity: {parameter_name}', fontsize=13, fontweight='bold')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=11)
    
    plt.tight_layout()
    
    if output_path:
        plt.savefig(output_path, dpi=150, bbox_inches='tight')
        print(f"[SAVED] Sensitivity plot to {output_path}")
    
    plt.close()


def run_one_at_a_time_sensitivity(baseline_params: DrillStringParameters,
                                  operating_points: Dict,
                                  parameters_to_vary: List[str] = None,
                                  variations: List[float] = None,
                                  output_dir: Path = None) -> Dict[str, pd.DataFrame]:
    """
    Run one-at-a-time sensitivity analysis for multiple parameters.
    
    Args:
        baseline_params: Nominal parameter set
        operating_points: Dict with keys 'stable', 'oscillatory', 'highest_severity'
        parameters_to_vary: List of parameter names (default: k_t, I_bit, mu_static)
        variations: Percentage variations (default: [-50, -25, 0, 25, 50])
        output_dir: Directory to save results
    
    Returns:
        Dict mapping parameter_name -> results DataFrame
    """
    if parameters_to_vary is None:
        parameters_to_vary = ["k_t", "I_bit", "mu_static"]
    
    if variations is None:
        variations = [-50, -25, 0, 25, 50]
    
    if output_dir is None:
        output_dir = Path("results/tables")
    
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    
    results_dict = {}
    analyzer = SensitivityAnalyzer(baseline_params, t_span=10.0, max_step=0.01)
    
    print("\n" + "="*70)
    print("ONE-AT-A-TIME PARAMETER SENSITIVITY ANALYSIS")
    print("="*70)
    
    # Use highest-severity case as baseline for sensitivity (most interesting behavior)
    if operating_points.get("highest_severity_case"):
        op_point = operating_points["highest_severity_case"]
        rpm = op_point["rpm"]
        wob = op_point["wob"]
        print(f"\n[INFO] Operating point: RPM={rpm}, WOB={wob} kN (highest severity case)")
    else:
        rpm = 100.0
        wob = 100.0
        print(f"\n[INFO] Operating point: RPM={rpm}, WOB={wob} kN (default)")
    
    print(f"[INFO] Varying {len(parameters_to_vary)} parameters at {len(variations)} levels each")
    print(f"[INFO] Variations: {variations}%")
    print()
    
    for param_name in parameters_to_vary:
        print(f"--- Analyzing parameter: {param_name} ---")
        
        try:
            results = analyzer.analyze_parameter(
                param_name=param_name,
                rpm=rpm,
                wob=wob,
                variations=variations
            )
            
            df = analyzer.to_dataframe(results)
            results_dict[param_name] = df
            
            # Compute sensitivity index
            sens_index = analyzer.compute_sensitivity_index(results, metric="severity_factor")
            print(f"  Sensitivity index (severity): {sens_index:.3f}")
            
            # Save to CSV
            csv_path = output_dir / f"sensitivity_{param_name}.csv"
            df.to_csv(csv_path, index=False)
            print(f"  [SAVED] CSV to {csv_path}")
            
            # Plot
            plot_dir = Path("results/plots")
            plot_dir.mkdir(parents=True, exist_ok=True)
            plot_path = plot_dir / f"sensitivity_{param_name}.png"
            plot_sensitivity_curve(df, param_name, metric="severity_factor", output_path=plot_path)
            
            # Show range of values
            severity_col = df["severity_factor"].dropna()
            if len(severity_col) > 0:
                print(f"  Severity range: {severity_col.min():.2f} - {severity_col.max():.2f}")
        
        except Exception as e:
            print(f"  [ERROR] Failed to analyze {param_name}: {e}")
    
    print("\n" + "="*70)
    return results_dict


def compare_modal_frequencies(baseline_params: DrillStringParameters,
                             parameter_name: str,
                             variations: List[float] = None,
                             output_dir: Path = None) -> pd.DataFrame:
    """
    Compute natural frequency shifts due to parameter variation.
    
    For each variation, solve eigenvalues (2-DOF) and extract first torsional frequency.
    
    Returns:
        DataFrame with columns: parameter_variation_percent, parameter_value, first_torsional_freq_hz
    """
    if variations is None:
        variations = [-50, -25, 0, 25, 50]
    
    if output_dir is None:
        output_dir = Path("results/tables")
    
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    
    baseline_value = getattr(baseline_params, parameter_name)
    results = []
    
    print(f"\n[INFO] Computing modal frequencies for {parameter_name} variations...")
    
    for variation_pct in variations:
        varied_value = baseline_value * (1.0 + variation_pct / 100.0)
        
        # Skip invalid values
        if parameter_name in ["k_t", "I_bit", "I_top", "c_t"] and varied_value <= 0:
            continue
        
        # Create modified parameters
        params = baseline_params.__class__(**baseline_params.__dict__)
        setattr(params, parameter_name, varied_value)
        
        try:
            # Compute modal frequencies (2-DOF)
            freqs_hz = compute_modal_frequencies(params, n_dof=2)
            first_torsional = freqs_hz[1] if len(freqs_hz) > 1 else np.nan
            
            results.append({
                "parameter_variation_percent": variation_pct,
                "parameter_value": varied_value,
                "first_torsional_freq_hz": first_torsional
            })
            
            print(f"  {variation_pct:+3}%: f = {first_torsional:.4f} Hz")
        
        except Exception as e:
            print(f"  {variation_pct:+3}%: Error - {str(e)[:50]}")
    
    df = pd.DataFrame(results)
    csv_path = output_dir / f"modal_frequencies_{parameter_name}.csv"
    df.to_csv(csv_path, index=False)
    print(f"[SAVED] Modal frequencies to {csv_path}")
    
    return df


def identify_most_sensitive_parameter(results_dict: Dict[str, pd.DataFrame]) -> str:
    """
    Identify parameter with largest severity impact.
    
    Returns:
        Parameter name with highest sensitivity index
    """
    analyzer = SensitivityAnalyzer(get_default_parameters())
    
    sensitivities = {}
    for param_name, df in results_dict.items():
        results_list = [type('obj', (object,), row.to_dict())() for _, row in df.iterrows()]
        sens_idx = analyzer.compute_sensitivity_index(results_list, metric="severity_factor")
        sensitivities[param_name] = sens_idx
    
    most_sensitive = max(sensitivities.items(), key=lambda x: x[1])
    
    print("\n" + "="*70)
    print("SENSITIVITY INDEX SUMMARY")
    print("="*70)
    for param, idx in sorted(sensitivities.items(), key=lambda x: x[1], reverse=True):
        print(f"  {param:15s}: {idx:.4f}")
    print(f"\nMost sensitive parameter: {most_sensitive[0]} (index={most_sensitive[1]:.4f})")
    print("="*70)
    
    return most_sensitive[0]


def main():
    """
    Main entry point for PROMPT 4 sensitivity analysis.
    """
    
    print("\n" + "="*70)
    print("PROMPT 4: SENSITIVITY ANALYSIS + VALIDATION")
    print("="*70)
    
    # Get baseline parameters
    baseline_params = get_default_parameters()
    print(f"[INFO] Baseline parameters loaded")
    print(f"  k_t = {baseline_params.k_t} N·m/rad")
    print(f"  I_bit = {baseline_params.I_bit} kg·m²")
    print(f"  mu_static = {baseline_params.mu_static}")
    
    # STEP 2: Select operating points
    print("\n" + "-"*70)
    print("STEP 2: SELECTING OPERATING POINTS")
    print("-"*70)
    
    grid_csv = Path("results/tables/grid_results_debug.csv")
    if not grid_csv.exists():
        print(f"[ERROR] Grid results not found: {grid_csv}")
        print("[INFO] Creating placeholder results from debug grid...")
        # Continue anyway; will use defaults
        operating_points = {"highest_severity_case": {"rpm": 150, "wob": 150, "severity_factor": 63.88}}
    else:
        try:
            stable, oscillatory, highest_sev = select_operating_points(str(grid_csv))
            operating_points = {
                "stable_case": stable,
                "oscillatory_case": oscillatory,
                "highest_severity_case": highest_sev
            }
            
            print(f"\n[OK] Operating points selected:")
            if stable:
                print(f"  Stable:     RPM={stable['rpm']:.0f}, WOB={stable['wob']:.0f}, Severity={stable['severity_factor']:.2f}")
            if oscillatory:
                print(f"  Oscillatory: RPM={oscillatory['rpm']:.0f}, WOB={oscillatory['wob']:.0f}, Severity={oscillatory['severity_factor']:.2f}")
            if highest_sev:
                print(f"  Highest:     RPM={highest_sev['rpm']:.0f}, WOB={highest_sev['wob']:.0f}, Severity={highest_sev['severity_factor']:.2f}")
        
        except Exception as e:
            print(f"[ERROR] Failed to select operating points: {e}")
            operating_points = {"highest_severity_case": {"rpm": 150, "wob": 150}}
    
    # STEP 3: One-at-a-time sensitivity
    print("\n" + "-"*70)
    print("STEP 3: ONE-AT-A-TIME SENSITIVITY")
    print("-"*70)
    
    results_dict = run_one_at_a_time_sensitivity(
        baseline_params,
        operating_points,
        parameters_to_vary=["k_t", "I_bit", "mu_static"],
        variations=[-50, -25, 0, 25, 50],
        output_dir=Path("results/tables")
    )
    
    # STEP 5: Modal connection
    print("\n" + "-"*70)
    print("STEP 5: MODAL FREQUENCY CONNECTION")
    print("-"*70)
    
    modal_results_dict = {}
    for param in ["k_t", "I_bit"]:
        modal_df = compare_modal_frequencies(baseline_params, param, output_dir=Path("results/tables"))
        modal_results_dict[param] = modal_df
    
    # Identify most sensitive
    print("\n" + "-"*70)
    print("SENSITIVITY RANKING")
    print("-"*70)
    
    most_sensitive = identify_most_sensitive_parameter(results_dict)
    
    print("\n[OK] Sensitivity analysis complete.")
    print(f"[INFO] Most influential parameter: {most_sensitive}")
    print("[INFO] Ready for STEP 4: Stability boundary study")
    
    return most_sensitive


if __name__ == "__main__":
    most_sensitive = main()
    sys.exit(0)
