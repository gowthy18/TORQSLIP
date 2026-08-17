"""
Modal convergence study: evaluate natural frequency vs. N.

Computes first torsional natural frequency for N = 2, 4, 6, 8, 10, 15, 20
and plots convergence.
"""

import sys
sys.path.insert(0, r'c:\mech core\drill slip')

import numpy as np
from pathlib import Path

from analysis.modal import compute_convergence_study, save_modal_results_csv


def run_convergence_study():
    """
    Run convergence study and save results.
    """
    
    print("\n" + "=" * 70)
    print("MODAL CONVERGENCE STUDY")
    print("=" * 70)
    
    N_values = [2, 4, 6, 8, 10, 15, 20]
    
    print(f"\nEvaluating N = {N_values}")
    print("(This computes eigenvalues for each N — may take a moment)\n")
    
    results = compute_convergence_study(N_values, I_top=1000.0, I_bit=50.0, k_total=3000.0)
    
    # Print convergence table
    print("N vs. First Torsional Frequency:")
    print("-" * 50)
    print(f"{'N':>4}  {'f (Hz)':>12}  {'Δf/Δn (%)':>12}")
    print("-" * 50)
    
    freqs = []
    for N in N_values:
        f_hz = results[N]['frequency_hz']
        freqs.append(f_hz)
        print(f"{N:4d}  {f_hz:12.6f}")
    
    # Compute relative changes
    print("\nRelative changes between successive N:")
    print("-" * 50)
    for i in range(1, len(N_values)):
        N_prev = N_values[i - 1]
        N_curr = N_values[i]
        f_prev = freqs[i - 1]
        f_curr = freqs[i]
        
        if f_prev > 0:
            rel_change = (f_curr - f_prev) / f_prev * 100
        else:
            rel_change = 0
        
        print(f"N: {N_prev:2d} → {N_curr:2d}:  Δf = {rel_change:+7.3f}%")
    
    # Save modal results for each N to CSV files
    print("\nSaving modal results...")
    results_dir = Path("results/tables")
    results_dir.mkdir(parents=True, exist_ok=True)
    
    for N in N_values:
        modal_result = results[N]['modal_result']
        filepath = results_dir / f"modal_frequencies_N{N}.csv"
        save_modal_results_csv(modal_result, str(filepath))
    
    # Save convergence summary
    convergence_file = results_dir / "modal_convergence.csv"
    with open(convergence_file, 'w') as f:
        f.write("N,first_torsional_frequency_hz\n")
        for N, freq in zip(N_values, freqs):
            f.write(f"{N},{freq}\n")
    print(f"[SAVED] Convergence summary to {convergence_file}")
    
    # Attempt to plot
    try:
        import matplotlib.pyplot as plt
        
        print("\nGenerating convergence plot...")
        
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
        
        # Plot 1: Frequency vs. N
        ax1.plot(N_values, freqs, 'o-', linewidth=2, markersize=8, color='blue')
        ax1.set_xlabel('Number of DOF (N)', fontsize=12)
        ax1.set_ylabel('First Torsional Frequency [Hz]', fontsize=12)
        ax1.set_title('Modal Convergence: First Torsional Mode', fontsize=13)
        ax1.grid(True, alpha=0.3)
        ax1.set_xticks(N_values)
        
        # Plot 2: Relative change
        rel_changes = []
        for i in range(1, len(freqs)):
            if freqs[i - 1] > 0:
                rc = abs(freqs[i] - freqs[i - 1]) / freqs[i - 1] * 100
            else:
                rc = 0
            rel_changes.append(rc)
        
        N_changes = N_values[1:]
        ax2.semilogy(N_changes, rel_changes, 's--', linewidth=2, markersize=8, color='red')
        ax2.set_xlabel('Number of DOF (N)', fontsize=12)
        ax2.set_ylabel('Relative Change from Previous N [%]', fontsize=12)
        ax2.set_title('Convergence Rate', fontsize=13)
        ax2.grid(True, alpha=0.3, which='both')
        ax2.set_xticks(N_values)
        
        plt.tight_layout()
        
        plots_dir = Path("results/plots")
        plots_dir.mkdir(parents=True, exist_ok=True)
        plot_file = plots_dir / "modal_convergence.png"
        plt.savefig(plot_file, dpi=150, bbox_inches='tight')
        print(f"[SAVED] Plot to {plot_file}")
        plt.close()
        
    except ImportError:
        print("[WARNING] matplotlib not available; plot generation skipped")
    except Exception as e:
        print(f"[WARNING] Plot generation failed: {e}")
    
    print("\n" + "=" * 70)
    print("CONVERGENCE STUDY COMPLETE")
    print("=" * 70 + "\n")
    
    return results


if __name__ == "__main__":
    run_convergence_study()
