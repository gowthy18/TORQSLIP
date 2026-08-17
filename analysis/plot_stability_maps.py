"""
Plot stability maps from grid experiment results.

Generates:
1. Continuous severity map (color scale)
2. Categorical classification map (discrete colors)
"""

import sys
sys.path.insert(0, r'c:\mech core\drill slip')

import csv
import numpy as np
from pathlib import Path


def load_grid_results(csv_file: str) -> dict:
    """
    Load grid experiment results from CSV.
    
    Returns dict mapping (rpm, wob) -> result_dict
    """
    
    results = {}
    
    try:
        with open(csv_file, 'r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    rpm = float(row['rpm'])
                    wob = float(row['wob'])
                    
                    result = {
                        'severity_factor': float(row.get('severity_factor', 0)),
                        'velocity_variation': float(row.get('velocity_variation', 0)),
                        'stick_fraction': float(row.get('stick_fraction', 0)),
                        'torque_amplitude': float(row.get('torque_amplitude', 0)),
                        'dominant_frequency': float(row.get('dominant_frequency', -1)),
                        'classification': row.get('classification', 'UNKNOWN'),
                        'steady_state_reached': row.get('steady_state_reached', 'False') == 'True',
                    }
                    
                    results[(rpm, wob)] = result
                
                except (ValueError, KeyError) as e:
                    pass
    
    except FileNotFoundError:
        print(f"[ERROR] File not found: {csv_file}")
        return {}
    
    return results


def plot_stability_map(csv_file: str, output_png: str = None):
    """
    Plot continuous severity metric as heatmap.
    """
    
    try:
        import matplotlib.pyplot as plt
        import matplotlib.colors as mcolors
    except ImportError:
        print("[WARNING] matplotlib not available; skipping plot generation")
        return
    
    results = load_grid_results(csv_file)
    
    if not results:
        print(f"[WARNING] No results to plot from {csv_file}")
        return
    
    # Extract unique RPM and WOB values
    rpm_values = sorted(set(rpm for rpm, wob in results.keys()))
    wob_values = sorted(set(wob for rpm, wob in results.keys()))
    
    print(f"[INFO] Grid dimensions: {len(rpm_values)} RPM × {len(wob_values)} WOB")
    
    # Build 2D array of severity factors
    severity_grid = np.full((len(wob_values), len(rpm_values)), np.nan)
    
    for i, wob in enumerate(wob_values):
        for j, rpm in enumerate(rpm_values):
            if (rpm, wob) in results:
                severity_grid[i, j] = results[(rpm, wob)].get('severity_factor', np.nan)
    
    # Create plot
    fig, ax = plt.subplots(figsize=(12, 8))
    
    # Use continuous colormap
    im = ax.contourf(rpm_values, wob_values, severity_grid, levels=20, cmap='RdYlGn_r')
    
    # Overlay contour lines
    contours = ax.contour(rpm_values, wob_values, severity_grid, levels=10, colors='black', alpha=0.3, linewidths=0.5)
    ax.clabel(contours, inline=True, fontsize=8)
    
    # Labels and title
    ax.set_xlabel('RPM Setpoint', fontsize=12)
    ax.set_ylabel('Weight on Bit [kN]', fontsize=12)
    ax.set_title('Drill-String Torsional Stability Map\n(Continuous Severity Factor)', fontsize=13)
    
    # Colorbar
    cbar = plt.colorbar(im, ax=ax)
    cbar.set_label('Severity Factor', fontsize=11)
    
    ax.grid(True, alpha=0.2)
    
    plt.tight_layout()
    
    if output_png is None:
        output_png = "results/plots/stability_map.png"
    
    output_path = Path(output_png)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    
    plt.savefig(output_png, dpi=150, bbox_inches='tight')
    print(f"[SAVED] Stability map to {output_png}")
    plt.close()


def plot_classification_map(csv_file: str, output_png: str = None):
    """
    Plot categorical classification as discrete color map.
    """
    
    try:
        import matplotlib.pyplot as plt
        import matplotlib.patches as mpatches
    except ImportError:
        print("[WARNING] matplotlib not available; skipping plot generation")
        return
    
    results = load_grid_results(csv_file)
    
    if not results:
        print(f"[WARNING] No results to plot from {csv_file}")
        return
    
    # Extract unique RPM and WOB values
    rpm_values = sorted(set(rpm for rpm, wob in results.keys()))
    wob_values = sorted(set(wob for rpm, wob in results.keys()))
    
    # Classification color map
    classification_colors = {
        'STABLE': 0,
        'OSCILLATORY': 1,
        'STICK_SLIP': 2,
        'TRANSIENT': 3,
    }
    
    color_names = {
        0: 'green',
        1: 'yellow',
        2: 'red',
        3: 'gray',
    }
    
    # Build 2D array of classifications
    class_grid = np.full((len(wob_values), len(rpm_values)), 3, dtype=int)  # Default: TRANSIENT
    
    for i, wob in enumerate(wob_values):
        for j, rpm in enumerate(rpm_values):
            if (rpm, wob) in results:
                class_str = results[(rpm, wob)].get('classification', 'TRANSIENT')
                class_grid[i, j] = classification_colors.get(class_str, 3)
    
    # Create plot
    fig, ax = plt.subplots(figsize=(12, 8))
    
    # Plot as image
    im = ax.imshow(class_grid, cmap='RdYlGn_r', aspect='auto',
                   origin='lower', extent=[min(rpm_values), max(rpm_values),
                                           min(wob_values), max(wob_values)])
    
    # Labels and title
    ax.set_xlabel('RPM Setpoint', fontsize=12)
    ax.set_ylabel('Weight on Bit [kN]', fontsize=12)
    ax.set_title('Drill-String Torsional Stability Classification\n(Engineering Convention Thresholds)', fontsize=13)
    
    # Create legend
    legend_patches = [
        mpatches.Patch(color='green', label='STABLE'),
        mpatches.Patch(color='yellow', label='OSCILLATORY'),
        mpatches.Patch(color='red', label='STICK-SLIP'),
        mpatches.Patch(color='gray', label='TRANSIENT'),
    ]
    ax.legend(handles=legend_patches, loc='upper left', fontsize=11)
    
    ax.grid(True, alpha=0.2)
    
    plt.tight_layout()
    
    if output_png is None:
        output_png = "results/plots/stickslip_classification_map.png"
    
    output_path = Path(output_png)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    
    plt.savefig(output_png, dpi=150, bbox_inches='tight')
    print(f"[SAVED] Classification map to {output_png}")
    plt.close()


def generate_maps_from_grid_csv(csv_file: str, grid_name: str = "debug"):
    """Generate both maps from a grid CSV file."""
    
    print(f"\n[INFO] Generating stability maps from {csv_file}...\n")
    
    plot_stability_map(csv_file, f"results/plots/stability_map_{grid_name}.png")
    plot_classification_map(csv_file, f"results/plots/stickslip_classification_map_{grid_name}.png")
