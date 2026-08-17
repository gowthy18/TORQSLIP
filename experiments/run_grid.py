"""
Grid experiment: RPM × WOB parameter sweep with parallel execution and resumable progress.

Two-stage approach:
  (a) DEBUG GRID: small grid to verify sanity before committing to production
  (b) PRODUCTION GRID: full-scale sweep (after debug passes)

Results persisted incrementally to CSV for resumable execution.
"""

import sys
sys.path.insert(0, r'c:\mech core\drill slip')

import csv
import os
import multiprocessing as mp
from pathlib import Path
from typing import List, Tuple, Dict, Set
from dataclasses import dataclass
import numpy as np
import time

try:
    from tqdm import tqdm
except ImportError:
    # Fallback if tqdm not available
    def tqdm(iterable, **kwargs):
        return iterable

from physics.parameters import get_default_parameters
from simulation.simulation import run_simulation
from simulation.controller import PISpeedController
from analysis.steady_state import detect_steady_state
from analysis.severity import compute_severity_metrics
from analysis.stability import classify_stability


# Grid configuration
@dataclass
class GridConfig:
    """Configuration for grid experiment."""
    rpm_range: Tuple[float, float]
    """Min and max RPM."""
    rpm_step: float
    """RPM step."""
    wob_range: Tuple[float, float]
    """Min and max WOB [kN]."""
    wob_step: float
    """WOB step [kN]."""
    t_end: float = 10.0
    """Simulation duration [s]."""
    dt_log: float = 0.01
    """Logging interval [s]."""
    name: str = "grid"
    """Grid identifier."""

    @property
    def rpm_values(self) -> np.ndarray:
        return np.arange(self.rpm_range[0], self.rpm_range[1] + self.rpm_step, self.rpm_step)
    
    @property
    def wob_values(self) -> np.ndarray:
        return np.arange(self.wob_range[0], self.wob_range[1] + self.wob_step, self.wob_step)
    
    @property
    def total_cases(self) -> int:
        return len(self.rpm_values) * len(self.wob_values)


def create_debug_grid_config() -> 'GridConfig':
    """Debug grid: 5×5 for quick sanity check."""
    from dataclasses import dataclass
    return type('GridConfig', (), {
        'rpm_range': (50.0, 150.0),
        'rpm_step': 25.0,
        'wob_range': (50.0, 150.0),
        'wob_step': 25.0,
        't_end': 5.0,
        'dt_log': 0.05,
        'name': 'debug',
        'rpm_values': property(lambda self: np.arange(self.rpm_range[0], self.rpm_range[1] + self.rpm_step, self.rpm_step)),
        'wob_values': property(lambda self: np.arange(self.wob_range[0], self.wob_range[1] + self.wob_step, self.wob_step)),
        'total_cases': property(lambda self: len(self.rpm_values) * len(self.wob_values)),
    })()


def create_production_grid_config() -> 'GridConfig':
    """Production grid: full sweep."""
    from dataclasses import dataclass
    return type('GridConfig', (), {
        'rpm_range': (30.0, 200.0),
        'rpm_step': 10.0,
        'wob_range': (20.0, 300.0),
        'wob_step': 10.0,
        't_end': 10.0,
        'dt_log': 0.01,
        'name': 'production',
        'rpm_values': property(lambda self: np.arange(self.rpm_range[0], self.rpm_range[1] + self.rpm_step, self.rpm_step)),
        'wob_values': property(lambda self: np.arange(self.wob_range[0], self.wob_range[1] + self.wob_step, self.wob_step)),
        'total_cases': property(lambda self: len(self.rpm_values) * len(self.wob_values)),
    })()


def run_single_case(rpm: float, wob: float, t_end: float = 10.0, dt_log: float = 0.01) -> Dict:
    """
    Run a single simulation case.
    
    Returns dict with results.
    """
    
    try:
        # Run simulation
        sim_result = run_simulation(
            rpm_setpoint=rpm,
            wob=wob,
            t_end=t_end,
            dt_log=dt_log,
            method="RK45",
            rtol=1e-7,
            atol=1e-9,
        )
        
        if not sim_result.success:
            return {
                'rpm': rpm,
                'wob': wob,
                'success': False,
                'error': sim_result.solver_result.message,
            }
        
        # Detect steady state
        ss_result = detect_steady_state(
            sim_result.t,
            sim_result.omega_bit,
            window_size=1.0,
            tolerance=0.02,
            min_windows=3,
        )
        
        # Compute metrics
        ss_idx = ss_result.start_index if ss_result.reached else 0
        metrics = compute_severity_metrics(
            sim_result.t,
            sim_result.omega_bit,
            sim_result.T_friction,
            steady_state_start_idx=ss_idx,
        )
        
        # Classify
        stability = classify_stability(
            ss_result.reached,
            metrics.normalized_velocity_variation,
            metrics.stick_fraction,
            metrics.omega_bit_std,
            metrics.dominant_frequency,
            metrics.dominant_amplitude,
            metrics.omega_bit_mean,
        )
        
        # Compute severity factor (composite metric)
        # Defined as: sqrt(velocity_variation² + stick_fraction²)
        severity_factor = np.sqrt(
            metrics.normalized_velocity_variation**2 +
            (metrics.stick_fraction * 0.5)**2  # Scale stick fraction
        )
        
        return {
            'rpm': rpm,
            'wob': wob,
            'success': True,
            'severity_factor': severity_factor,
            'velocity_variation': metrics.normalized_velocity_variation,
            'stick_fraction': metrics.stick_fraction,
            'torque_amplitude': metrics.T_friction_amplitude,
            'dominant_frequency': metrics.dominant_frequency,
            'classification': stability.classification.value,
            'steady_state_reached': ss_result.reached,
            'steady_state_start': ss_result.start_time if ss_result.reached else -1.0,
            'solver_success': True,
        }
    
    except Exception as e:
        return {
            'rpm': rpm,
            'wob': wob,
            'success': False,
            'error': str(e),
        }


def get_completed_cases(csv_file: str) -> Set[Tuple[float, float]]:
    """Read CSV and return set of (rpm, wob) cases already completed."""
    
    completed = set()
    
    if not os.path.exists(csv_file):
        return completed
    
    try:
        with open(csv_file, 'r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    rpm = float(row['rpm'])
                    wob = float(row['wob'])
                    completed.add((rpm, wob))
                except (ValueError, KeyError):
                    pass
    except Exception:
        pass
    
    return completed


def run_grid_experiment(
    config,
    num_workers: int = 1,
    output_csv: str = None,
) -> Dict:
    """
    Run grid experiment with parallel execution and resumable progress.
    
    Parameters
    ----------
    config : GridConfig
        Grid configuration.
    
    num_workers : int
        Number of parallel workers (multiprocessing). Default 1 (serial).
    
    output_csv : str
        Path to output CSV file. Default: results/tables/grid_results_{config.name}.csv
    
    Returns
    -------
    dict
        Results keyed by (rpm, wob).
    """
    
    if output_csv is None:
        output_csv = f"results/tables/grid_results_{config.name}.csv"
    
    output_path = Path(output_csv)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    
    # Check for already-completed cases
    completed = get_completed_cases(str(output_path))
    print(f"[INFO] {len(completed)} cases already completed; resuming...\n")
    
    # Build list of cases to run
    cases_to_run = []
    for rpm in config.rpm_values:
        for wob in config.wob_values:
            if (rpm, wob) not in completed:
                cases_to_run.append((rpm, wob, config.t_end, config.dt_log))
    
    print(f"[INFO] Grid: {config.name.upper()}")
    print(f"       RPM: {config.rpm_range[0]} – {config.rpm_range[1]} step {config.rpm_step}")
    print(f"       WOB: {config.wob_range[0]} – {config.wob_range[1]} step {config.wob_step}")
    print(f"       Total cases: {config.total_cases}")
    print(f"       Cases to run: {len(cases_to_run)}")
    print(f"       Output: {output_csv}\n")
    
    results = {}
    start_time = time.time()
    
    # Run cases (parallel if num_workers > 1)
    if num_workers > 1:
        print(f"[INFO] Starting {num_workers} workers...\n")
        
        with mp.Pool(num_workers) as pool:
            with tqdm(total=len(cases_to_run), desc="Running cases") as pbar:
                for result in pool.istarmap(run_single_case, cases_to_run):
                    rpm, wob = result['rpm'], result['wob']
                    results[(rpm, wob)] = result
                    
                    # Append to CSV incrementally
                    if result.get('success', False):
                        _append_to_csv(output_csv, result, is_header=len(results)==1)
                    
                    pbar.update(1)
    else:
        print("[INFO] Running serially...\n")
        
        with tqdm(total=len(cases_to_run), desc="Running cases") as pbar:
            for rpm, wob, t_end, dt_log in cases_to_run:
                result = run_single_case(rpm, wob, t_end, dt_log)
                results[(rpm, wob)] = result
                
                if result.get('success', False):
                    _append_to_csv(output_csv, result, is_header=len(results)==1)
                
                pbar.update(1)
    
    elapsed = time.time() - start_time
    
    print(f"\n[OK] Grid experiment complete")
    print(f"     Elapsed time: {elapsed:.1f} s")
    print(f"     Cases completed: {len(results)}")
    print(f"     CSV saved to: {output_csv}\n")
    
    return results


def _append_to_csv(csv_file: str, result: Dict, is_header: bool = False):
    """Append single result to CSV file."""
    
    mode = 'w' if is_header or not os.path.exists(csv_file) else 'a'
    
    with open(csv_file, mode, newline='') as f:
        fieldnames = ['rpm', 'wob', 'severity_factor', 'velocity_variation',
                      'stick_fraction', 'torque_amplitude', 'dominant_frequency',
                      'classification', 'steady_state_reached', 'steady_state_start',
                      'solver_success']
        
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        
        if is_header or mode == 'w':
            writer.writeheader()
        
        # Extract relevant fields
        row = {k: result.get(k, '') for k in fieldnames}
        writer.writerow(row)


if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description="Grid experiment: RPM × WOB sweep")
    parser.add_argument('--debug', action='store_true', help="Run DEBUG grid (5×5)")
    parser.add_argument('--production', action='store_true', help="Run PRODUCTION grid (full sweep)")
    parser.add_argument('--workers', type=int, default=1, help="Number of parallel workers")
    args = parser.parse_args()
    
    # Default: run debug first
    if not args.debug and not args.production:
        args.debug = True
    
    if args.debug:
        print("\n" + "=" * 70)
        print("DEBUG GRID EXPERIMENT")
        print("=" * 70 + "\n")
        config = create_debug_grid_config()
        run_grid_experiment(config, num_workers=args.workers)
    
    if args.production:
        print("\n" + "=" * 70)
        print("PRODUCTION GRID EXPERIMENT")
        print("=" * 70 + "\n")
        config = create_production_grid_config()
        run_grid_experiment(config, num_workers=args.workers)
