"""
Modal analysis: compute natural frequencies and mode shapes.

Solves the undamped eigenvalue problem: K*φ = λ*M*φ
to find natural frequencies and mode shapes of the drill string.
"""

import numpy as np
import csv
from pathlib import Path
from dataclasses import dataclass
from typing import Tuple, List

from physics.model_ndof import (
    NDOFConfig, build_stiffness_matrix
)


@dataclass
class ModalAnalysisResult:
    """Result of modal analysis."""
    
    N: int
    """Number of DOF."""
    
    config: NDOFConfig
    """Model configuration."""
    
    eigenvalues: np.ndarray
    """Eigenvalues (ω_n²) [rad²/s²]. Shape: (N,)."""
    
    omega_n_rad_s: np.ndarray
    """Natural frequencies [rad/s]. Shape: (N,)."""
    
    f_n_hz: np.ndarray
    """Natural frequencies [Hz]. Shape: (N,)."""
    
    mode_shapes: np.ndarray
    """Mode shape vectors (eigenvectors). Shape: (N, N)."""
    
    rigid_body_index: int
    """Index of rigid-body zero-frequency mode."""
    
    torsional_modes: np.ndarray
    """Frequencies of non-zero torsional modes [Hz]."""


def compute_modal_analysis(config: NDOFConfig) -> ModalAnalysisResult:
    """
    Compute natural frequencies and mode shapes.
    
    Solves: K*φ = λ*M*φ
    
    where M = diag(I_1, ..., I_N) and K is torsional stiffness matrix.
    
    Parameters
    ----------
    config : NDOFConfig
        Model configuration.
    
    Returns
    -------
    ModalAnalysisResult
        Natural frequencies, mode shapes, and diagnostics.
    """
    
    N = config.N
    
    # Build matrices
    M = np.diag(config.inertias)
    K = build_stiffness_matrix(config)
    
    # Solve generalized eigenvalue problem
    eigenvalues, eigenvectors = np.linalg.eig(K @ np.linalg.inv(M))
    
    # Sort by eigenvalue
    idx = np.argsort(eigenvalues)
    eigenvalues = eigenvalues[idx]
    eigenvectors = eigenvectors[:, idx]
    
    # Convert to natural frequencies
    omega_n_rad_s = np.sqrt(np.maximum(eigenvalues, 0))
    f_n_hz = omega_n_rad_s / (2 * np.pi)
    
    # Identify rigid-body mode (first zero-frequency mode)
    # Tolerance for numerical noise
    rigid_body_tol = 1e-6
    rigid_body_modes = np.where(omega_n_rad_s < rigid_body_tol)[0]
    
    if len(rigid_body_modes) > 0:
        rigid_body_index = rigid_body_modes[0]
    else:
        # Shouldn't happen for well-posed system, but handle gracefully
        rigid_body_index = -1
    
    # Extract torsional modes (non-zero frequencies)
    if rigid_body_index >= 0:
        torsional_f_hz = f_n_hz[rigid_body_index + 1:]
    else:
        torsional_f_hz = f_n_hz[f_n_hz > rigid_body_tol]
    
    result = ModalAnalysisResult(
        N=N,
        config=config,
        eigenvalues=eigenvalues,
        omega_n_rad_s=omega_n_rad_s,
        f_n_hz=f_n_hz,
        mode_shapes=eigenvectors,
        rigid_body_index=rigid_body_index,
        torsional_modes=torsional_f_hz,
    )
    
    return result


def print_modal_summary(result: ModalAnalysisResult):
    """Print human-readable modal analysis summary."""
    
    print("\n" + "=" * 70)
    print(f"MODAL ANALYSIS: N={result.N}")
    print("=" * 70)
    print(result.config.description)
    print()
    
    print("Natural frequencies:")
    for i, (f, omega) in enumerate(zip(result.f_n_hz, result.omega_n_rad_s)):
        label = "(rigid body)" if i == result.rigid_body_index else "(torsional)"
        print(f"  Mode {i}: f={f:12.6f} Hz, ω={omega:12.6f} rad/s  {label}")
    
    print(f"\nFirst torsional mode: {result.torsional_modes[0]:.6f} Hz")
    print(f"Number of torsional modes: {len(result.torsional_modes)}")
    print("=" * 70 + "\n")


def save_modal_results_csv(result: ModalAnalysisResult, filepath: str):
    """
    Save modal analysis results to CSV.
    
    Columns: mode_index, frequency_hz, frequency_rad_s, mode_type, eigenvalue
    """
    
    filepath = Path(filepath)
    filepath.parent.mkdir(parents=True, exist_ok=True)
    
    with open(filepath, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['mode_index', 'frequency_hz', 'frequency_rad_s',
                         'eigenvalue_rad2_s2', 'mode_type', 'N', 'description'])
        
        for i, (f_hz, omega_rad_s, eig) in enumerate(zip(result.f_n_hz, result.omega_n_rad_s, result.eigenvalues)):
            if i == result.rigid_body_index:
                mode_type = 'rigid_body'
            else:
                mode_type = 'torsional'
            
            writer.writerow([i, f_hz, omega_rad_s, eig, mode_type, result.N, result.config.description])
    
    print(f"[SAVED] Modal results to {filepath}")


def compute_convergence_study(
    N_values: List[int],
    I_top: float = 1000.0,
    I_bit: float = 50.0,
    k_total: float = 3000.0,
) -> dict:
    """
    Compute natural frequencies for a range of N values.
    
    Returns dict mapping N -> first_torsional_frequency_hz
    """
    
    from physics.model_ndof import make_uniform_ndof_config
    
    results = {}
    
    for N in N_values:
        config = make_uniform_ndof_config(N, I_top, I_bit, k_total=k_total)
        modal_result = compute_modal_analysis(config)
        
        # First torsional mode (after rigid body)
        if len(modal_result.torsional_modes) > 0:
            first_torsional_freq = modal_result.torsional_modes[0]
        else:
            first_torsional_freq = np.nan
        
        results[N] = {
            'frequency_hz': first_torsional_freq,
            'omega_rad_s': first_torsional_freq * 2 * np.pi if not np.isnan(first_torsional_freq) else np.nan,
            'modal_result': modal_result,
        }
    
    return results


def compute_modal_frequencies(params, n_dof: int = 2) -> np.ndarray:
    """
    Compute natural frequencies for given parameters.
    
    Convenience function for sensitivity analysis.
    
    Args:
        params: DrillStringParameters object
        n_dof: Number of DOF (default 2)
    
    Returns:
        Array of natural frequencies [Hz]
    """
    from physics.model_ndof import make_uniform_ndof_config
    
    config = make_uniform_ndof_config(
        n_dof, 
        I_top=params.I_top,
        I_bit=params.I_bit,
        k_total=params.k_t
    )
    
    modal_result = compute_modal_analysis(config)
    return modal_result.f_n_hz
