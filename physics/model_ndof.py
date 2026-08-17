"""
Generalized N-DOF torsional drill-string model.

Discretizes the continuous drill string as a chain of N lumped inertias
connected by torsional springs and dampers. Supports arbitrary N (tested
N = 2, 4, 6, 8, 10, 15, 20).

State vector: [θ_1, ω_1, θ_2, ω_2, ..., θ_N, ω_N]  (2N elements)
             where θ_i = angular position, ω_i = angular velocity

Governing equation (state-space form):
  M * α + C * ω + K * θ = F_external
  
where:
  M = mass (inertia) matrix
  K = stiffness matrix
  C = damping matrix
  α = angular acceleration vector
  ω = angular velocity vector
  θ = angular position vector
  F_external = external torques (motor at node 1, friction at node N)

Discretization assumptions:
  - Uniform distribution: each segment has equal length, diameter
  - If nonuniform justified, specify explicitly in __init__
  - Top-drive (node 1) receives motor torque T_motor
  - Bit (node N) experiences friction torque T_friction
  - Internal coupling: k_i between nodes i and i+1, c_i damping
"""

import numpy as np
from typing import Tuple, Optional, List
from dataclasses import dataclass


@dataclass
class NDOFConfig:
    """Configuration for N-DOF model."""
    
    N: int
    """Number of DOF (lumped inertias)."""
    
    inertias: np.ndarray
    """Inertia of each node [kg·m²]. Shape: (N,)."""
    
    stiffnesses: np.ndarray
    """Torsional stiffness between adjacent nodes [N·m/rad]. Shape: (N-1,)."""
    
    dampings: np.ndarray
    """Torsional damping between adjacent nodes [N·m·s/rad]. Shape: (N-1,)."""
    
    description: str
    """Human-readable description (e.g., 'uniform', 'concentrated at ends')."""


def make_uniform_ndof_config(
    N: int,
    I_top: float,
    I_bit: float,
    I_mid: Optional[float] = None,
    k_total: float = 3000.0,
    c_total: float = 100.0,
) -> NDOFConfig:
    """
    Create uniform N-DOF configuration.
    
    Distributes the drill string uniformly:
    - Inertias: interpolate from I_top to I_bit, or use constant if I_mid provided
    - Stiffnesses: equal distribution of total k_total
    - Dampings: equal distribution of total c_total
    
    Parameters
    ----------
    N : int
        Number of DOF.
    
    I_top : float
        Top-drive inertia [kg·m²].
    
    I_bit : float
        Bit inertia [kg·m²].
    
    I_mid : float, optional
        If provided, use constant inertia for intermediate nodes.
        If None, linearly interpolate from I_top to I_bit.
    
    k_total : float
        Total torsional stiffness [N·m/rad] distributed evenly.
    
    c_total : float
        Total torsional damping [N·m·s/rad] distributed evenly.
    
    Returns
    -------
    NDOFConfig
        Configuration for N-DOF model.
    """
    
    if N < 2:
        raise ValueError(f"N must be >= 2, got {N}")
    
    # Inertias
    if I_mid is None:
        # Linear interpolation
        inertias = np.linspace(I_top, I_bit, N)
    else:
        # Constant intermediate inertia
        inertias = np.ones(N) * I_mid
        inertias[0] = I_top
        inertias[-1] = I_bit
    
    # Stiffnesses: equal distribution
    stiffnesses = np.ones(N - 1) * (k_total / (N - 1))
    
    # Dampings: equal distribution
    dampings = np.ones(N - 1) * (c_total / (N - 1))
    
    description = f"Uniform N={N}: I interpolated {I_top}→{I_bit}, k/N={k_total/(N-1):.1f}, c/N={c_total/(N-1):.1f}"
    
    return NDOFConfig(
        N=N,
        inertias=inertias,
        stiffnesses=stiffnesses,
        dampings=dampings,
        description=description,
    )


def build_mass_matrix(config: NDOFConfig) -> np.ndarray:
    """
    Build mass (inertia) matrix M for state-space: [θ, ω].
    
    Full second-order system: M*θ'' + C*θ' + K*θ = F
    Rewritten as first-order: x' = A*x + B*u where x = [θ, ω]
    
    Mass matrix for first-order form:
    M_full = [0,    0  ]
             [M_inv, 0  ]
    
    where M_inv = diag(1/I_1, 1/I_2, ..., 1/I_N)
    
    Returns
    -------
    np.ndarray
        Mass matrix for first-order system. Shape: (2N, 2N).
    
    Notes
    -----
    In state-space form x' = A*x + B*u with x = [θ, ω], the "mass" matrix
    is actually the identity with inertial inverse; handled in derivative function.
    Here we return M_inv for explicit formulation if needed.
    """
    
    M_inv = np.diag(1.0 / config.inertias)
    
    # Full 2N x 2N mass matrix
    M_full = np.zeros((2 * config.N, 2 * config.N))
    M_full[config.N:, config.N:] = M_inv
    
    return M_full


def build_stiffness_matrix(config: NDOFConfig) -> np.ndarray:
    """
    Build stiffness matrix K for the torsional system.
    
    K is tridiagonal: K[i,i] = k_{i-1} + k_i (spring stiffness on both sides),
                      K[i,i±1] = -k_i or -k_{i-1}
    
    Boundary:
      - K[0, 0] = k_0 (only spring to node 2)
      - K[N-1, N-1] = k_{N-2} (only spring to node N-1)
    
    Parameters
    ----------
    config : NDOFConfig
        Model configuration.
    
    Returns
    -------
    np.ndarray
        Stiffness matrix. Shape: (N, N).
    """
    
    N = config.N
    k = config.stiffnesses  # Length N-1
    
    K = np.zeros((N, N))
    
    # Diagonal: sum of stiffnesses on both sides
    for i in range(N):
        if i == 0:
            K[i, i] = k[0]  # Only spring to next node
        elif i == N - 1:
            K[i, i] = k[N - 2]  # Only spring to previous node
        else:
            K[i, i] = k[i - 1] + k[i]  # Springs on both sides
    
    # Off-diagonal: negative couplings
    for i in range(N - 1):
        K[i, i + 1] = -k[i]
        K[i + 1, i] = -k[i]
    
    return K


def build_damping_matrix(config: NDOFConfig) -> np.ndarray:
    """
    Build damping matrix C (same structure as K).
    
    C[i, j] follows the same tridiagonal pattern as K, but with dampings.
    
    Parameters
    ----------
    config : NDOFConfig
        Model configuration.
    
    Returns
    -------
    np.ndarray
        Damping matrix. Shape: (N, N).
    """
    
    N = config.N
    c = config.dampings  # Length N-1
    
    C = np.zeros((N, N))
    
    # Diagonal
    for i in range(N):
        if i == 0:
            C[i, i] = c[0]
        elif i == N - 1:
            C[i, i] = c[N - 2]
        else:
            C[i, i] = c[i - 1] + c[i]
    
    # Off-diagonal
    for i in range(N - 1):
        C[i, i + 1] = -c[i]
        C[i + 1, i] = -c[i]
    
    return C


def make_ndof_derivative(
    config: NDOFConfig,
    controller,
    rpm_setpoint: float,
    params,
) -> callable:
    """
    Create derivative function for N-DOF system with PI controller and friction.
    
    State vector: [θ_1, ..., θ_N, ω_1, ..., ω_N]  (length 2N)
    
    System:
      θ'_i = ω_i
      M_ii * ω'_i = F_i - sum_j (K_ij * θ_j + C_ij * ω_j)
    
    where F_1 = T_motor (from controller), F_N = -T_friction, F_i = 0 for i=2..N-1
    
    Parameters
    ----------
    config : NDOFConfig
        Model configuration (N, inertias, K, C).
    
    controller : PISpeedController
        PI controller instance.
    
    rpm_setpoint : float
        Speed setpoint [RPM]. Converted to rad/s.
    
    params : DrillStringParameters
        Parameters (for friction model).
    
    Returns
    -------
    callable
        Signature: derivatives(t, state) -> state_derivatives
    """
    
    N = config.N
    M_inv = np.diag(1.0 / config.inertias)
    K = build_stiffness_matrix(config)
    C = build_damping_matrix(config)
    omega_setpoint = rpm_setpoint * (2 * np.pi) / 60.0
    
    from physics.friction_model import bit_rock_friction_torque
    
    def derivatives(t, state, _):
        """Compute state derivatives."""
        
        # Unpack state: [θ_1, ..., θ_N, ω_1, ..., ω_N]
        theta = state[:N]
        omega = state[N:]
        
        # Motor torque from controller (acts on node 1)
        T_motor = controller.step(omega_setpoint, omega[0], saturation_flag=None)
        
        # Friction torque (acts on node N)
        T_friction = bit_rock_friction_torque(
            omega[-1], params.WOB, params.bit_radius,
            params.mu_static, params.mu_kinetic, params.friction_velocity_scale
        )
        
        # External torque vector
        F = np.zeros(N)
        F[0] = T_motor
        F[-1] = -T_friction  # Negative because friction opposes motion
        
        # Coupling torques: K*θ + C*ω
        coupling = K @ theta + C @ omega
        
        # Angular accelerations: M^-1 * (F - coupling)
        alpha = M_inv @ (F - coupling)
        
        # State derivatives: [θ', ω']
        derivatives_list = np.concatenate([omega, alpha]).tolist()
        
        return derivatives_list
    
    return derivatives


def compute_natural_frequencies(config: NDOFConfig) -> Tuple[np.ndarray, np.ndarray]:
    """
    Compute natural frequencies of the undamped linearized system.
    
    Solves: K*φ = ω²*M*φ
    
    where M = diag(I_1, ..., I_N) and K is torsional stiffness matrix.
    
    Returns
    -------
    (eigenvalues, natural_frequencies_hz)
        eigenvalues [rad²/s²], natural_frequencies_hz [Hz]
    
    Notes
    -----
    One eigenvalue is zero (rigid body mode). The non-zero eigenvalues
    correspond to torsional modes.
    """
    
    M = np.diag(config.inertias)
    K = build_stiffness_matrix(config)
    
    # Solve generalized eigenvalue problem: K*phi = lambda*M*phi
    eigenvalues, _ = np.linalg.eig(K, M)
    eigenvalues = np.sort(eigenvalues)
    
    # Convert to natural frequencies
    # ω_n = sqrt(λ) [rad/s]
    omega_n_rad_s = np.sqrt(np.maximum(eigenvalues, 0))  # Guard against small negative (numerics)
    
    # Convert to Hz
    f_n_hz = omega_n_rad_s / (2 * np.pi)
    
    return omega_n_rad_s, f_n_hz


def get_2dof_equivalent_config() -> NDOFConfig:
    """
    Return the 2-DOF configuration that should match the original model.
    
    Used for consistency checks.
    """
    
    return make_uniform_ndof_config(
        N=2,
        I_top=1000.0,
        I_bit=50.0,
        k_total=3000.0,
        c_total=100.0,
    )
