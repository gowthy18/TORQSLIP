"""
Velocity-weakening bit-rock friction model for drill-string torsional dynamics.

Literature Context
------------------
- Brett, J.F. (1992). "Genesis of Torsional Drillstring Vibrations", 
  SPE Drilling Engineering, SPE-21943-PA. Foundational work on stick-slip in drilling.
  
- Richard, T., Germay, C., Detournay, E. (2007). "A Simplified Model of Drilling 
  Dynamics", Journal of the Mechanics and Physics of Solids. Bit-rock interaction 
  and drilling mechanics.

Model Status
------------
This implementation is a PHENOMENOLOGICAL VELOCITY-WEAKENING ENGINEERING APPROXIMATION,
inspired by but not verified against the exact functional forms in the cited literature.

The exact equations in these papers involve complex dependence on bit type, 
formation properties, and cutting-surface geometry that cannot be fully reconstructed 
from memory alone. This model captures the essential physics (velocity weakening, 
friction saturation) while remaining numerically robust.

Functional Form
---------------
Friction torque: T_friction = mu(omega_bit) * WOB * bit_radius * sign(omega_bit)

where mu(omega) exhibits velocity weakening:
    mu(omega) = mu_kinetic + (mu_static - mu_kinetic) / (1 + |omega| / omega_c)

This form:
- Smoothly transitions from mu_static (at omega=0) to mu_kinetic (at omega >> omega_c)
- Is antisymmetric/sign-consistent for positive and negative omega
- Is well-defined and finite everywhere, including omega=0
- Exhibits physical velocity-weakening behavior

Parameters
----------
- mu_static: coefficient at zero velocity [dimensionless]
- mu_kinetic: coefficient at high velocity [dimensionless]
- friction_velocity_scale: transition velocity omega_c [rad/s]
- WOB: weight on bit [kN]
- bit_radius: effective bit cutting radius [m]
"""

import math


def velocity_weakening_friction_coefficient(
    omega: float,
    mu_static: float,
    mu_kinetic: float,
    friction_velocity_scale: float,
) -> float:
    """
    Compute velocity-weakening friction coefficient.
    
    Parameters
    ----------
    omega : float
        Bit angular velocity [rad/s]. Can be positive or negative.
    mu_static : float
        Static friction coefficient at zero velocity.
    mu_kinetic : float
        Kinetic friction coefficient at high velocity.
    friction_velocity_scale : float
        Transition velocity [rad/s]. Larger values → sharper transition.
    
    Returns
    -------
    float
        Friction coefficient mu(omega). Always >= mu_kinetic, <= mu_static.
        
    Notes
    -----
    Functional form (antisymmetric):
        mu(omega) = mu_kinetic + (mu_static - mu_kinetic) / (1 + |omega| / omega_c)
    
    - At omega = 0: mu(0) = mu_static
    - At omega >> omega_c: mu(omega) → mu_kinetic
    - Well-defined and smooth everywhere, including omega = 0
    """
    if friction_velocity_scale <= 0:
        raise ValueError(f"friction_velocity_scale must be > 0, got {friction_velocity_scale}")
    
    # Avoid division by zero and ensure smooth behavior at omega=0
    abs_omega = abs(omega)
    transition = abs_omega / friction_velocity_scale
    
    mu = mu_kinetic + (mu_static - mu_kinetic) / (1.0 + transition)
    
    return mu


def bit_rock_friction_torque(
    omega_bit: float,
    WOB: float,
    bit_radius: float,
    mu_static: float,
    mu_kinetic: float,
    friction_velocity_scale: float,
) -> float:
    """
    Compute bit-rock friction torque.
    
    Phenomenological model: friction torque depends on bit angular velocity
    (velocity weakening), weight on bit, and effective bit radius.
    
    Parameters
    ----------
    omega_bit : float
        Bit angular velocity [rad/s].
    WOB : float
        Weight on bit [kN].
    bit_radius : float
        Effective bit cutting radius [m].
    mu_static : float
        Static friction coefficient.
    mu_kinetic : float
        Kinetic friction coefficient.
    friction_velocity_scale : float
        Velocity transition scale [rad/s].
    
    Returns
    -------
    float
        Friction torque [N·m]. Negative when omega_bit > 0 (opposes motion).
        Sign is antisymmetric: torque direction follows -sign(omega_bit).
    
    Notes
    -----
    Torque = mu(omega) * WOB * bit_radius * sign(omega)
    
    The torque always opposes the direction of bit rotation:
    - omega_bit > 0 (forward) → torque < 0 (opposing)
    - omega_bit < 0 (backward) → torque > 0 (opposing)
    - omega_bit = 0 → torque = 0
    
    WOB is in kN; internal conversion to N for torque consistency.
    """
    
    # Compute friction coefficient (always >= mu_kinetic)
    mu = velocity_weakening_friction_coefficient(
        omega_bit, mu_static, mu_kinetic, friction_velocity_scale
    )
    
    # Convert WOB from kN to N
    WOB_N = WOB * 1000.0
    
    # Torque magnitude
    torque_magnitude = mu * WOB_N * bit_radius
    
    # Antisymmetric: opposes motion
    if omega_bit > 0:
        torque = -torque_magnitude
    elif omega_bit < 0:
        torque = torque_magnitude
    else:
        torque = 0.0
    
    return torque


def check_friction_model(params) -> None:
    """
    Sanity checks on friction model parameters and behavior.
    
    Parameters
    ----------
    params : DrillStringParameters
        Model parameters.
    
    Raises
    ------
    ValueError
        If checks fail.
    """
    if params.mu_static <= 0 or params.mu_kinetic <= 0:
        raise ValueError("Friction coefficients must be positive.")
    
    if params.friction_velocity_scale <= 0:
        raise ValueError("friction_velocity_scale must be positive.")
    
    if params.WOB <= 0:
        raise ValueError("WOB must be positive.")
    
    if params.bit_radius <= 0:
        raise ValueError("bit_radius must be positive.")
    
    # Test: at zero velocity, should get mu_static
    mu_0 = velocity_weakening_friction_coefficient(
        0.0, params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    assert abs(mu_0 - params.mu_static) < 1e-10, f"At omega=0, mu should be {params.mu_static}, got {mu_0}"
    
    # Test: torque antisymmetry
    T_pos = bit_rock_friction_torque(
        100.0, params.WOB, params.bit_radius, 
        params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    T_neg = bit_rock_friction_torque(
        -100.0, params.WOB, params.bit_radius,
        params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    assert T_pos + T_neg < 1e-10, "Friction torque should be antisymmetric (T(+omega) = -T(-omega))"
    
    # Test: at zero velocity, torque is zero
    T_zero = bit_rock_friction_torque(
        0.0, params.WOB, params.bit_radius,
        params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    assert abs(T_zero) < 1e-10, "At omega=0, friction torque should be zero"
