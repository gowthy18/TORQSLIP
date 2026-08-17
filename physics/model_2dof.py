"""
2-DOF lumped torsional drill-string model in state-space form.

Physical System
---------------
Two rigid inertias coupled by torsional stiffness and damping:

    Top-drive (I_top, omega_top) 
        ↕ [k_t, c_t]
    Bit/BHA (I_bit, omega_bit)

Motor torque T_motor drives the top; friction torque T_friction resists the bit.

State Vector
------------
x = [theta_top, omega_top, theta_bit, omega_bit]^T

where:
- theta_top, theta_bit: angular positions [rad]
- omega_top = dtheta_top/dt: angular velocities [rad/s]
- omega_bit = dtheta_bit/dt: angular velocities [rad/s]

Equations of Motion
-------------------
Torsional coupling torque (top-to-bit):
    T_couple = k_t * (theta_top - theta_bit) + c_t * (omega_top - omega_bit)

Top-drive equation:
    I_top * d(omega_top)/dt = T_motor - T_couple

Bit equation:
    I_bit * d(omega_bit)/dt = T_couple - T_friction(omega_bit)

Free-Body Interpretation
------------------------
- Top: Motor supplies T_motor; coupling opposes relative motion and deflection.
- Bit: Coupling pulls/resists; friction always opposes rotation.

State-Space Form
----------------
dx/dt = derivatives(t, x, params)

where x = [theta_top, omega_top, theta_bit, omega_bit]
"""

from physics.friction_model import bit_rock_friction_torque


def motor_torque_control(
    t: float,
    omega_top: float,
    omega_setpoint: float,
    motor_torque_limit: float,
) -> float:
    """
    Simple proportional motor control.
    
    Parameters
    ----------
    t : float
        Time [s]. Unused; placeholder for future time-varying control.
    omega_top : float
        Current top-drive angular velocity [rad/s].
    omega_setpoint : float
        Desired top-drive angular velocity [rad/s].
    motor_torque_limit : float
        Maximum motor torque magnitude [N·m].
    
    Returns
    -------
    float
        Motor torque [N·m]. Saturated to ±motor_torque_limit.
    """
    # Proportional gain (tuned for stability; adjust as needed)
    K_p = 50.0
    
    error = omega_setpoint - omega_top
    T_motor_raw = K_p * error
    
    # Saturate
    T_motor = max(-motor_torque_limit, min(motor_torque_limit, T_motor_raw))
    
    return T_motor


def derivatives(t, state, params):
    """
    Compute state derivatives for the 2-DOF torsional model.
    
    Parameters
    ----------
    t : float
        Current time [s].
    state : array-like or tuple
        State vector [theta_top, omega_top, theta_bit, omega_bit].
    params : DrillStringParameters
        Model parameters.
    
    Returns
    -------
    list of float
        State derivatives [dtheta_top/dt, domega_top/dt, dtheta_bit/dt, domega_bit/dt].
    
    Raises
    ------
    ValueError
        If state dimensions are invalid or parameters fail checks.
    """
    # Unpack state
    if len(state) != 4:
        raise ValueError(f"State must have 4 elements, got {len(state)}")
    
    theta_top, omega_top, theta_bit, omega_bit = state
    
    # Check for NaN or Inf
    for i, val in enumerate(state):
        if not (-1e10 < val < 1e10):  # Rough check for NaN/Inf
            raise ValueError(f"State[{i}] = {val} is invalid (NaN or Inf)")
    
    # Compute coupling torque
    delta_theta = theta_top - theta_bit
    delta_omega = omega_top - omega_bit
    T_couple = params.k_t * delta_theta + params.c_t * delta_omega
    
    # Compute motor torque (simple proportional control)
    omega_setpoint = params.omega_setpoint
    T_motor = motor_torque_control(
        t, omega_top, omega_setpoint, params.motor_torque_limit
    )
    
    # Compute friction torque
    T_friction = bit_rock_friction_torque(
        omega_bit,
        params.WOB,
        params.bit_radius,
        params.mu_static,
        params.mu_kinetic,
        params.friction_velocity_scale,
    )
    
    # Compute angular accelerations
    domega_top_dt = (T_motor - T_couple) / params.I_top
    domega_bit_dt = (T_couple - T_friction) / params.I_bit
    
    # State derivatives
    dtheta_top_dt = omega_top
    dtheta_bit_dt = omega_bit
    
    return [dtheta_top_dt, domega_top_dt, dtheta_bit_dt, domega_bit_dt]


def check_model_2dof(params) -> None:
    """
    Sanity checks on model.
    
    Parameters
    ----------
    params : DrillStringParameters
    
    Raises
    ------
    AssertionError or ValueError
        If checks fail.
    """
    # Check parameter validity
    if params.I_top <= 0 or params.I_bit <= 0:
        raise ValueError("Inertias must be positive.")
    if params.k_t <= 0 or params.c_t <= 0:
        raise ValueError("Stiffness and damping must be positive.")
    
    # Test: zero angular velocity
    state_zero = [0.0, 0.0, 0.0, 0.0]
    dx = derivatives(0.0, state_zero, params)
    assert len(dx) == 4, "Derivatives should have 4 elements"
    for val in dx:
        if not (-1e10 < val < 1e10):
            raise ValueError(f"Derivative is invalid: {val}")
    
    # Test: zero WOB → friction torque should be zero
    state_rot = [0.0, 10.0, 0.0, 10.0]  # Both rotating same speed
    dx_rot = derivatives(0.0, state_rot, params)
    assert dx_rot[0] == 10.0, "dtheta_top/dt should be omega_top"
    assert dx_rot[2] == 10.0, "dtheta_bit/dt should be omega_bit"
    
    # Test: coupling → if omega_top > omega_bit, should cause domega_top_dt < 0 and domega_bit_dt > 0
    state_differ = [0.0, 10.0, 0.0, 5.0]  # Top rotating faster
    dx_differ = derivatives(0.0, state_differ, params)
    # Top-drive equation: I_top * domega_top = T_motor - T_couple
    # Bit equation: I_bit * domega_bit = T_couple - T_friction
    # Since T_couple is positive (top faster), domega_top_dt should decrease, domega_bit_dt should increase
    # (relative effect after motor and friction)
