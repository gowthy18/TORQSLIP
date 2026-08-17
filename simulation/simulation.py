"""
Integrated simulation API for closed-loop drill-string dynamics.

Combines the 2-DOF model, PI controller, and solver into a unified
simulation interface. Motor torque is computed by the controller in real time,
not pre-specified.
"""

import numpy as np
from typing import Tuple, Optional, List
from dataclasses import dataclass

from physics.parameters import DrillStringParameters, get_default_parameters
from physics.friction_model import bit_rock_friction_torque

from simulation.solver import solve_torsional_model, SolverResult
from simulation.controller import PISpeedController, rpm_to_rad_s, rad_s_to_rpm


@dataclass
class ClosedLoopState:
    """State of the closed-loop system (extended with controller state)."""
    
    t: float
    """Current time [s]."""
    
    theta_top: float
    """Top-drive angular position [rad]."""
    
    omega_top: float
    """Top-drive angular velocity [rad/s]."""
    
    theta_bit: float
    """Bit angular position [rad]."""
    
    omega_bit: float
    """Bit angular velocity [rad/s]."""
    
    T_motor: float
    """Motor torque [N·m]."""
    
    T_friction: float
    """Friction torque [N·m]."""
    
    T_couple: float
    """Torsional coupling torque [N·m]."""


def make_closed_loop_derivative(
    params: DrillStringParameters,
    controller: PISpeedController,
    rpm_setpoint: float,
) -> callable:
    """
    Create a derivative function that includes the PI controller.
    
    The controller is called at each timestep to compute T_motor based on
    current omega_top and the setpoint.
    
    Parameters
    ----------
    params : DrillStringParameters
        Model parameters.
    
    controller : PISpeedController
        PI controller instance (state will be updated).
    
    rpm_setpoint : float
        Speed setpoint [RPM]. Converted to rad/s internally.
    
    Returns
    -------
    callable
        Signature: derivatives(t, state) -> [dθ_top/dt, dω_top/dt, dθ_bit/dt, dω_bit/dt]
        Also handles controller updates internally.
    
    Notes
    -----
    This function captures controller state internally. For multi-run simulations,
    the controller must be reset between runs.
    """
    
    omega_setpoint = rpm_to_rad_s(rpm_setpoint)
    
    def closed_loop_derivatives(t, state, _):
        """
        Closed-loop derivatives with PI control.
        
        state = [θ_top, ω_top, θ_bit, ω_bit]
        
        At each call:
        1. Compute T_motor from controller feedback
        2. Call open-loop model derivatives with T_motor
        """
        
        theta_top, omega_top, theta_bit, omega_bit = state
        
        # Controller computes motor torque
        T_motor = controller.step(omega_setpoint, omega_top, saturation_flag=None)
        
        # Torsional coupling
        delta_theta = theta_top - theta_bit
        delta_omega = omega_top - omega_bit
        T_couple = params.k_t * delta_theta + params.c_t * delta_omega
        
        # Friction torque
        T_friction = bit_rock_friction_torque(
            omega_bit, params.WOB, params.bit_radius,
            params.mu_static, params.mu_kinetic, params.friction_velocity_scale
        )
        
        # State derivatives
        dtheta_top_dt = omega_top
        domega_top_dt = (T_motor - T_couple) / params.I_top
        dtheta_bit_dt = omega_bit
        domega_bit_dt = (T_couple - T_friction) / params.I_bit
        
        return [dtheta_top_dt, domega_top_dt, dtheta_bit_dt, domega_bit_dt]
    
    return closed_loop_derivatives


@dataclass
class SimulationResult:
    """Container for complete simulation output."""
    
    # Time and state trajectories
    t: np.ndarray
    """Time vector [s]."""
    
    theta_top: np.ndarray
    """Top-drive angular position [rad]."""
    
    omega_top: np.ndarray
    """Top-drive angular velocity [rad/s]."""
    
    theta_bit: np.ndarray
    """Bit angular position [rad]."""
    
    omega_bit: np.ndarray
    """Bit angular velocity [rad/s]."""
    
    # Derived signals
    T_motor: np.ndarray
    """Motor torque time series [N·m]. Reconstructed from controller state."""
    
    T_friction: np.ndarray
    """Friction torque time series [N·m]. Computed from omega_bit."""
    
    torsional_twist: np.ndarray
    """Torsional twist (θ_top - θ_bit) [rad]."""
    
    # Solver diagnostics
    solver_result: SolverResult
    """Complete solver diagnostics."""
    
    rpm_setpoint: float
    """Speed setpoint [RPM]."""
    
    wob: float
    """Weight on bit [kN]."""
    
    @property
    def success(self) -> bool:
        """True if solver completed successfully."""
        return self.solver_result.success


def run_simulation(
    rpm_setpoint: float,
    wob: float,
    params: Optional[DrillStringParameters] = None,
    t_end: float = 10.0,
    dt_log: float = 0.01,
    max_step: float = 0.01,
    method: str = "RK45",
    rtol: float = 1e-8,
    atol: float = 1e-10,
    Kp: float = 50.0,
    Ki: float = 5.0,
    T_motor_max: float = 200.0,
) -> SimulationResult:
    """
    Run a complete closed-loop simulation with PI controller.
    
    Parameters
    ----------
    rpm_setpoint : float
        Speed setpoint [RPM]. Will be converted to rad/s internally.
    
    wob : float
        Weight on bit [kN]. Overrides params.WOB if provided.
    
    params : DrillStringParameters, optional
        Model parameters. If None, uses defaults.
    
    t_end : float
        Simulation end time [s]. Default 10.0.
    
    dt_log : float
        Logging time step [s]. Default 0.01 (100 Hz sample rate).
    
    max_step : float
        Maximum solver step size [s]. Default 0.01.
    
    method : str
        Solver method ("RK45", "BDF", "Radau"). Default "RK45".
    
    rtol, atol : float
        Solver tolerances. Defaults 1e-8, 1e-10.
    
    Kp, Ki, T_motor_max : float
        PI controller parameters (proportional gain, integral gain, motor torque limit).
        Defaults: Kp=50.0, Ki=5.0, T_motor_max=200.0 (illustrative, not field-verified).
    
    Returns
    -------
    SimulationResult
        Complete simulation output with trajectories and diagnostics.
    
    Raises
    ------
    ValueError
        If inputs are invalid.
    RuntimeError
        If solver fails.
    """
    
    if params is None:
        params = get_default_parameters()
    
    # Override WOB
    params.WOB = wob
    
    # Initialize controller
    controller = PISpeedController(Kp=Kp, Ki=Ki, T_motor_max=T_motor_max, dt=dt_log)
    controller.reset()
    
    # Create closed-loop derivative function
    derivative_func = make_closed_loop_derivative(params, controller, rpm_setpoint)
    
    # Initial state: both at rest
    initial_state = [0.0, 0.0, 0.0, 0.0]
    
    # Logging times
    t_span = (0.0, t_end)
    t_eval = np.arange(0.0, t_end + dt_log, dt_log)
    
    # Solve
    solver_result = solve_torsional_model(
        derivative_func,
        initial_state,
        t_span,
        t_eval=t_eval,
        method=method,
        rtol=rtol,
        atol=atol,
        max_step=max_step,
        params=None,  # params are captured in derivative_func
    )
    
    # Extract state trajectories
    t = solver_result.t
    theta_top = solver_result.y[0]
    omega_top = solver_result.y[1]
    theta_bit = solver_result.y[2]
    omega_bit = solver_result.y[3]
    
    # Reconstruct T_motor and T_friction over the trajectory
    # (requires replaying controller and model, but for post-processing)
    T_motor = np.zeros(len(t))
    T_friction = np.zeros(len(t))
    
    # Reset controller to replay
    controller.reset()
    omega_setpoint = rpm_to_rad_s(rpm_setpoint)
    
    for i in range(len(t)):
        T_motor[i] = controller.step(omega_setpoint, omega_top[i], saturation_flag=None)
        T_friction[i] = bit_rock_friction_torque(
            omega_bit[i], params.WOB, params.bit_radius,
            params.mu_static, params.mu_kinetic, params.friction_velocity_scale
        )
    
    # Torsional twist
    torsional_twist = theta_top - theta_bit
    
    # Package result
    result = SimulationResult(
        t=t,
        theta_top=theta_top,
        omega_top=omega_top,
        theta_bit=theta_bit,
        omega_bit=omega_bit,
        T_motor=T_motor,
        T_friction=T_friction,
        torsional_twist=torsional_twist,
        solver_result=solver_result,
        rpm_setpoint=rpm_setpoint,
        wob=wob,
    )
    
    return result
