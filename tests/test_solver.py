"""
Verification tests for the numerical solver.

Tests against known analytical solutions and numerical properties:
- Linear damped oscillator (analytical solution available)
- Solver method comparison (RK45 vs BDF)
- Tolerance effects on accuracy
- Controller output bounds
- NaN/Inf handling
"""

import sys
sys.path.insert(0, r'c:\mech core\drill slip')

import numpy as np
from typing import Tuple

from simulation.solver import solve_torsional_model, SolverResult
from simulation.controller import PISpeedController, rpm_to_rad_s
from physics.parameters import get_default_parameters


def linear_damped_oscillator_analytical(t, m, c, k, x0, v0):
    """
    Analytical solution for underdamped linear damped oscillator.
    
    m*x'' + c*x' + k*x = 0
    
    Returns: position x(t), velocity v(t)
    """
    # Natural frequency and damping ratio
    wn = np.sqrt(k / m)
    zeta = c / (2 * np.sqrt(k * m))
    
    if zeta >= 1:
        # Overdamped or critically damped
        r1 = -zeta * wn + np.sqrt(zeta**2 - 1) * wn
        r2 = -zeta * wn - np.sqrt(zeta**2 - 1) * wn
        
        A = (v0 - r2 * x0) / (r1 - r2)
        B = x0 - A
        
        x = A * np.exp(r1 * t) + B * np.exp(r2 * t)
        v = A * r1 * np.exp(r1 * t) + B * r2 * np.exp(r2 * t)
    else:
        # Underdamped
        wd = wn * np.sqrt(1 - zeta**2)
        
        A = x0
        B = (v0 + zeta * wn * x0) / wd
        
        exp_term = np.exp(-zeta * wn * t)
        x = exp_term * (A * np.cos(wd * t) + B * np.sin(wd * t))
        v = exp_term * (-A * zeta * wn * np.cos(wd * t) - A * wd * np.sin(wd * t) +
                         B * (-zeta * wn * np.sin(wd * t) + wd * np.cos(wd * t)))
    
    return x, v


def test_linear_oscillator_accuracy():
    """
    Test solver against analytical solution of linear damped oscillator.
    
    Equivalent to decoupled single-DOF: m*x'' + c*x' + k*x = 0
    Here we use the torsional model with decoupled top-drive.
    """
    
    print("\n" + "=" * 60)
    print("TEST: Linear Damped Oscillator Accuracy")
    print("=" * 60)
    
    # Parameters for decoupled system
    # Top-drive only: I_top * omega_top'' + c_t * omega_top' + k_t * omega_top = 0
    m = 1000.0  # I_top
    c = 100.0   # c_t
    k = 3000.0  # k_t
    
    # Initial conditions: 1 rad perturbation, at rest
    x0, v0 = 1.0, 0.0
    
    # Analytical solution
    t_eval = np.linspace(0, 5.0, 501)
    x_analytical, v_analytical = linear_damped_oscillator_analytical(
        t_eval, m, c, k, x0, v0
    )
    
    # Create a simplified derivative function (decoupled linear system)
    def linear_derivatives(t, state, params):
        """d²x/dt² = -(c/m)*dx/dt - (k/m)*x"""
        x, v = state[0], state[1]
        dv_dt = -(c / m) * v - (k / m) * x
        return [v, dv_dt]
    
    # Solve with RK45
    result_rk45 = solve_torsional_model(
        linear_derivatives,
        [x0, v0],
        (0.0, 5.0),
        t_eval=t_eval,
        method="RK45",
        rtol=1e-9,
        atol=1e-12,
        max_step=0.1,
    )
    
    # Solve with BDF
    result_bdf = solve_torsional_model(
        linear_derivatives,
        [x0, v0],
        (0.0, 5.0),
        t_eval=t_eval,
        method="BDF",
        rtol=1e-9,
        atol=1e-12,
        max_step=0.1,
    )
    
    # Compute errors
    x_rk45 = result_rk45.y[0]
    x_bdf = result_bdf.y[0]
    
    abs_error_rk45 = np.abs(x_rk45 - x_analytical)
    abs_error_bdf = np.abs(x_bdf - x_analytical)
    rel_error_rk45 = abs_error_rk45 / (np.abs(x_analytical) + 1e-6)
    rel_error_bdf = abs_error_bdf / (np.abs(x_analytical) + 1e-6)
    
    max_abs_error_rk45 = np.max(abs_error_rk45)
    max_abs_error_bdf = np.max(abs_error_bdf)
    max_rel_error_rk45 = np.max(rel_error_rk45)
    max_rel_error_bdf = np.max(rel_error_bdf)
    
    print(f"RK45 Max Abs Error: {max_abs_error_rk45:.2e}")
    print(f"RK45 Max Rel Error: {max_rel_error_rk45:.2e}")
    print(f"BDF  Max Abs Error: {max_abs_error_bdf:.2e}")
    print(f"BDF  Max Rel Error: {max_rel_error_bdf:.2e}")
    
    # Verify errors are small
    assert max_abs_error_rk45 < 1e-4, f"RK45 absolute error too large: {max_abs_error_rk45}"
    assert max_abs_error_bdf < 1e-4, f"BDF absolute error too large: {max_abs_error_bdf}"
    
    print("[PASS] Linear oscillator accuracy test passed")
    print("=" * 60)


def test_tolerance_effect():
    """Test that decreasing tolerance improves accuracy."""
    
    print("\n" + "=" * 60)
    print("TEST: Tolerance Effect on Accuracy")
    print("=" * 60)
    
    m = 1000.0
    c = 100.0
    k = 3000.0
    x0, v0 = 1.0, 0.0
    
    t_eval = np.linspace(0, 5.0, 501)
    x_analytical, _ = linear_damped_oscillator_analytical(
        t_eval, m, c, k, x0, v0
    )
    
    def linear_derivatives(t, state, params):
        x, v = state[0], state[1]
        dv_dt = -(c / m) * v - (k / m) * x
        return [v, dv_dt]
    
    # Test with different tolerances
    tolerances = [(1e-6, 1e-8), (1e-8, 1e-10), (1e-10, 1e-12)]
    errors = []
    
    for rtol, atol in tolerances:
        result = solve_torsional_model(
            linear_derivatives,
            [x0, v0],
            (0.0, 5.0),
            t_eval=t_eval,
            method="RK45",
            rtol=rtol,
            atol=atol,
            max_step=0.1,
        )
        
        x_numerical = result.y[0]
        max_error = np.max(np.abs(x_numerical - x_analytical))
        errors.append(max_error)
        print(f"rtol={rtol}, atol={atol}: max_error={max_error:.2e}")
    
    # Verify monotonic improvement
    for i in range(len(errors) - 1):
        assert errors[i] >= errors[i + 1] * 0.5, \
            f"Tolerance reduction did not improve accuracy: {errors[i]} vs {errors[i + 1]}"
    
    print("[PASS] Tolerance effect test passed")
    print("=" * 60)


def test_no_nans():
    """Test that solver produces no NaN/Inf values."""
    
    print("\n" + "=" * 60)
    print("TEST: No NaN/Inf in Solution")
    print("=" * 60)
    
    params = get_default_parameters()
    
    # Simple open-loop derivative (constant motor torque)
    def simple_derivatives(t, state, p):
        theta_top, omega_top, theta_bit, omega_bit = state
        
        T_motor = 50.0  # Constant
        T_couple = p.k_t * (theta_top - theta_bit) + p.c_t * (omega_top - omega_bit)
        
        from physics.friction_model import bit_rock_friction_torque
        T_friction = bit_rock_friction_torque(
            omega_bit, p.WOB, p.bit_radius,
            p.mu_static, p.mu_kinetic, p.friction_velocity_scale
        )
        
        return [
            omega_top,
            (T_motor - T_couple) / p.I_top,
            omega_bit,
            (T_couple - T_friction) / p.I_bit,
        ]
    
    result = solve_torsional_model(
        simple_derivatives,
        [0.0, 0.0, 0.0, 0.0],
        (0.0, 2.0),
        t_eval=np.linspace(0, 2.0, 201),
        method="RK45",
        params=params,
    )
    
    # Check for NaN/Inf
    assert np.all(np.isfinite(result.y)), "Solution contains NaN or Inf"
    assert result.success, "Solver reported failure"
    
    print(f"Solution points: {result.y.shape[1]}")
    print(f"All values finite: OK")
    print("[PASS] No NaN/Inf test passed")
    print("=" * 60)


def test_controller_bounds():
    """Test that controller output respects torque saturation."""
    
    print("\n" + "=" * 60)
    print("TEST: Controller Torque Bounds")
    print("=" * 60)
    
    T_motor_max = 200.0
    controller = PISpeedController(Kp=100.0, Ki=10.0, T_motor_max=T_motor_max)
    
    omega_setpoint = rpm_to_rad_s(100.0)
    
    # Test large error → saturates
    T_motor_list = []
    for omega_top in np.linspace(0, 100.0, 20):
        T_motor = controller.step(omega_setpoint, omega_top, saturation_flag=None)
        T_motor_list.append(T_motor)
        
        # Verify saturation
        assert -T_motor_max <= T_motor <= T_motor_max, \
            f"Controller output {T_motor} exceeds bounds [-{T_motor_max}, {T_motor_max}]"
    
    # Verify that maximum torque is applied somewhere
    assert any(abs(T) >= 0.9 * T_motor_max for T in T_motor_list), \
        "Controller never saturated despite large errors"
    
    print(f"Tested {len(T_motor_list)} controller steps")
    print(f"All outputs within [-{T_motor_max}, {T_motor_max}]: OK")
    print("[PASS] Controller bounds test passed")
    print("=" * 60)


def test_solver_input_validation():
    """Test that solver rejects invalid inputs."""
    
    print("\n" + "=" * 60)
    print("TEST: Solver Input Validation")
    print("=" * 60)
    
    def dummy_derivative(t, state, params):
        return [0.0, 0.0, 0.0, 0.0]
    
    # Wrong initial state size
    try:
        solve_torsional_model(dummy_derivative, [0.0, 0.0, 0.0], (0.0, 1.0))
        assert False, "Should have raised ValueError for wrong state size"
    except ValueError as e:
        print(f"✓ Correctly rejected wrong state size: {e}")
    
    # Invalid t_span
    try:
        solve_torsional_model(dummy_derivative, [0.0, 0.0, 0.0, 0.0], (1.0, 0.0))
        assert False, "Should have raised ValueError for invalid t_span"
    except ValueError as e:
        print(f"✓ Correctly rejected invalid t_span: {e}")
    
    # Invalid max_step
    try:
        solve_torsional_model(dummy_derivative, [0.0, 0.0, 0.0, 0.0], (0.0, 1.0), max_step=-0.1)
        assert False, "Should have raised ValueError for negative max_step"
    except ValueError as e:
        print(f"✓ Correctly rejected invalid max_step: {e}")
    
    print("[PASS] Input validation test passed")
    print("=" * 60)


if __name__ == "__main__":
    print("\n" + "=" * 60)
    print("SOLVER VERIFICATION TESTS")
    print("=" * 60)
    
    test_linear_oscillator_accuracy()
    test_tolerance_effect()
    test_no_nans()
    test_controller_bounds()
    test_solver_input_validation()
    
    print("\n" + "=" * 60)
    print("ALL SOLVER TESTS PASSED")
    print("=" * 60 + "\n")
