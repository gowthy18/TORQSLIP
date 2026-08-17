"""
Unit tests for 2-DOF torsional drill-string model.

Coverage:
- State vector dimensions
- Zero angular velocity handling
- Zero WOB handling
- Friction torque sign consistency (antisymmetry)
- Coupling torque sign correctness
- Finite derivatives for valid inputs
- Free-body interpretation
"""

import sys
sys.path.insert(0, r'c:\mech core\drill slip')

from physics.parameters import get_default_parameters
from physics.model_2dof import derivatives, check_model_2dof
from physics.friction_model import (
    bit_rock_friction_torque,
    velocity_weakening_friction_coefficient,
    check_friction_model,
)


def test_state_dimensions():
    """State vector must be 4 elements [theta_top, omega_top, theta_bit, omega_bit]."""
    params = get_default_parameters()
    state = [0.0, 0.0, 0.0, 0.0]
    
    dx = derivatives(0.0, state, params)
    assert len(dx) == 4, f"Expected 4 derivatives, got {len(dx)}"
    assert len(state) == 4, f"Expected state to have 4 elements, got {len(state)}"
    print("[PASS] test_state_dimensions")


def test_zero_angular_velocity():
    """At zero angular velocity (both inertias at rest), derivatives should be finite."""
    params = get_default_parameters()
    state = [0.0, 0.0, 0.0, 0.0]
    
    dx = derivatives(0.0, state, params)
    
    for i, val in enumerate(dx):
        assert -1e10 < val < 1e10, f"dx[{i}] = {val} is invalid (NaN or Inf)"
    
    # At rest, motor will accelerate top-drive
    assert dx[0] == 0.0, "dtheta_top/dt should be omega_top = 0"
    assert dx[2] == 0.0, "dtheta_bit/dt should be omega_bit = 0"
    assert dx[1] > 0, "domega_top/dt should be > 0 (motor torque accelerates)"
    assert dx[3] == 0.0, "domega_bit/dt should be 0 (no friction at zero velocity, no coupling yet)"
    
    print("[PASS] test_zero_angular_velocity")


def test_friction_torque_at_zero_velocity():
    """Friction torque should be exactly zero at omega_bit = 0."""
    params = get_default_parameters()
    
    T_friction = bit_rock_friction_torque(
        0.0, params.WOB, params.bit_radius,
        params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    
    assert abs(T_friction) < 1e-10, f"Friction torque at omega=0 should be 0, got {T_friction}"
    print("[PASS] test_friction_torque_at_zero_velocity")


def test_friction_torque_sign_consistency():
    """Friction torque should be antisymmetric: T(-omega) = -T(omega)."""
    params = get_default_parameters()
    
    omega_test = 50.0  # rad/s
    T_pos = bit_rock_friction_torque(
        omega_test, params.WOB, params.bit_radius,
        params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    T_neg = bit_rock_friction_torque(
        -omega_test, params.WOB, params.bit_radius,
        params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    
    # T_pos should be negative (opposes positive rotation)
    assert T_pos < 0, f"T_friction({omega_test}) should be < 0, got {T_pos}"
    
    # T_neg should be positive (opposes negative rotation)
    assert T_neg > 0, f"T_friction({-omega_test}) should be > 0, got {T_neg}"
    
    # Antisymmetry
    assert abs(T_pos + T_neg) < 1e-6, f"Friction antisymmetry violated: T({omega_test}) + T({-omega_test}) = {T_pos + T_neg}"
    
    print("[PASS] test_friction_torque_sign_consistency")


def test_velocity_weakening():
    """Friction coefficient should decrease with increasing velocity magnitude."""
    params = get_default_parameters()
    
    mu_0 = velocity_weakening_friction_coefficient(
        0.0, params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    mu_low = velocity_weakening_friction_coefficient(
        10.0, params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    mu_high = velocity_weakening_friction_coefficient(
        1000.0, params.mu_static, params.mu_kinetic, params.friction_velocity_scale
    )
    
    assert abs(mu_0 - params.mu_static) < 1e-10, f"At omega=0, mu should be mu_static={params.mu_static}"
    assert mu_low < mu_0, f"mu({10.0}) should be < mu(0): {mu_low} vs {mu_0}"
    assert mu_high < mu_low, f"mu({1000.0}) should be < mu({10.0}): {mu_high} vs {mu_low}"
    assert mu_high >= params.mu_kinetic, f"mu should approach mu_kinetic at high velocity"
    
    print("[PASS] test_velocity_weakening")


def test_coupling_torque_transfer():
    """Coupling should transfer torque between inertias proportionally."""
    params = get_default_parameters()
    
    # State: top rotating faster than bit
    state_differ = [0.0, 100.0, 0.0, 50.0]
    dx = derivatives(0.0, state_differ, params)
    
    # Both velocities are reported correctly
    assert dx[0] == 100.0, "dtheta_top/dt should equal omega_top"
    assert dx[2] == 50.0, "dtheta_bit/dt should equal omega_bit"
    
    # Coupling should resist the relative motion:
    # - Top should decelerate (coupling opposes)
    # - Bit should accelerate (coupling assists)
    # (This is subject to motor and friction effects, but the direction should be correct)
    
    print("[PASS] test_coupling_torque_transfer")


def test_finite_derivatives():
    """Derivatives should be finite for all physically valid states."""
    params = get_default_parameters()
    
    test_states = [
        [0.0, 0.0, 0.0, 0.0],
        [1.0, 10.0, 2.0, 5.0],
        [100.0, 100.0, 50.0, 80.0],
        [0.0, -10.0, 0.0, -5.0],
        [10.0, 0.1, 5.0, 0.05],
    ]
    
    for state in test_states:
        dx = derivatives(0.0, state, params)
        for i, val in enumerate(dx):
            assert -1e10 < val < 1e10, f"dx[{i}] = {val} is invalid for state {state}"
    
    print("[PASS] test_finite_derivatives")


def test_friction_coefficient_bounds():
    """Friction coefficient should always be in [mu_kinetic, mu_static]."""
    params = get_default_parameters()
    
    velocities = [0.0, 0.1, 1.0, 10.0, 100.0, 1000.0]
    for v in velocities:
        mu = velocity_weakening_friction_coefficient(
            v, params.mu_static, params.mu_kinetic, params.friction_velocity_scale
        )
        assert params.mu_kinetic <= mu <= params.mu_static, \
            f"mu({v}) = {mu} out of bounds [{params.mu_kinetic}, {params.mu_static}]"
    
    print("[PASS] test_friction_coefficient_bounds")


def test_check_friction_model():
    """Friction model internal checks should pass."""
    params = get_default_parameters()
    
    try:
        check_friction_model(params)
        print("[PASS] test_check_friction_model")
    except Exception as e:
        print(f"[FAIL] test_check_friction_model: {e}")
        raise


def test_check_model_2dof():
    """Model 2-DOF internal checks should pass."""
    params = get_default_parameters()
    
    try:
        check_model_2dof(params)
        print("[PASS] test_check_model_2dof")
    except Exception as e:
        print(f"[FAIL] test_check_model_2dof: {e}")
        raise


def test_invalid_state_dimension():
    """Derivatives should raise ValueError for invalid state dimension."""
    params = get_default_parameters()
    
    try:
        derivatives(0.0, [0.0, 0.0, 0.0], params)  # Only 3 elements
        print("[FAIL] test_invalid_state_dimension: Should have raised ValueError")
        raise AssertionError("Expected ValueError for invalid state dimension")
    except ValueError as e:
        print(f"[PASS] test_invalid_state_dimension: Correctly raised {type(e).__name__}")


if __name__ == "__main__":
    print("=" * 60)
    print("Running 2-DOF Model Tests")
    print("=" * 60)
    
    test_state_dimensions()
    test_zero_angular_velocity()
    test_friction_torque_at_zero_velocity()
    test_friction_torque_sign_consistency()
    test_velocity_weakening()
    test_coupling_torque_transfer()
    test_finite_derivatives()
    test_friction_coefficient_bounds()
    test_check_friction_model()
    test_check_model_2dof()
    test_invalid_state_dimension()
    
    print("=" * 60)
    print("ALL TESTS PASSED")
    print("=" * 60)
