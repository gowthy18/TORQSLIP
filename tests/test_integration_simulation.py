"""
Integration test: verify closed-loop simulation runs without error.

Tests the full pipeline: solver + controller + model.
Does not check for stick-slip; just verifies no crashes/NaNs.
"""

import sys
sys.path.insert(0, r'c:\mech core\drill slip')

import numpy as np
from simulation.simulation import run_simulation


def test_closed_loop_integration():
    """Test complete closed-loop simulation runs successfully."""
    
    print("\n" + "=" * 60)
    print("TEST: Closed-Loop Integration")
    print("=" * 60)
    
    # Run a short simulation
    print("Running 1-second closed-loop simulation...")
    result = run_simulation(
        rpm_setpoint=100.0,
        wob=100.0,
        t_end=1.0,
        dt_log=0.01,
        method="RK45",
        rtol=1e-7,
        atol=1e-9,
        Kp=50.0,
        Ki=5.0,
        T_motor_max=200.0,
    )
    
    # Check success
    assert result.success, f"Solver failed: {result.solver_result.message}"
    print(f"✓ Solver succeeded")
    
    # Check output arrays
    assert len(result.t) > 2, "Not enough time points"
    assert len(result.omega_top) == len(result.t), "State dimension mismatch"
    assert len(result.omega_bit) == len(result.t), "State dimension mismatch"
    assert len(result.T_motor) == len(result.t), "Torque dimension mismatch"
    assert len(result.T_friction) == len(result.t), "Friction dimension mismatch"
    print(f"✓ Output dimensions correct: {len(result.t)} time points")
    
    # Check for NaN/Inf
    assert np.all(np.isfinite(result.omega_top)), "omega_top contains NaN/Inf"
    assert np.all(np.isfinite(result.omega_bit)), "omega_bit contains NaN/Inf"
    assert np.all(np.isfinite(result.T_motor)), "T_motor contains NaN/Inf"
    assert np.all(np.isfinite(result.T_friction)), "T_friction contains NaN/Inf"
    print(f"✓ All outputs are finite")
    
    # Check controller bounds
    assert np.all(np.abs(result.T_motor) <= 200.0 * 1.01), "Motor torque exceeds bounds"
    print(f"✓ Motor torque within bounds")
    
    print(f"✓ Test passed")
    print(f"  RPM setpoint: {result.rpm_setpoint}")
    print(f"  WOB: {result.wob}")
    print(f"  Runtime: {result.solver_result.runtime:.3f} s")
    print(f"  Function evals: {result.solver_result.nfev}")
    print(f"  Steps: {result.solver_result.nsteps}")
    
    print("=" * 60)


if __name__ == "__main__":
    test_closed_loop_integration()
    print("\n[PASS] Integration test passed\n")
