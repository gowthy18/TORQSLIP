"""Quick test of solver to debug."""

import sys
sys.path.insert(0, r'c:\mech core\drill slip')

import numpy as np
from simulation.solver import solve_torsional_model

print("[TEST] Quick solver test")

# Simple linear system: x'' + x = 0
def simple_ode(t, state, params):
    x, v = state[0], state[1]
    return [v, -x]

print("Solving simple linear oscillator...")
result = solve_torsional_model(
    simple_ode,
    [1.0, 0.0],
    (0.0, 5.0),
    t_eval=np.linspace(0, 5.0, 51),
    method="RK45",
    rtol=1e-6,
    atol=1e-8,
    max_step=0.1,
)

print(f"Success: {result.success}")
print(f"nfev: {result.nfev}")
print(f"nsteps: {result.nsteps}")
print(f"First solution point: x={result.y[0, 0]:.6f}, v={result.y[1, 0]:.6f}")
print(f"Last solution point: x={result.y[0, -1]:.6f}, v={result.y[1, -1]:.6f}")

print("[PASS] Quick test passed")
