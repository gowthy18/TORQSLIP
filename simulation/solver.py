"""
Time-stepping solver for drill-string torsional dynamics.

Uses scipy.integrate.solve_ivp with configurable method (RK45, BDF, Radau).
Provides diagnostic tracking: function evaluations, step count, timestep 
statistics, solver convergence, and runtime.

Note: The velocity-weakening friction model can force very small timesteps
near ω=0, especially during stick-slip transitions. Excessive step-size
reduction is logged as a warning; near-failure (retcode != 0) is an error.
"""

import numpy as np
from scipy.integrate import solve_ivp
import time
from dataclasses import dataclass
from typing import Callable, Tuple, List, Dict, Any


@dataclass
class SolverResult:
    """Container for solver output and diagnostics."""
    
    # Solution
    t: np.ndarray
    """Time vector [s]."""
    
    y: np.ndarray
    """State trajectory. Shape: (4, len(t)). Rows: [theta_top, omega_top, theta_bit, omega_bit]."""
    
    # Solver diagnostics
    success: bool
    """True if integration completed; False if failed or reached singular point."""
    
    message: str
    """Solver status message from scipy."""
    
    method: str
    """Integration method used (RK45, BDF, Radau)."""
    
    nfev: int
    """Number of function evaluations."""
    
    nsteps: int
    """Number of integration steps taken."""
    
    min_timestep: float
    """Minimum timestep used [s]."""
    
    max_timestep: float
    """Maximum timestep used [s]."""
    
    runtime: float
    """Wall-clock time to integrate [s]."""
    
    retcode: int
    """Solver return code (0=success, -1=stiff/failure warning)."""
    
    excessive_step_reduction: bool
    """True if solver had to reduce step size excessively (poor conditioning)."""
    
    rejection_reason: str
    """Human-readable reason if success=False."""


def solve_torsional_model(
    derivative_func: Callable,
    initial_state: List[float],
    t_span: Tuple[float, float],
    t_eval: np.ndarray = None,
    method: str = "RK45",
    rtol: float = 1e-8,
    atol: float = 1e-10,
    max_step: float = 0.01,
    params: Any = None,
) -> SolverResult:
    """
    Integrate the drill-string torsional model using scipy.integrate.solve_ivp.
    
    Parameters
    ----------
    derivative_func : callable
        Signature: dx/dt = derivative_func(t, x, params).
        Must return a list/array of 4 derivatives: [dθ_top/dt, dω_top/dt, dθ_bit/dt, dω_bit/dt].
    
    initial_state : list or array
        Initial state [θ_top(0), ω_top(0), θ_bit(0), ω_bit(0)].
    
    t_span : (t0, t_end)
        Integration interval [s].
    
    t_eval : array-like, optional
        Times at which to store solution. If None, scipy chooses adaptively.
    
    method : str
        Integration method. Options: "RK45" (adaptive Runge-Kutta), 
        "BDF" (implicit Backwards Differentiation), "Radau" (implicit Radau).
    
    rtol : float
        Relative tolerance (default 1e-8).
    
    atol : float
        Absolute tolerance (default 1e-10).
    
    max_step : float
        Maximum step size [s]. Prevent over-shooting fast transients.
        Note: solver may use smaller steps automatically (e.g., near stiffness).
    
    params : optional
        Parameters passed to derivative_func.
    
    Returns
    -------
    SolverResult
        Diagnostics and solution trajectory.
    
    Raises
    ------
    ValueError
        If initial_state is invalid (NaN, Inf, wrong size).
    RuntimeError
        If solver completely fails (e.g., stiffness, singular point).
    """
    
    # Input validation
    if len(initial_state) != 4:
        raise ValueError(f"initial_state must have 4 elements, got {len(initial_state)}")
    
    for i, val in enumerate(initial_state):
        if not (-1e10 < val < 1e10):
            raise ValueError(f"initial_state[{i}] = {val} is invalid (NaN or Inf)")
    
    if method not in ["RK45", "BDF", "Radau"]:
        raise ValueError(f"method '{method}' not supported; choose RK45, BDF, or Radau")
    
    if max_step <= 0:
        raise ValueError(f"max_step must be > 0, got {max_step}")
    
    t0, t_end = t_span
    if t0 >= t_end:
        raise ValueError(f"t_span=[{t0}, {t_end}] is invalid; t_end must be > t0")
    
    # Wrapper around derivative function to capture params
    def rhs(t, y):
        return derivative_func(t, y, params)
    
    # Track diagnostics
    start_time = time.time()
    
    # Call solve_ivp with dense output
    try:
        sol = solve_ivp(
            rhs,
            t_span,
            initial_state,
            method=method,
            t_eval=t_eval,
            dense_output=True,
            rtol=rtol,
            atol=atol,
            max_step=max_step,
        )
    except Exception as e:
        raise RuntimeError(f"Solver failed: {e}")
    
    runtime = time.time() - start_time
    
    # Extract diagnostics from sol
    t_solution = sol.t
    y_solution = sol.y
    
    # Compute timestep statistics
    if len(t_solution) > 1:
        dt = np.diff(t_solution)
        min_timestep = float(np.min(dt))
        max_timestep = float(np.max(dt))
    else:
        min_timestep = t_end - t0
        max_timestep = t_end - t0
    
    # Detect excessive step reduction
    # If min_timestep is much smaller than max_timestep, solver struggled
    excessive_reduction = (min_timestep < 0.01 * max_timestep) if max_timestep > 0 else False
    
    # Determine success and reason
    success = sol.status == 0
    rejection_reason = ""
    
    if not success:
        if sol.status == 1:
            rejection_reason = "Max iterations reached (stiff problem or poor conditioning)"
        elif sol.status == -1:
            rejection_reason = "Integration step failed"
        else:
            rejection_reason = f"Unknown status code {sol.status}"
    
    # Construct result
    result = SolverResult(
        t=t_solution,
        y=y_solution,
        success=success,
        message=sol.status_message if hasattr(sol, "status_message") else "",
        method=method,
        nfev=sol.nfev,
        nsteps=len(t_solution) - 1,
        min_timestep=min_timestep,
        max_timestep=max_timestep,
        runtime=runtime,
        retcode=sol.status,
        excessive_step_reduction=excessive_reduction,
        rejection_reason=rejection_reason,
    )
    
    if excessive_reduction:
        print(f"[WARNING] Solver {method} exhibited excessive step-size reduction")
        print(f"         min_timestep={min_timestep:.2e}, max_timestep={max_timestep:.2e}")
        print(f"         This may indicate stiffness or velocity-weakening effects near ω≈0")
    
    return result


def compare_methods(
    derivative_func: Callable,
    initial_state: List[float],
    t_span: Tuple[float, float],
    t_eval: np.ndarray,
    methods: List[str] = ["RK45", "BDF", "Radau"],
    params: Any = None,
    rtol: float = 1e-8,
    atol: float = 1e-10,
    max_step: float = 0.01,
) -> Dict[str, SolverResult]:
    """
    Run the same simulation with multiple solver methods for comparison.
    
    Parameters
    ----------
    All as in solve_torsional_model.
    
    methods : list of str
        Methods to compare. Default: ["RK45", "BDF", "Radau"].
    
    Returns
    -------
    dict
        Dictionary mapping method name -> SolverResult.
    """
    results = {}
    for method in methods:
        try:
            result = solve_torsional_model(
                derivative_func,
                initial_state,
                t_span,
                t_eval=t_eval,
                method=method,
                rtol=rtol,
                atol=atol,
                max_step=max_step,
                params=params,
            )
            results[method] = result
            print(f"[{method}] success={result.success}, nfev={result.nfev}, nsteps={result.nsteps}")
        except Exception as e:
            print(f"[{method}] FAILED: {e}")
    
    return results
