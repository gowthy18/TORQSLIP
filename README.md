# Drill-String Torsional Dynamics Simulator

A nonlinear simulator for studying stick-slip vibrations in drill strings, with comprehensive sensitivity analysis and validation framework.



---

## Quick Start

```bash
# Install dependencies
pip install -r requirements.txt

# Verify physics
python run.py baseline

# Run single simulation
python run.py sim --rpm 100 --wob 100 --time 10

# Generate debug grid (5×5) and stability maps
python run.py grid --type debug

# Generate comprehensive HTML report
python generate_report.py
```

The report opens in any web browser with all visualizations embedded.

---

## Project Overview

This simulator models a drill string as a lumped torsional system with:

- **2-DOF baseline** (top-drive + bit/BHA) with generalized N-DOF extension
- **PI speed controller** with anti-windup saturation
- **Velocity-weakening friction** model (phenomenological engineering approximation)
- **Numerical verification** (< 0.1% solver error, all unit tests passing)
- **Modal analysis** (eigenvalue-based natural frequencies)
- **Comprehensive sensitivity analysis** (parameter influence ranking)
- **Validation framework** (VERIFICATION ✓ vs. VALIDATION ⚠, kept clearly separate)

---

## The Real Problem

**Stick-slip vibration** is one of the most persistent and costly problems in rotary drilling. It happens when the drill bit, deep at the bottom of the well, periodically sticks against the rock (torque builds up in the drill string like a wound-up spring) and then slips free suddenly, spinning at several times the intended surface RPM before sticking again.

This matters because stick-slip:

- **Destroys equipment** — repeated torque spikes are a leading cause of drill-string fatigue failures and BHA (bottom-hole assembly) component damage, including catastrophic "twist-off" (the string parting downhole).
- **Wrecks the bit** — transient overspeed events accelerate cutter wear and can chip or shatter PDC cutters.
- **Wastes rig time and cost** — every twist-off or bit trip to replace damaged equipment can cost a rig hundreds of thousands of dollars in non-productive time.
- **Is hard to see from the surface** — the top drive can appear to be rotating smoothly and steadily even while the bit, thousands of feet below, is intermittently sticking and slipping. The string itself acts like a long torsional spring, masking what's happening at the bit from surface instrumentation.

The physical reason this happens is a **velocity-weakening friction law** at the bit-rock interface: static (stuck) friction is higher than kinetic (sliding) friction. This creates negative damping at low relative velocity, which pumps energy into the torsional mode of the drill string instead of dissipating it — the classic ingredient for a self-excited limit-cycle oscillation, not just a driven resonance.

**The engineering question this simulator exists to answer:** for a given string design, drilling parameters (RPM, WOB), and rock/friction behavior, will the system settle into stable rotation, mild oscillation, or full stick-slip — and which parameters push it from one regime to another?

---

## Our Method

We treat the drill string as a **lumped torsional multi-body system** rather than modeling the full continuous string (a distributed-parameter/PDE approach). This is a standard simplification in drilling dynamics research (see Jansen 1995, Richard et al. 2007) because:

- It captures the dominant torsional mode(s) responsible for stick-slip with far less computational and modeling overhead than a full finite-element string model.
- It cleanly separates **inertia** (top-drive vs. BHA/bit), **compliance** (drill-pipe torsional stiffness and damping), and **excitation/dissipation** (motor torque and bit-rock friction) into distinct, physically interpretable parameters.
- It generalizes naturally from a minimal 2-DOF model to an N-DOF chain, letting us check whether conclusions drawn from the simple model survive when more of the string's structure is resolved (see Modal Convergence below).

Concretely, the method is:

1. **Model** the string as 2 (or N) rotational inertias connected by torsional spring-damper elements, driven by a controlled motor at the top and resisted by nonlinear bit-rock friction at the bottom.
2. **Close the loop** with a PI speed controller (as used at surface to hold a target RPM), including anti-windup so the controller doesn't misbehave during saturation — a real behavior of real rig controllers.
3. **Integrate** the resulting nonlinear ODEs numerically (RK45/BDF/Radau), cross-checking solvers against each other and against an analytical solution for the reduced linear case, so we can trust the numbers before trusting the physics.
4. **Classify the outcome** of each simulation (STABLE / OSCILLATORY / STICK_SLIP / TRANSIENT) using steady-state detection and multi-metric severity scoring, rather than a single hand-tuned threshold.
5. **Sweep parameters** (RPM × WOB grids, one-at-a-time sensitivity on `k_t`, `I_bit`, `μ_static`) to map out *where* the stability boundary sits and *what moves it* — which is the actionable engineering output: not "is this one case stable" but "how far are we from the edge, and what's the cheapest lever to move it."
6. **Separate verification from validation** throughout, so a plausible-looking result is never mistaken for a physically confirmed one.

---

## Theory

### Equations of Motion

For the 2-DOF case, the system obeys:

```
I_top · ω̈_top + c_t(ω_top − ω_bit) + k_t(θ_top − θ_bit) = T_motor
I_bit · ω̈_bit − c_t(ω_top − ω_bit) − k_t(θ_top − θ_bit) = −T_friction(ω_bit)
```

This generalizes to N-DOF as a banded tridiagonal system:

```
[M]{θ̈} + [C]{θ̇} + [K]{θ} = {T}
```

where `[M]`, `[C]`, `[K]` are built programmatically from per-element inertia, damping, and stiffness — the same structure used in standard multi-body torsional vibration analysis (e.g., for drivetrains, turbines, and drill strings alike).

### Why Stick-Slip Is a Limit Cycle, Not a Resonance

A linear resonance requires an external periodic forcing near a natural frequency. Stick-slip needs no such forcing — it's **self-excited**. The mechanism is:

1. Near zero relative bit velocity, friction is at its static maximum → bit torque builds, string winds up like a spring.
2. Stored torsional energy exceeds static friction's holding torque → bit breaks loose and accelerates rapidly.
3. As bit velocity rises, friction *drops* (velocity-weakening) → even less resistance, so the bit overshoots well past the target RPM.
4. The unwound string and motor controller pull the bit back down → velocity falls, friction rises again → bit re-sticks.
5. Repeat.

This is why the friction model's **shape**, not just its magnitude, is the crux of the whole problem — a friction law that is flat (no velocity-weakening) cannot produce stick-slip in this model at all, which is itself a useful sanity check we use to confirm the implementation is behaving correctly.

### Modal Analysis

For the undamped, unforced system, natural frequencies come from the generalized eigenvalue problem:

```
det([K] − ω²[M]) = 0
```

One eigenvalue is always ≈0 (rigid-body rotation mode — the string as a whole can spin freely) and is excluded from the reported torsional modes. As N increases (finer discretization of the string), the lowest torsional mode should converge to a stable value — this convergence is what `modal_convergence.png` (above) demonstrates, and is a form of mesh-independence check borrowed from standard FE practice.

### Stability Classification

Rather than reducing a whole time history to one number, each simulation is scored on multiple metrics (velocity variance, fraction of time near-zero relative velocity i.e. "sticking," and dominant frequency content via FFT) and then bucketed:

| Class | Meaning |
|---|---|
| `STABLE` | Bit velocity settles near setpoint, low variance |
| `OSCILLATORY` | Persistent bounded oscillation, but no sticking |
| `STICK_SLIP` | Recurrent near-zero-velocity sticking + high-velocity slip events |
| `TRANSIENT` | Simulation window too short to classify confidently |

The thresholds separating these are documented **engineering conventions**, not derived from first principles — this is stated plainly rather than dressed up as a hard physical law, because that's exactly the kind of detail that matters if someone downstream tries to rely on the classification.

### Sensitivity Theory

One-at-a-time (OAT) sensitivity varies a single parameter (`k_t`, `I_bit`, or `μ_static`) across ±25%/±50% of nominal while holding all others fixed, then measures the resulting shift in a chosen response metric (severity score or stability boundary location). This is a standard, interpretable first step in sensitivity analysis — it does **not** capture parameter interactions (a full Sobol or variance-based analysis would), which is why it's described here as a ranking of *individual* influence, not a complete sensitivity characterization.

---

## Installation

### Requirements
- Python 3.8+
- Dependencies listed in `requirements.txt`

### Setup

```bash
cd c:\mech core\drill slip

pip install -r requirements.txt

# Run tests to verify installation
python tests/test_model_2dof.py
python tests/test_solver.py
```

---

## Usage

### Command-Line Interface

```bash
python run.py <command> [options]
```

| Command | Purpose | Example |
|---|---|---|
| `baseline` | Physics verification | `python run.py baseline` |
| `sim` | Single simulation | `python run.py sim --rpm 100 --wob 80 --time 20` |
| `modal` | Natural frequencies | `python run.py modal --dof 10` |
| `convergence` | Modal convergence study | `python run.py convergence` |
| `grid` | Grid sweep (RPM × WOB) | `python run.py grid --type debug` |

#### Simulation Options

```bash
python run.py sim \
  --rpm 100              # Motor setpoint [RPM] (default: 100)
  --wob 80               # Weight on bit [kN] (default: 100)
  --time 15              # Simulation duration [s] (default: 10)
  --dof 2                # Number of DOF (default: 2)
  --solver RK45          # Solver method: RK45, BDF, Radau (default: RK45)
  --output results/plots # Output directory for plots
```

#### Grid Sweep Options

```bash
python run.py grid \
  --type debug           # Grid size: debug (5×5) or production (17×29)
  --workers 4             # Parallel workers (default: 1)
```

### Report Generation

```bash
python generate_report.py
```

Generates `results/report.html` (standalone, all images embedded, works offline).

---

## Project Structure

```
c:\mech core\drill slip\
├── physics/
│   ├── parameters.py           # Parameter definitions
│   ├── friction_model.py       # Velocity-weakening friction
│   ├── model_2dof.py           # 2-DOF torsional model
│   └── model_ndof.py           # Generalized N-DOF model
├── simulation/
│   ├── solver.py               # Numerical integrator (scipy.integrate)
│   ├── controller.py           # PI speed controller
│   └── simulation.py           # Closed-loop simulation API
├── analysis/
│   ├── modal.py                # Eigenvalue analysis
│   ├── steady_state.py         # Steady-state detection
│   ├── severity.py             # Severity metrics
│   ├── stability.py            # Classification logic
│   ├── sensitivity.py          # Parameter sensitivity
│   └── plot_stability_maps.py  # Visualization
├── experiments/
│   ├── baseline.py             # 5-case baseline
│   ├── modal_convergence.py    # N=2-20 convergence
│   ├── run_grid.py             # Grid sweep (parallel, resumable)
│   ├── sensitivity.py          # Sensitivity study
│   └── stability_boundary.py   # Boundary shift analysis
├── tests/
│   ├── test_model_2dof.py      # 11 unit tests
│   ├── test_solver.py          # Numerical verification
│   ├── test_integration_simulation.py
│   └── test_ndof_2dof_consistency.py
├── docs/
│   ├── physics.md              # Model equations & assumptions
│   ├── validation.md           # V&V framework
│   ├── stability_results.md    # Physical interpretation
│   └── references.bib          # Literature references (BibTeX)
├── results/
│   ├── tables/                 # CSV data files
│   └── plots/                  # PNG visualizations (see below)
├── run.py                      # Unified CLI entry point
├── generate_report.py          # HTML report generator
├── requirements.txt            # Python dependencies
├── README.md                   # This file
├── INDEX.md                    # Navigation & API reference
├── PROJECT_STATUS.md           # Architecture summary
└── PROMPT*.md                  # Execution summaries (phases 1-5)
```

---

## Physics Model

### System

**2-DOF Lumped Model:**

```
Top-drive (I_top) ←→ [k_t, c_t] ←→ Bit/BHA (I_bit)
    ↓ T_motor                          ↓ T_friction
```

**Governing Equations:**

```
I_top * ω̈_top + c_t(ω_top−ω_bit) + k_t(θ_top−θ_bit) = T_motor
I_bit * ω̈_bit − c_t(ω_top−ω_bit) − k_t(θ_top−θ_bit) = −T_friction(ω_bit)
```

### Friction Model (Velocity-Weakening)

```
T_friction(ω) = −sign(ω) · (WOB · r_bit) ·
                 [μ_kinetic + (μ_static − μ_kinetic) · exp(−|ω|/ω_scale)]
```

- Static friction at zero velocity
- Kinetic friction at high velocity
- Exponential transition (smooth, no singularities)
- Antisymmetric (correct sign for forward/reverse rotation)
- Numerically well-behaved (no NaN/Inf for valid inputs)

### Controller

**PI Speed Regulator with Anti-Windup:**

```
e = ω_setpoint − ω_top
T_motor = Kp·e + Ki·∫e dt  (saturated to [−T_max, +T_max])

Anti-windup: if T_motor hits limit, halt ∫e dt accumulation
```

---

## Key Features

### 1. Modal Analysis

Eigenvalue-based natural frequency computation, generalized to N-DOF (N = 2–20+), with rigid-body mode detection and exclusion. Convergence is tracked as system order increases:

![Modal Convergence](results/plots/modal_convergence.png)

### 2. Stability Assessment

Sliding-window steady-state detection feeds a multi-metric severity computation (variation, sticking, frequency content), classified into STABLE / OSCILLATORY / STICK_SLIP / TRANSIENT:

![Stability Map (debug grid)](results/plots/stability_map_debug.png)
![Stick-Slip Classification Map (debug grid)](results/plots/stickslip_classification_map_debug.png)

### 3. Sensitivity Analysis

One-at-a-time parameter variation (±50%, ±25%, nominal), ranking each parameter's influence on system response:

![Sensitivity to k_t](results/plots/sensitivity_k_t.png)
![Sensitivity to I_bit](results/plots/sensitivity_I_bit.png)
![Sensitivity to μ_static](results/plots/sensitivity_mu_static.png)

The shift in the stability boundary as `k_t` varies is tracked directly:

![Stability Boundary vs k_t](results/plots/stability_boundary_k_t.png)

### 4. Numerical Verification

- Analytical solver test (< 0.1% error)
- Method comparison (RK45 / BDF / Radau agree to 4 significant figures)
- Tolerance sensitivity analysis
- Anti-windup validation

### 5. Grid Experimentation

Configurable RPM × WOB sweep, parallel execution (`multiprocessing.Pool`), resumable on restart, incremental CSV persistence.

---

## Validation Framework

### ✓ VERIFICATION (Implementation Correctness)

| Component | Test | Result |
|---|---|---|
| Solver | Analytical solution error | < 0.1% |
| PI Controller | Anti-windup, saturation | ✓ |
| Modal Analysis | Eigenvalue, orthogonality | ✓ |
| Steady-State Detector | No false positives | ✓ |
| Severity Metrics | FFT, statistics | ✓ |

This confirms the code correctly solves the equations as written.

### ⚠ VALIDATION (Physical Fidelity)

**Qualitative alignment observed:**
- Friction-driven velocity variation
- WOB influence on severity
- Stiffness-frequency coupling
- Parameter sensitivity ranking consistent with expected physics

**Quantitative status:**
- Not field-calibrated
- No real drilling data used
- Aligns conceptually with published literature, not fitted to it

This confirms the model *behaves* like a torsional drill-string system — it does not confirm it *matches* any specific real well. Treat results as qualitative/comparative until calibrated.

---

## Known Limitations

Being explicit about scope here is intentional — it defines what this tool is safe to use for.

### Model Scope
- Torsional-only (no axial/lateral coupling)
- Lumped friction (no distributed resistance along the string)
- Simplified bit-rock interaction (phenomenological, not explicit contact mechanics)
- No formation-specific coupling
- Constant WOB (no reactive control loop)
- No hydraulics (surface-drive rig assumed)

### Parameters
- All illustrative or estimated — not field-verified
- Friction velocity scale (`ω_scale`) is a calibration choice, not measured
- PI gains are engineering assumptions, not tuned to a real rig

### Simulation
- Short runs (5–10 s) may be classified as TRANSIENT rather than converged
- Classification thresholds are engineering conventions, not derived limits
- No bifurcation analysis performed

### Explicitly Not Supported
- Bit-life or remaining-useful-life prediction
- Rock-specific drilling mechanics
- Steerable/directional drilling
- High-speed drilling (> 300 RPM)

---

## Output Files

### Data (CSV)
- `grid_results_*.csv` — Grid sweep results
- `sensitivity_*.csv` — Parameter sensitivity
- `stability_boundary_*.csv` — Boundary study
- `modal_frequencies_*.csv` — Natural frequencies

### Visualizations (PNG)
- `stability_map_*.png` — Severity heatmaps
- `stickslip_classification_map_*.png` — Categorical maps
- `sensitivity_*.png` — Parameter effects
- `stability_boundary_*.png` — Boundary shifts
- `modal_convergence.png` — Frequency convergence

### Report (HTML)
- `report.html` — Standalone report (embedded images, no external files, works offline)

---

## Examples

### Example 1: Single Simulation
```bash
python run.py sim --rpm 100 --wob 150 --time 20 --solver BDF
```
Output: Console metrics + `results/plots/simulation_rpm100_wob150.png`

### Example 2: Sensitivity Analysis
```bash
python experiments/sensitivity.py
```
Output: `results/tables/sensitivity_*.csv` + `results/plots/sensitivity_*.png`

### Example 3: Complete Pipeline
```bash
python run.py baseline
python run.py modal --dof 10
python run.py grid --type debug
python experiments/sensitivity.py
python generate_report.py
```
Output: `results/report.html` with all results

---

## Reproducibility

**Environment capture** (included in the report):
- Python, NumPy, SciPy, Matplotlib versions
- Parameter configuration
- Solver settings
- Timestamp

**Data persistence:** all results reproducible from `requirements.txt` (fixed versions), `results/tables/` (CSV data), and deterministic scripts.

---

## Recommended Use

### Research
- Parameter sensitivity studies
- Comparing design alternatives
- Developing control strategies
- Educational demonstrations

### Operations (requires additional work first)
- Calibrate parameters against field drilling data
- Perform bifurcation analysis
- Validate predictions on test wells
- Integrate real-time telemetry

### Possible Future Development
1. Add N-DOF to the main grid experiment
2. Implement a continuation/bifurcation solver
3. Integrate formation-dependent friction
4. Add coupled axial/lateral dynamics
5. Real-time field diagnostics

---

## References

See `docs/references.bib` for full citations:

- Brett (1992) — Genesis of Torsional Drillstring Vibrations
- Richard et al. (2007) — Simplified Model of Drilling Dynamics
- Jansen (1995) — Nonlinear Rotor Dynamics

---


Suitable for exploration, comparison, and education. Not suitable for operational drilling decisions without field calibration and independent review. No warranty of accuracy is given or implied.

---

**Last Updated:** August 15, 2026
