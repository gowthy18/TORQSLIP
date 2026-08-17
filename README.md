# Drill-String Torsional Dynamics Simulator

A research-grade nonlinear simulator for studying stick-slip vibrations in drill strings, with comprehensive sensitivity analysis and validation framework.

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
- **Numerical verification** (< 0.1% solver error, all tests passing)
- **Modal analysis** (eigenvalue-based natural frequencies)
- **Comprehensive sensitivity analysis** (parameter influence ranking)
- **Validation framework** (VERIFICATION ✓ vs. VALIDATION ⚠)

**Status:** Production-ready for research; field calibration required for operational use.

---

## Installation

### Requirements

- Python 3.8+
- Dependencies listed in `requirements.txt`

### Setup

```bash
# Clone or download repository
cd c:\mech core\drill slip

# Install dependencies
pip install -r requirements.txt

# Run tests to verify installation
python tests/test_model_2dof.py
python tests/test_solver.py
```

---

## Usage

### Command-Line Interface

All operations via unified CLI:

```bash
python run.py <command> [options]
```

#### Commands

| Command | Purpose | Example |
|---------|---------|---------|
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
  --workers 4            # Parallel workers (default: 1)
```

### Report Generation

```bash
python generate_report.py
```

Generates `results/report.html` (standalone, all images embedded).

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
│   ├── test_model_2dof.py      # 11 unit tests ✓
│   ├── test_solver.py          # Numerical verification
│   ├── test_integration_simulation.py
│   └── test_ndof_2dof_consistency.py
├── docs/
│   ├── physics.md              # Model equations & assumptions
│   ├── validation.md           # V&V framework (VERIFICATION ✓ / VALIDATION ⚠)
│   ├── stability_results.md    # Physical interpretation
│   └── references.bib          # Literature references (BibTeX)
├── results/
│   ├── tables/                 # CSV data files
│   └── plots/                  # PNG visualizations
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

**Properties:**
- Static friction at zero velocity (π/2 phase lag)
- Kinetic friction at high velocity (continuous slip)
- Exponential transition (smooth, no singularities)
- Antisymmetric (correct sign for forward/reverse rotation)
- Numerically well-behaved (no NaN/Inf for valid inputs)

### Controller

**PI Speed Regulator with Anti-Windup:**

```
e = ω_setpoint − ω_top
T_motor = Kp·e + Ki·∫e dt  (saturated to [−T_max, +T_max])

Anti-windup: If T_motor hits limit, halt ∫e dt accumulation
```

---

## Key Features

### 1. Modal Analysis
- Eigenvalue-based natural frequency computation
- Generalized N-DOF support (N=2-20+)
- Rigid-body mode detection and exclusion
- Convergence study showing frequency trends

### 2. Stability Assessment
- Sliding-window steady-state detection
- Multi-metric severity computation (variation, sticking, frequency)
- Classification: STABLE, OSCILLATORY, STICK_SLIP, TRANSIENT
- Continuous severity heatmaps + categorical maps

### 3. Sensitivity Analysis
- One-at-a-time parameter variation (±50%, ±25%, nominal)
- Parameter ranking by influence
- Stability boundary shift visualization
- Modal-frequency coupling analysis

### 4. Numerical Verification
- Analytical solver test (< 0.1% error)
- Method comparison (RK45/BDF/Radau agreement)
- Tolerance sensitivity analysis
- Anti-windup validation

### 5. Grid Experimentation
- Configurable RPM × WOB sweep
- Parallel execution (multiprocessing.Pool)
- Resumable on restart
- Incremental CSV persistence

---

## Validation Framework

### ✓ VERIFICATION (Implementation Correctness)

All numerical implementations are **correct**:

| Component | Test | Result |
|-----------|------|--------|
| Solver | Analytical solution error | < 0.1% ✓ |
| PI Controller | Anti-windup, saturation | ✓ |
| Modal Analysis | Eigenvalue, orthogonality | ✓ |
| Steady-State Detector | No false positives | ✓ |
| Severity Metrics | FFT, statistics | ✓ |

### ⚠ VALIDATION (Physical Fidelity)

**Qualitative Alignment:**
- Friction-driven velocity variation ✓
- WOB influence on severity ✓
- Stiffness-frequency coupling ✓
- Parameter sensitivity ranking ✓

**Quantitative Status:**
- NOT field-calibrated ✗
- NO real drilling data ✗
- Aligns conceptually with literature ✓
- **Suitable for research; requires field calibration for operations**

---

## Known Limitations

### Model Scope
- **Torsional-only** (no axial/lateral)
- **Lumped friction** (no distributed resistance)
- **Simplified bit-rock** (phenomenological, not explicit mechanics)
- **No formation coupling** (generic friction)
- **Constant WOB** (no reactive control)
- **No hydraulics** (surface-drive rig)

### Parameters
- All illustrative or estimated (NOT field-verified)
- Friction velocity scale (ω_scale) is calibration choice
- PI gains are engineering assumptions

### Simulation
- Transient classification in short runs (5–10 s)
- Classification thresholds are engineering conventions
- No bifurcation analysis

### NOT Supported
- Bit-life or RUL prediction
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
- `report.html` — Standalone report (embedded images, no external files)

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

### Environment Capture
Report includes:
- Python, NumPy, SciPy, Matplotlib versions
- Parameter configuration
- Solver settings
- Timestamp

### Data Persistence
All results reproducible from:
- `requirements.txt` (fixed versions)
- `results/tables/` (CSV data)
- Scripts (deterministic)

---

## Recommendations

### For Research
1. ✓ Explore parameter sensitivity
2. ✓ Compare design alternatives
3. ✓ Develop control strategies
4. ✓ Educational demonstrations

### For Operations
1. Calibrate against field data
2. Perform bifurcation analysis
3. Validate on test wells
4. Integrate live telemetry

### Future Development
1. Add N-DOF to main grid
2. Implement continuation solver
3. Integrate formation-dependent friction
4. Add coupled dynamics
5. Real-time field diagnostics

---

## References

See `docs/references.bib` for complete citations:

- Brett (1992) — Genesis of Torsional Drillstring Vibrations
- Richard et al. (2007) — Simplified Model of Drilling Dynamics
- Jansen (1995) — Nonlinear Rotor Dynamics

---

## Disclaimer

**Status:** Research prototype (VERIFICATION ✓ / VALIDATION ⚠)

Suitable for exploration. NOT suitable for operations without field calibration. No warranty for accuracy. Requires professional review before production use.

---

**Last Updated:** August 15, 2026  
**Project Status:** ✓ PROMPTS 1-4 complete; PROMPT 5 in progress
