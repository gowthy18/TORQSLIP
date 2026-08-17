# Drill-String Stick-Slip — Final Kiro Build Prompts (v2)

Run **one prompt per session, strictly in order**. Inspect Kiro's actual output
(files, test results, plots) before moving to the next prompt — do not chain
them blindly. If Kiro ever says it tuned a parameter to *produce* stick-slip,
or cites a paper it hasn't actually verified, stop and correct it before continuing.

---

## PROMPT 1 — Physics Core

```text
You are building a serious mechanical-engineering research project: a
nonlinear drill-string torsional dynamics simulator for studying stick-slip
vibration.

START BUILDING NOW. Do not give me a plan first — inspect the repo, create
files, implement code, run it, fix errors, then report back.

HARD RULE: Do not tune parameters to force a stick-slip result. If the
default parameters produce stable rotation, that is an acceptable and
scientifically valid outcome. Physical/numerical correctness comes before a
"good-looking" plot.

STEP 1 — PROJECT STRUCTURE
Create:
physics/{__init__.py, parameters.py, friction_model.py, model_2dof.py}
simulation/__init__.py
analysis/__init__.py
experiments/__init__.py
tests/__init__.py
docs/
results/{plots/, tables/}
run.py, requirements.txt, README.md

No UI yet.

STEP 2 — LITERATURE-BASED FRICTION MODEL
Before implementing, note the relevant literature:
- Brett, J.F., "Genesis of Torsional Drillstring Vibrations", SPE Drilling
  Engineering, 1992, SPE-21943-PA.
- Richard, T., Germay, C., Detournay, E., 2007, Journal of the Mechanics and
  Physics of Solids — bit-rock interaction and drilling dynamics.

DO NOT invent citations. DO NOT claim an equation is "the Richard model"
unless you can actually reproduce its specific functional form — you cannot
fully verify a paper's exact equations from memory with certainty. If you
cannot verify the precise published form, implement and clearly label it as:

  "phenomenological velocity-weakening engineering approximation, inspired
   by but not verified against [citation]"

Implement in physics/friction_model.py a nonlinear bit-rock torque model that:
- depends on WOB and bit angular velocity
- exhibits velocity weakening
- is antisymmetric / sign-consistent for positive and negative omega
- is numerically well-behaved (no NaN/divide-by-zero) at omega = 0
- exposes: mu_static, mu_kinetic, gamma (velocity-weakening rate), WOB, bit_radius

Document the exact equation, assumptions, units, and literature/fallback
status in docs/physics.md.

STEP 3 — 2-DOF TORSIONAL MODEL
Implement the lumped 2-DOF system (top-drive inertia I_top, bit/BHA inertia
I_bit, torsional stiffness k_t, damping c_t):

I_top*theta_top'' + c_t*(omega_top-omega_bit) + k_t*(theta_top-theta_bit) = T_motor
I_bit*theta_bit'' - c_t*(omega_top-omega_bit) - k_t*(theta_top-theta_bit) = -T_friction

Convert to a first-order state-space derivative function
derivatives(t, state, params) in physics/model_2dof.py. Use clear names and
docstrings — no unnecessary abstraction layers.

STEP 4 — PARAMETERS
Create physics/parameters.py as a dataclass with: I_top, I_bit, k_t, c_t,
rpm_setpoint, WOB, bit_radius, mu_static, mu_kinetic,
friction_velocity_scale, motor_torque_limit. For every default value: state
units, role, and whether it is literature-derived, estimated, assumed, or
illustrative — with source where applicable. Do not invent values and label
them "field values."

STEP 5 — BASIC PHYSICAL CHECKS
Create tests/test_model_2dof.py covering: zero angular velocity handling,
zero WOB handling, friction torque sign consistency, torque
transfer/conservation between inertias, correct state vector dimensions,
finite derivatives for valid inputs.

STEP 6 — DOCUMENTATION
Create docs/physics.md: physical system, assumptions, free-body
interpretation, governing equations, state-space form, friction model,
parameters, units, references, and limitations. Explicitly state this is a
reduced-order torsional model — no axial/lateral/hydraulic/formation
effects unless implemented later.

STEP 7 — BASELINE CHECK
Via run.py or experiments/baseline.py: instantiate the default model,
evaluate derivatives at a valid state, confirm no errors. Print:
[INFO] Initializing 2-DOF drill-string model
[INFO] Checking governing equations
[OK] Model initialized successfully

FINAL REQUIREMENT
Actually run the tests and fix errors — don't stop after writing code.
Report: files created, tests run/passed, exact friction formulation
implemented, which literature claims were actually verifiable vs.
labeled as approximations, and any remaining uncertain assumptions.

Do not proceed to N-DOF, stability maps, UI, or sensitivity analysis yet.
```

---

## PROMPT 2 — Numerical Simulation + Controller

```text
Continue from the existing repository. Do not redesign Prompt 1's physics.
Run the existing tests first, then build the simulation layer.

START IMPLEMENTING NOW.

STEP 1 — SOLVER
Create simulation/solver.py using scipy.integrate.solve_ivp, supporting
RK45, BDF, and Radau. Note: the velocity-weakening friction term can force
very small timesteps near omega=0 — do not assume a fixed max_step will
work for all operating points; make it configurable and log when the solver
struggles (excessive step-size reduction, near-failure). Accept: derivative
function, initial state, t_span, tolerances, max_step, method. Return
diagnostics: nfev, number of steps, success/fail, min/max timestep, runtime,
method used.

STEP 2 — TOP-DRIVE CONTROL
Implement a PI speed controller in simulation/controller.py:
  e = omega_target - omega_top
  T_motor = Kp*e + Ki*integral(e)
with torque saturation (-T_motor_max <= T_motor <= T_motor_max) and
anti-windup (halt integral accumulation in the saturating direction when
saturated). Make Kp, Ki, T_motor_max explicit configurable parameters — if
using an illustrative default like 50,000 Nm, label it clearly as assumed,
not field-verified.

STEP 3 — CLOSED-LOOP DYNAMICS
T_motor now comes from the controller, not a constant. Controller responds
to actual omega_top; target comes from rpm_setpoint (convert RPM->rad/s
consistently, no mixed units anywhere).

STEP 4 — SIMULATION API
Create simulation/simulation.py:
  run_simulation(rpm_setpoint, wob, params, t_span, max_step, method="RK45")
Return: t, theta_top, omega_top, theta_bit, omega_bit, T_motor, T_friction,
torsional_twist (= theta_top - theta_bit).

STEP 5 — STEADY-STATE DETECTION
Do not discard an arbitrary fixed transient window. Implement a
sliding-window detector over omega_bit: configurable window length, compare
mean/std across consecutive windows, flag convergence within a configurable
tolerance. Return: steady_state_reached, steady_state_start_time, reason,
diagnostics. If not reached within simulation duration, classify as
TRANSIENT — never silently label it stable or unstable.

STEP 6 — STICK-SLIP METRICS
Create analysis/severity.py computing, over the steady-state region: std(omega_bit);
normalized variation (omega_max-omega_min)/|omega_mean|; torque amplitude
(max-min of T_friction); stick fraction (fraction of samples with
|omega_bit| below a configurable small threshold); dominant oscillation
frequency via FFT (handle the DC/zero-frequency bin correctly). Return a
structured result — do not collapse this to one arbitrary number.

STEP 7 — CLASSIFICATION
Create analysis/stability.py classifying each run as STABLE, OSCILLATORY,
STICK_SLIP, or TRANSIENT, using configurable, documented thresholds — state
plainly that any threshold is an engineering classification convention, not
a physical constant. Report near-zero sticking separately from
large-amplitude oscillation.

STEP 8 — VERIFICATION TEST
Create tests/test_solver.py: validate the solver against the known
analytical solution of a linear damped torsional oscillator (compute
absolute and relative error). Test at least two solver methods. Also
verify: decreasing tolerance improves accuracy, no NaNs, controller output
stays bounded, motor torque respects saturation.

STEP 9 — BASELINE EXPERIMENT
Create experiments/baseline.py running several representative operating
points without requiring any particular one to produce stick-slip — let the
simulation show what actually happens. Generate
results/plots/baseline_response.png (omega_top, omega_bit, torsional twist,
motor torque vs. time) and a console summary per case: RPM, WOB, solver,
steady-state status, velocity variation, stick fraction, dominant
frequency, classification.

FINAL REQUIREMENT
Run all tests and the baseline experiment; fix errors. Report exactly what
was implemented and whether numerical verification passed. Do not proceed
to N-DOF yet.
```

---

## PROMPT 3 — N-DOF Model, Modal Analysis, Stability Map

```text
Continue from the existing repository (2-DOF physics and simulation layer
already exist). Build the generalized N-DOF model and the main RPM x WOB
experiment.

START IMPLEMENTING.

STEP 1 — GENERALIZED N-DOF MODEL
Create physics/model_ndof.py: a chain of torsional inertias connected by
torsional springs/dampers, with N configurable and mass/stiffness/damping
matrices (M, K, C) built programmatically — never hardcoded for a specific
N. Support N = 2, 5, 10, 20 or arbitrary valid N. Document inertia,
stiffness, and damping distribution assumptions, the top-drive
boundary/input, the bit boundary/friction torque, and how the continuous
drill string is discretized (uniform unless justified otherwise).

STEP 2 — 2-DOF CONSISTENCY CHECK
Compare N=2 generalized formulation against the original 2-DOF model via
natural frequencies and linear response — report relative differences
honestly. Do not alter the physics to force numerical agreement; explain
any discrepancy instead.

STEP 3 — MODAL ANALYSIS
Create analysis/modal.py: solve K*phi = omega^2*M*phi (undamped linearized
system) for eigenvalues, natural frequencies (rad/s and Hz), and mode
shapes. Correctly identify and exclude the rigid-body zero-frequency mode
from torsional-mode interpretation. Save results/tables/modal_frequencies.csv.

STEP 4 — MODAL CONVERGENCE
Evaluate N = 2, 4, 6, 8, 10, 15, 20; compute the first non-zero torsional
natural frequency for each; plot N vs. frequency and relative change between
successive N in results/plots/modal_convergence.png. Goal is to demonstrate
convergence, not to force agreement with the 2-DOF baseline.

STEP 5 — GRID EXPERIMENT (STAGED)
Create run_grid.py. Build the sweep in two explicit stages:
  (a) DEBUG GRID: a small grid (e.g. 5x5, RPM and WOB each spanning a modest
      configurable range) — run this FIRST, end-to-end, and confirm results
      look physically sane before scaling up.
  (b) PRODUCTION GRID: only after (a) passes sanity checks, scale to a
      configurable larger grid (illustrative default: RPM 30-200 step 10,
      WOB 20-300 kN step 10). Treat these ranges as configurable examples,
      not verified field ranges.
Note: the velocity-weakening friction term can force small timesteps near
omega=0, so estimate wall-clock time from the debug grid before committing
to the full production grid.

STEP 6 — PARALLEL + RESUMABLE EXECUTION
Use multiprocessing.Pool (CPU only, no GPU) with a --workers CLI option and
tqdm progress reporting. Persist results incrementally to
results/tables/grid_results.csv (rpm, wob, severity_factor,
velocity_variation, stick_fraction, torque_amplitude, dominant_frequency,
classification, steady_state_reached, steady_state_start, solver_success).
On restart, detect and skip already-completed cases.

STEP 7 — STABILITY MAP
Generate results/plots/stability_map.png: RPM on x-axis, WOB on y-axis,
continuous severity metric with a continuous color scale (not just a binary
red/green split). Also generate
results/plots/stickslip_classification_map.png with the categorical
classification, clearly labeling any threshold as an engineering
convention.

STEP 8 — PHYSICAL INTERPRETATION
Create docs/stability_results.md discussing where/whether stick-slip
occurs, RPM and WOB influence, transient cases, and any unexpected regions.
State the qualitative hypothesis (stick-slip more likely at low RPM / high
WOB, driven by torsional energy buildup vs. friction feedback) and compare
actual results against it honestly. If the map looks noisy, inverted, or
physically implausible: STOP and diagnose the model — do not adjust
plotting or thresholds to make it look "correct."

STEP 9 — CLI
Update run.py to support: python run.py --rpm 120 --wob 80 --dof 10
--time 30, with informative [INFO]/[OK] console output and a saved response
plot.

FINAL REQUIREMENT
Run: modal analysis, convergence study, debug grid, and production grid
only if the debug grid looks sane and wall-clock time is reasonable. Verify
CSVs and plots actually exist on disk. Do not proceed to sensitivity
analysis until the stability map has been inspected for physical sanity.
```

---

## PROMPT 4 — Sensitivity Analysis + Validation

```text
Continue from the completed simulation and RPM x WOB stability map. Goal:
determine whether the observed instability is robust to model parameters,
and whether the model reproduces qualitative behavior reported in
drilling-dynamics literature.

START IMPLEMENTING.

STEP 1 — PARAMETER SENSITIVITY
Create analysis/sensitivity.py and experiments/sensitivity.py. Investigate
at least: torsional stiffness k_t, bit/BHA inertia I_bit, and the
friction velocity-weakening parameter or static/kinetic ratio. Use
normalized variation around nominal (e.g. -50%, -25%, nominal, +25%, +50%)
unless literature suggests better ranges — and document these explicitly as
sensitivity ranges, not field-certified values.

STEP 2 — OPERATING POINT SELECTION
Select automatically from grid_results.csv (not by hand-picking a dramatic
point): one stable case, one moderate oscillatory case, and the strongest
*validly classified* stick-slip case. If no genuine stick-slip case exists
in the grid, say so explicitly and run sensitivity around the
highest-severity valid case instead.

STEP 3 — ONE-AT-A-TIME SENSITIVITY
For each parameter, vary it while holding others fixed; compute severity
factor, velocity variation, stick fraction, torque amplitude, dominant
frequency. Save results/plots/sensitivity_<parameter>.png and
results/tables/sensitivity_<parameter>.csv.

STEP 4 — STABILITY BOUNDARY SHIFT
For the most influential parameter, rerun a reduced RPM x WOB map (not
necessarily the full production grid) at low/nominal/high parameter values
and save results/plots/stability_boundary_<parameter>.png, showing how the
stable/unstable boundary moves.

STEP 5 — MODAL CONNECTION
For stiffness/inertia variation, relate the change in stick-slip behavior
to the corresponding shift in torsional natural frequency (from Prompt 3's
modal analysis). Discuss energy storage, compliance, damping, and
bit-rock feedback — but only claim causality the simulation evidence
actually supports.

STEP 6 — LITERATURE VALIDATION
Create docs/validation.md. Reference Brett (1992) and Richard, Germay &
Detournay (2007) plus other genuinely relevant literature. Do not fabricate
quantitative agreement. Compare at the level actually supported — e.g.
existence of stick-slip, qualitative RPM/WOB dependence, velocity-weakening
behavior, general oscillation characteristics. If only qualitative
comparison is honest, say so plainly rather than overstating agreement.

STEP 7 — VERIFICATION vs. VALIDATION SUMMARY
In docs/validation.md, clearly separate:
  VERIFICATION — does the numerical implementation solve the stated
    equations correctly (analytical solver test, method comparison,
    tolerance sensitivity, modal convergence, steady-state detection
    behavior, grid reproducibility)?
  VALIDATION — does the simplified physical model reproduce known
    real-world torsional stick-slip behavior (qualitatively)?
Keep these two questions distinct — do not let one substitute for the other.

STEP 8 — LIMITATIONS
Document honestly: reduced-order torsional model only; simplified bit-rock
interaction; no cutter-level mechanics, axial/lateral coupling, or
hydraulics unless implemented; uncertain field calibration; controller
assumptions; classification thresholds are engineering conventions, not
physical laws. Do NOT produce or claim any bit-life/RUL/failure prediction
capability — this model does not support that.

FINAL REQUIREMENT
Run the sensitivity experiments, generate all outputs, update
docs/validation.md. If results contradict expected physics, investigate the
implementation — do not adjust thresholds or plots to compensate. Report:
most sensitive parameters, effect on severity and natural frequency,
stability-boundary shifts, honest literature agreement, and known
limitations.
```

---

## PROMPT 5 — Final CLI, Report, Packaging

```text
Final build stage. Physics, solver, N-DOF model, modal analysis, stability
sweep, sensitivity analysis, and validation already exist. Turn the
repository into a clean, reproducible engineering tool.

START BUILDING. Do not redesign the physics.

NO Streamlit. NO React. NO Flask. NO frontend framework. NO live dashboard.
Interface is: CLI + generated plots + CSV + one standalone HTML report.

STEP 1 — FINAL CLI
Finalize run.py: python run.py --rpm 120 --wob 80 --dof 10 --time 30
--solver --output. Print concise engineering status lines
([INFO] DOF/RPM/WOB/Solver, [INFO] Integrating..., steady-state status,
severity metrics, stick fraction, torque amplitude, dominant frequency,
classification, [OK] Simulation complete). Save the run's plot to
results/plots/.

STEP 2 — GRID CLI
Finalize run_grid.py with --rpm-min/-max/-step, --wob-min/-max/-step,
--dof, --time, --workers, --solver, --output. Reproducible, resumable,
tqdm progress.

STEP 3 — STANDALONE REPORT
Create generate_report.py producing results/report.html: fully standalone
(PNGs embedded as base64, no web server required, opens by double-click in
any browser).

STEP 4 — REPORT CONTENTS
Include, in order: title ("Nonlinear Drill-String Torsional Dynamics and
Stick-Slip Stability"); executive summary; physical model; governing
equations; bit-rock interaction model; numerical solver; solver
verification; 2-DOF baseline results; N-DOF modal analysis; RPM x WOB
stability map; stick-slip classification map; sensitivity analysis;
literature validation; engineering interpretation; limitations;
conclusions; reproducibility instructions.

STEP 5 — STABILITY MAP SECTION
Include the full map, the categorical map, and (only if a genuine
high-severity region exists) a zoomed view — do not fabricate one if it
doesn't exist. Include a "Top 5 highest severity valid cases" table and a
"Top 5 lowest severity valid cases" table (RPM, WOB, severity,
stick_fraction, torque_amplitude, dominant_frequency, classification),
excluding transient/invalid cases unless explicitly labeled as such.

STEP 6 — MODAL SECTION
Include the convergence plot and a table of DOF vs. first (and second, if
available) non-zero natural frequency and relative convergence, with the
rigid-body zero mode explained.

STEP 7 — SENSITIVITY SECTION
Include all sensitivity plots and a compact table: parameter, nominal, low,
high, severity change, natural-frequency change, with physical
interpretation.

STEP 8 — VALIDATION SECTION
Clearly separate numerical verification from physical/literature
validation, as established in Prompt 4. Every literature claim gets an
actual reference. Create docs/references.bib with properly formatted
entries.

STEP 9 — REPORT METADATA
Auto-include: run date/time, git commit hash if available, Python/SciPy/
NumPy versions, model DOF, grid size, solver + tolerances, parameter
configuration — for reproducibility.

STEP 10 — README
Create/update README.md: project overview, physics summary, architecture,
installation, usage examples (single run, grid sweep, report generation),
output structure, assumptions, validation summary, limitations.

STEP 11 — REQUIREMENTS
requirements.txt with only actually-used packages (likely numpy, scipy,
pandas, matplotlib, tqdm — nothing speculative).

STEP 12 — END-TO-END TEST
Run, in sequence: unit tests, one 2-DOF simulation, one N-DOF simulation,
modal analysis, a small grid, sensitivity analysis, report generation. Fix
every error. No TODO placeholders left in the code.

FINAL QUALITY CHECKLIST (verify before declaring done)
No fake citations. No unexplained physical constants. No fabricated
bit-life/RUL prediction. No forced stick-slip behavior. No hidden numerical
failures. No arbitrary transient cutoff (must use the steady-state
detector). No unbounded PI integrator. No hardcoded N-DOF matrices. No
forced modal-frequency matching between N=2 and 2-DOF. No GPU requirement.
No web/frontend framework. No fabricated validation claims.

Print a final summary block confirming: Physics / Solver / 2-DOF / N-DOF /
Modal / Stability map / Sensitivity / Validation / Report / Tests — each
OK — then give the final folder structure and exact commands to reproduce
the main results end-to-end.
```

---

### How to actually run this

1. One prompt per Kiro session. Read its output before advancing.
2. After Prompt 3's *debug grid*, sanity-check by eye: stick-slip severity
   should trend up at low RPM + high WOB. If it doesn't, stop before the
   production grid runs — fix the model, don't fix the plot.
3. Budget real time: Prompts 3–5 are the expensive ones (N-DOF sweeps,
   modal convergence, full grid). Treat this as a multi-session project,
   not a single afternoon.
4. Anywhere Kiro says it "tuned" something to get a better-looking result,
   or cites a paper's equation without having actually verified the form —
   stop and push back before continuing.
