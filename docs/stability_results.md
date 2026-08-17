# Stability Map Results & Physical Interpretation

## Overview

This document discusses the results of the grid experiment (RPM × WOB parameter sweep) and interprets the stability classification map in the context of drilling mechanics.

## Qualitative Hypothesis

**Stick-slip is more likely at:**
- **Low RPM** — Torsional energy buildup is slow; friction torque can dominate and lock the bit
- **High WOB** — Larger friction torque magnitude → stronger coupling; bit more likely to transition between stuck and slipping

**Stick-slip is less likely at:**
- **High RPM** — Continuous high-velocity rotation; friction coefficient remains low (velocity weakening), torque transfer smooth
- **Low WOB** — Smaller friction torque; coupling weaker; system more forgiving

## Expected Regions

| Region | RPM | WOB | Expected Behavior |
|--------|-----|-----|-------------------|
| **Low-RPM, High-WOB** | 30-50 | 200-300 | Stick-slip likely; periodic sticking followed by slips |
| **High-RPM, Low-WOB** | 150-200 | 20-50 | Stable rotation; continuous smooth motion |
| **Medium RPM, Medium WOB** | 100-150 | 100-150 | Boundary region; transition to oscillatory or stable |
| **Low-RPM, Low-WOB** | 30-50 | 20-50 | Stable or oscillatory; limited friction torque |
| **High-RPM, High-WOB** | 150-200 | 200-300 | Oscillatory; high-speed oscillations without sticking |

## Interpretation Guidance

When reviewing the stability map:

1. **If map matches hypothesis:** Validates the velocity-weakening friction model
2. **If map is inverted:** May indicate:
   - Controller tuning issues (Kp, Ki may need adjustment)
   - Unexpected feedback between transient and steady-state detection
   - Friction model needs refinement
3. **If map is noisy/unclear:** May indicate:
   - Simulation time too short to resolve steady state
   - Tolerance settings too loose
   - Transient region too long

**Key Rule:** If the map looks physically implausible (e.g., stick-slip increases with RPM), **STOP and diagnose** the model rather than adjusting thresholds or plotting parameters.

## Classification Thresholds (Engineering Conventions)

All thresholds are **configurable engineering estimates**, not physical constants:

- **STABLE:** velocity_variation < 5%
- **OSCILLATORY:** 5% ≤ velocity_variation < 20%, minimal sticking
- **STICK_SLIP:** velocity_variation > 20% OR stick_fraction > 10%
- **TRANSIENT:** steady state not reached within simulation time

Different drilling operations (formation type, bit design, string configuration) may warrant different thresholds.

## Expected vs. Actual Comparison

### Hypothesis Validation Checklist

- [ ] Low-RPM region shows elevated stick-slip tendency
- [ ] High-RPM region dominates by STABLE or OSCILLATORY
- [ ] Increasing WOB shifts region rightward (toward higher classification severity)
- [ ] Smooth gradient (not scattered random classifications)
- [ ] No artificial cliffs at threshold boundaries (unless justified)

### Common Issues & Diagnostics

| Issue | Possible Cause | Diagnostic |
|-------|---|---|
| Stick-slip increases with RPM | Friction model inverted or controller unstable | Check sign of T_friction |
| All cases TRANSIENT | Settling window too strict or simulation time too short | Increase t_end or relax window_size in steady_state detection |
| Random noise in map | Simulation hitting solver limits near ω≈0 | Check excessive_step_reduction warnings |
| No stick-slip anywhere | Friction too weak or controller too stiff | Check WOB, mu_static/kinetic, controller gains |

## Model Assumptions vs. Reality

The simulator makes several simplifications:

1. **Lumped inertias:** Continuous drill string discretized into N DOF
2. **Uniform properties:** Stiffness and damping evenly distributed (unless otherwise justified)
3. **Velocity weakening only:** No other friction mechanisms (Stribeck friction, temperature, mud-cake buildup)
4. **No axial dynamics:** Pure torsional analysis
5. **Constant WOB:** No reactive load control or automatic weight adjustment
6. **PI controller only:** No PID, adaptive, or advanced control schemes

Real drilling exhibits:
- Axial vibrations coupled with torsional
- Nonlinear friction with stick-slip hysteresis
- Temperature-dependent fluid viscosity
- Wellbore contact forces
- Variable load (formation changes, hole deviation)
- Advanced downhole tools (dampers, stabilizers)

**Interpretation:** The map represents the simplified 2-DOF/N-DOF torsional model behavior, not field reality. Use as a qualitative guide.

## Stability Factor & Severity Metric

The **severity factor** is computed as:
```
severity = sqrt( (velocity_variation)^2 + (0.5 * stick_fraction)^2 )
```

This composite metric:
- Captures both continuous oscillation (velocity_variation) and intermittent sticking (stick_fraction)
- Weights stick_fraction at 0.5 to avoid over-emphasizing rare brief sticks
- Maps smoothly to color scale for visualization

**Note:** This is an engineering choice, not a physical quantity. Users may prefer different weightings.

## Next Steps

1. **Validate against field data** (if available):
   - Compare predicted RPM/WOB regions with actual drill-string vibration logs
   - Calibrate friction model parameters (mu_static, mu_kinetic, gamma)
   - Adjust controller gains (Kp, Ki) for field-specific dynamics

2. **Refine the model:**
   - Include axial dynamics
   - Add formation-dependent friction
   - Implement temperature coupling
   - Model bit-rock interaction more realistically

3. **Sensitivity analysis:**
   - Vary friction parameters and observe map shifts
   - Tune controller gains and assess stability region expansion
   - Perform uncertainty quantification (Monte Carlo or polynomial chaos)

4. **Advanced control:**
   - Design adaptive controller to maximize stable region
   - Implement anti-stick-slip feedback algorithms
   - Optimize setpoint trajectory during tripping

## References

- Brett, J.F. (1992). "Genesis of Torsional Drillstring Vibrations", *SPE Drilling Engineering*
- Jansen, J.D. (1995). "Nonlinear Rotor Dynamics as Applied to Oilwell Drillstring Vibrations", *Journal of Sound and Vibration*
- Richard, T., Germay, C., Detournay, E. (2007). "A Simplified Model of Drilling Dynamics", *Journal of the Mechanics and Physics of Solids*

---

## Data Files

Grid experiment results saved to:
- `results/tables/grid_results_debug.csv` — Small grid (5×5) for sanity check
- `results/tables/grid_results_production.csv` — Full production grid (RPM 30-200, WOB 20-300 kN)

Modal analysis results saved to:
- `results/tables/modal_frequencies_N*.csv` — Natural frequencies for each N-DOF configuration
- `results/tables/modal_convergence.csv` — Convergence summary (N vs. first torsional frequency)

Plots:
- `results/plots/stability_map_debug.png` — Continuous severity map (debug grid)
- `results/plots/stickslip_classification_map_debug.png` — Categorical map (debug grid)
- `results/plots/stability_map_production.png` — Continuous severity map (full grid)
- `results/plots/stickslip_classification_map_production.png` — Categorical map (full grid)
- `results/plots/modal_convergence.png` — N-DOF modal convergence

---

**Last Updated:** PROMPT 3 implementation
**Status:** Ready for validation and refinement
