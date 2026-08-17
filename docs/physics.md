# 2-DOF Torsional Drill-String Model

## Physical System

The model represents a drill string as a two-degree-of-freedom (2-DOF) lumped torsional system:

```
Top-drive motor
      ↓ T_motor
   [I_top] ← rotates at ω_top
      ↕
   [k_t, c_t]  ← torsional coupling (stiffness & damping)
      ↕
   [I_bit]  ← rotates at ω_bit
      ↓
   T_friction ← bit-rock interaction
```

**Components:**
- **Top-drive inertia (I_top):** Motor and upper drill pipe lumped into single rotating mass.
- **Bit/BHA inertia (I_bit):** Bit, collars, and lower drill pipe lumped together.
- **Torsional coupling (k_t, c_t):** Drill string elasticity and internal damping.
- **Motor torque (T_motor):** Actuator input; controlled via proportional feedback.
- **Friction torque (T_friction):** Bit-rock interaction; depends on angular velocity (velocity weakening).

---

## Assumptions

1. **Torsional vibration only.** No axial, lateral, or bending dynamics. Reduced-order model.
2. **Rigid inertias.** No deformation of rotating components themselves (modal or shear effects).
3. **Linear torsional coupling.** Stiffness and damping are constant, independent of torque magnitude.
4. **Lumped friction at the bit.** All rock-cutting resistance concentrated at the bit; no distributed friction along drill string.
5. **Velocity-weakening friction.** Friction coefficient decreases with bit angular velocity (phenomenological model).
6. **Antisymmetric friction.** Friction torque always opposes rotation: T_friction ∝ −sign(ω_bit).
7. **Proportional motor control.** Top-drive speed is controlled via simple proportional-feedback to setpoint.
8. **Constant WOB.** Weight on bit is treated as a fixed input parameter during simulation.

---

## Governing Equations

### State Vector
```
x = [θ_top, ω_top, θ_bit, ω_bit]ᵀ
```

where:
- θ_top, θ_bit: angular positions [rad]
- ω_top = dθ_top/dt, ω_bit = dθ_bit/dt: angular velocities [rad/s]

### Torsional Coupling Torque
```
T_couple = k_t · (θ_top − θ_bit) + c_t · (ω_top − ω_bit)
```

### Top-Drive Equation (Free Body)
Motor torque minus coupling torque drive top-drive acceleration:
```
I_top · dω_top/dt = T_motor − T_couple
```

### Bit Equation (Free Body)
Coupling torque minus friction torque drive bit acceleration:
```
I_bit · dω_bit/dt = T_couple − T_friction(ω_bit)
```

### State-Space Derivative Form
```
dθ_top/dt     = ω_top
dω_top/dt     = (T_motor − T_couple) / I_top
dθ_bit/dt     = ω_bit
dω_bit/dt     = (T_couple − T_friction) / I_bit
```

---

## Friction Model

**Status:** Phenomenological velocity-weakening engineering approximation, inspired by but not verified against exact literature forms.

### Friction Coefficient (Velocity Weakening)
```
μ(ω) = μ_kinetic + (μ_static − μ_kinetic) / (1 + |ω| / ω_c)
```

**Interpretation:**
- At ω = 0: μ(0) = μ_static (maximum friction)
- As |ω| → ∞: μ(ω) → μ_kinetic (minimum friction, sliding regime)
- Transition velocity: ω_c (friction_velocity_scale)

**Physical basis:**
- Static friction dominates at low speeds (sticking behavior).
- Kinetic friction dominates at high speeds (continuous sliding).
- Velocity weakening is typical of rock-cutting and stick-slip dynamics.

### Bit-Rock Friction Torque
```
T_friction = μ(ω_bit) · WOB · r_bit · (−sign(ω_bit))
```

where:
- WOB = weight on bit [kN] (converted to N internally)
- r_bit = effective bit cutting radius [m]
- sign(ω_bit) ensures antisymmetry: torque always opposes rotation

**Properties:**
- T_friction(0) = 0 exactly (smooth at zero velocity)
- T_friction(ω) + T_friction(−ω) = 0 (antisymmetric)
- Well-defined and finite for all ω

---

## Motor Control

Simple proportional feedback to setpoint:
```
T_motor = K_p · (ω_setpoint − ω_top)
T_motor = clamp(T_motor, −T_motor_limit, T_motor_limit)
```

**Current tuning:** K_p = 50.0 N·m·s/rad (may be adjusted for stability).

---

## Free-Body Interpretation

### Top-Drive
- **Drivers:** Motor torque T_motor accelerates forward.
- **Resistors:** Torsional coupling T_couple opposes relative motion and resists deflection.
- **Result:** Motor maintains setpoint speed; coupling bridges to bit.

### Bit
- **Drivers:** Torsional coupling T_couple pulls from the top, accelerates bit.
- **Resistors:** Friction torque T_friction opposes bit rotation.
- **Result:** Bit tends toward motor speed but is resisted by rock friction.

### Stick-Slip Behavior (if it emerges)
- **Low relative speed:** Friction is high (μ_static), coupling cannot overcome; bit "sticks" momentarily.
- **High relative speed:** Friction drops (μ_kinetic), coupling can accelerate bit forward.
- **Result:** Oscillatory relative motion between top and bit.

**Note:** Stick-slip is NOT forced by parameter tuning. If stable rotation results from default parameters, that is physically valid.

---

## Parameters

| Parameter | Symbol | Default | Units | Role | Source |
|-----------|--------|---------|-------|------|--------|
| Top-drive inertia | I_top | 1000.0 | kg·m² | Rotating mass of motor + upper pipe | Illustrative |
| Bit/BHA inertia | I_bit | 50.0 | kg·m² | Rotating mass of bit + collars + lower pipe | Illustrative |
| Torsional stiffness | k_t | 3000.0 | N·m/rad | Elasticity of drill string | Illustrative (from geometry) |
| Torsional damping | c_t | 100.0 | N·m·s/rad | Material + connection damping | Assumed |
| Motor speed setpoint | ω_sp | 100.0 | RPM | Desired top-drive rotation | Illustrative (field: 50–200 RPM) |
| Motor torque limit | T_lim | 200.0 | N·m | Max motor output | Illustrative (reduced for demo) |
| Weight on bit | WOB | 100.0 | kN | Axial load on bit | Illustrative (field: 50–500 kN) |
| Bit radius | r_bit | 0.1 | m | Effective cutting radius | Illustrative (field: 0.05–0.15 m) |
| Static friction coeff. | μ_s | 0.5 | — | Friction at zero velocity | Phenomenological |
| Kinetic friction coeff. | μ_k | 0.3 | — | Friction at high velocity | Phenomenological |
| Friction velocity scale | ω_c | 5.0 | rad/s | Transition velocity | Phenomenological |

**Legend:**
- **Illustrative:** Typical order-of-magnitude values; not field-calibrated.
- **Assumed:** Reasonable engineering estimates; no strong literature basis.
- **Phenomenological:** Model parameter without direct field measurement.

---

## Units & Conventions

| Quantity | Unit | Notes |
|----------|------|-------|
| Angle | rad | Radians throughout. |
| Angular velocity | rad/s | ω = dθ/dt. |
| Angular acceleration | rad/s² | α = dω/dt. |
| Inertia | kg·m² | Second moment of inertia. |
| Torque | N·m | Newton-meters. |
| Weight | kN | KiloNewtons (internally converted to N). |
| Radius | m | Meters. |
| Time | s | Seconds. |

---

## References & Citations

### Literature Basis (Not Fully Verified Against Originals)

1. **Brett, J.F. (1992).** "Genesis of Torsional Drillstring Vibrations," *SPE Drilling Engineering*, **7**(2), 151–158. SPE-21943-PA.  
   - Foundational work on stick-slip vibrations in drilling.
   - Establishes velocity-weakening as key mechanism.
   - Exact functional forms not reconstructed from memory.

2. **Richard, T., Germay, C., & Detournay, E. (2007).** "A Simplified Model of Drilling Dynamics," *Journal of the Mechanics and Physics of Solids*, **55**(8), 1735–1752.  
   - Bit-rock interaction and drilling mechanics.
   - Connects cutting forces to bit angular velocity.
   - Exact equations not verified here.

3. **Jansen, J.D. (1995).** "Nonlinear Rotor Dynamics as Applied to Oilwell Drillstring Vibrations," *Journal of Sound and Vibration*, **147**(1), 115–135.  
   - Comprehensive treatment of torsional and axial vibrations.
   - Multiple degrees of freedom.

### Model Status

**This implementation is NOT a direct reproduction of any single published model.** Rather, it captures:
- Velocity-weakening friction (inspired by Brett and Richard).
- Lumped torsional dynamics (2-DOF standard in literature).
- Proportional control (practical engineering convention).

**Verification limitation:** Without access to the exact original papers and their specific equations, I have implemented a plausible, physically consistent approximation. The model exhibits expected qualitative behavior (velocity weakening, antisymmetric friction, torsional coupling) but should not be cited as a faithful reproduction of any single paper's model.

---

## Limitations & Scope

1. **Torsional only.** No axial vibration, lateral vibration, hydraulic dynamics, or mud circulation effects.
2. **Lumped friction.** Treats all bit-rock resistance as a single torque; no spatial variation or cutting-surface details.
3. **No stick-slip guarantee.** Stick-slip is an emergent behavior—not forced. Stable rotation is valid.
4. **Linear coupling.** Torsional stiffness and damping are constant; no nonlinear effects.
5. **No thermal effects.** Friction heating and temperature-dependent properties not modeled.
6. **No gravity or centrifugal forces.** Simplified rotational dynamics only.
7. **Reduced-order.** Full drill string has infinite DOF; this captures only fundamental torsional mode.

---

## Implementation Files

- `physics/parameters.py` — Parameter dataclass with documentation.
- `physics/friction_model.py` — Velocity-weakening friction implementation.
- `physics/model_2dof.py` — State-space derivative function and motor control.
- `tests/test_model_2dof.py` — Unit tests for correctness and sign consistency.
- `run.py` — Baseline initialization and verification script.

---

## Next Steps (Not Yet Implemented)

- Time-stepping integration (RK45, implicit methods).
- Stability maps and bifurcation analysis.
- Sensitivity analysis (parameter sweeps).
- N-DOF extension (multiple torsional modes).
- UI/visualization (plots, real-time monitoring).
- Experimental validation against field data.
