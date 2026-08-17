"""
Drill-string model parameters with units, roles, and sources.

All parameters are documented with:
- Units
- Physical role
- Source (literature, estimated, assumed, illustrative)
"""

from dataclasses import dataclass


@dataclass
class DrillStringParameters:
    """
    2-DOF lumped torsional drill-string model parameters.
    
    System: top-drive inertia I_top coupled via torsional stiffness k_t and 
    damping c_t to bit/BHA inertia I_bit. Motor torque T_motor drives top;
    friction torque T_friction resists bit rotation.
    """
    
    # ========== INERTIAS ==========
    I_top: float = 1000.0
    """
    Top-drive inertia [kg·m²].
    Role: rotational inertia of top-drive motor and upper drill pipe.
    Source: Illustrative. Typical field values range 500–5000 kg·m².
    """
    
    I_bit: float = 50.0
    """
    Bit and BHA (bottom-hole assembly) inertia [kg·m²].
    Role: rotational inertia of bit, collars, and lower drill pipe lumped together.
    Source: Illustrative. Typical field values range 10–200 kg·m².
    """
    
    # ========== TORSIONAL STIFFNESS & DAMPING ==========
    k_t: float = 3000.0
    """
    Torsional stiffness of drill string [N·m/rad].
    Role: elasticity in the drill string connecting top and bit.
    Source: Illustrative. Computed from shaft geometry (diameter, length, material).
    Typical range: 1000–10000 N·m/rad depending on pipe diameter and drill-string length.
    """
    
    c_t: float = 100.0
    """
    Torsional damping coefficient [N·m·s/rad].
    Role: energy dissipation in drill-string torsional vibration.
    Source: Assumed. Material damping and friction in pipe connections.
    Typical range: 50–500 N·m·s/rad. Often estimated as critical damping fraction.
    """
    
    # ========== MOTOR & CONTROL ==========
    rpm_setpoint: float = 100.0
    """
    Motor speed setpoint [revolutions per minute].
    Role: desired top-drive angular velocity.
    Source: Illustrative. Field drills typically 50–200 rpm depending on bit type and formation.
    """
    
    motor_torque_limit: float = 200.0
    """
    Maximum motor torque [N·m].
    Role: saturation limit on motor control response.
    Source: Illustrative. Field top-drives typically 100–500+ kN·m. This is reduced for illustrative stability.
    """
    
    # ========== BIT-ROCK INTERACTION ==========
    WOB: float = 100.0
    """
    Weight on bit [kN].
    Role: normal force from pipe string pressing on bit.
    Source: Illustrative. Field values typically 50–500 kN depending on formation and drill string.
    Affects friction torque magnitude.
    """
    
    bit_radius: float = 0.1
    """
    Bit radius [m].
    Role: converts bit-rock normal force to friction torque.
    Source: Illustrative. Standard bit radii ~0.05–0.15 m (3–6 inch bits).
    T_friction = mu * WOB * bit_radius.
    """
    
    # ========== FRICTION MODEL (velocity-weakening) ==========
    mu_static: float = 0.5
    """
    Static friction coefficient (zero slip velocity) [dimensionless].
    Role: friction at zero relative bit-rock velocity.
    Source: Phenomenological engineering approximation, inspired by rock-cutting literature.
    Typical values 0.3–0.8 depending on bit type and rock.
    """
    
    mu_kinetic: float = 0.3
    """
    Kinetic (sliding) friction coefficient (high slip velocity) [dimensionless].
    Role: friction during continuous sliding; exhibits velocity weakening.
    Source: Phenomenological engineering approximation, inspired by rock-cutting literature.
    Typically mu_kinetic < mu_static, representing Coulomb-like slide.
    """
    
    friction_velocity_scale: float = 5.0
    """
    Velocity scale for friction transition [rad/s].
    Role: controls rate of transition from mu_static to mu_kinetic as bit angular velocity increases.
    Source: Phenomenological. Chosen to exhibit gradual velocity-weakening behavior.
    No direct literature basis; calibrated for physical plausibility.
    """
    
    # ========== DERIVED / HELPER ==========
    @property
    def rpm_to_rad_s(self) -> float:
        """Conversion factor from RPM to rad/s."""
        return 2 * 3.141592653589793 / 60.0
    
    @property
    def omega_setpoint(self) -> float:
        """Motor setpoint angular velocity [rad/s]."""
        return self.rpm_setpoint * self.rpm_to_rad_s


def get_default_parameters() -> DrillStringParameters:
    """Return default parameter set."""
    return DrillStringParameters()
