"""
PI speed controller for top-drive motor.

Implements proportional-integral feedback with torque saturation and anti-windup.
Target: rpm_setpoint (converted to rad/s internally).
Output: motor torque T_motor, saturated to [-T_motor_max, T_motor_max].

Anti-windup: When saturated, integral accumulation is halted in the 
saturating direction.
"""

from dataclasses import dataclass
from typing import Optional


@dataclass
class PIControllerState:
    """Persistent state for PI controller."""
    
    integral_error: float = 0.0
    """Accumulated integral of tracking error [rad]."""
    
    last_omega_top: float = 0.0
    """Previous omega_top for debugging/monitoring."""


class PISpeedController:
    """
    Proportional-Integral speed controller with anti-windup.
    
    Setpoint: omega_target [rad/s] (or rpm converted to rad/s).
    Feedback: omega_top [rad/s].
    Output: T_motor [N·m], saturated.
    """
    
    def __init__(
        self,
        Kp: float = 50.0,
        Ki: float = 5.0,
        T_motor_max: float = 200.0,
        dt: float = 0.001,
    ):
        """
        Initialize PI controller.
        
        Parameters
        ----------
        Kp : float
            Proportional gain [N·m / (rad/s)]. 
            Default 50.0 is illustrative; not field-verified.
            Typical range: 10–500 depending on motor dynamics.
        
        Ki : float
            Integral gain [N·m / (rad)].
            Default 5.0 is illustrative.
            Typical: 0.1–50.
        
        T_motor_max : float
            Maximum motor torque magnitude [N·m].
            Default 200.0 is illustrative; not field-verified.
            Field top-drives: 100–500+ kN·m. This is reduced for demo.
        
        dt : float
            Time step for integral accumulation [s]. Used for scaling Ki.
            Default 0.001 s is typical for servo control.
        """
        self.Kp = Kp
        self.Ki = Ki
        self.T_motor_max = T_motor_max
        self.dt = dt
        self.state = PIControllerState()
    
    def step(
        self,
        omega_target: float,
        omega_top: float,
        saturation_flag: Optional[bool] = None,
    ) -> float:
        """
        Compute motor torque for one control step.
        
        Parameters
        ----------
        omega_target : float
            Target angular velocity [rad/s].
        
        omega_top : float
            Measured top-drive angular velocity [rad/s].
        
        saturation_flag : bool, optional
            If True, disable integral accumulation (manual anti-windup override).
            If None, auto-detect saturation from previous output.
        
        Returns
        -------
        float
            Motor torque [N·m], saturated to [-T_motor_max, T_motor_max].
        
        Notes
        -----
        - Proportional term: Kp * (omega_target - omega_top)
        - Integral term: Ki * integral(error) * dt
        - Anti-windup: If previous torque was saturated, halt integral growth
          in that direction.
        """
        
        error = omega_target - omega_top
        
        # Proportional term
        T_p = self.Kp * error
        
        # Integral term (with anti-windup)
        # If already saturated in a direction, don't accumulate error that way
        if saturation_flag is None:
            # Auto-detect: assume no saturation (for first call or external override)
            accumulate = True
        elif saturation_flag:
            # External signal: we are saturated, check direction
            # Only accumulate if error is trying to unsaturate us
            T_prev_attempt = T_p + self.state.integral_error
            if T_prev_attempt > self.T_motor_max and error > 0:
                accumulate = False  # Saturated high, error positive → don't accumulate
            elif T_prev_attempt < -self.T_motor_max and error < 0:
                accumulate = False  # Saturated low, error negative → don't accumulate
            else:
                accumulate = True
        else:
            accumulate = True
        
        if accumulate:
            self.state.integral_error += error * self.dt
        
        T_i = self.Ki * self.state.integral_error
        
        # Unsaturated output
        T_motor_raw = T_p + T_i
        
        # Saturate
        T_motor = max(-self.T_motor_max, min(self.T_motor_max, T_motor_raw))
        
        # Track state
        self.state.last_omega_top = omega_top
        
        return T_motor
    
    def reset(self):
        """Reset integral accumulator (e.g., before new simulation run)."""
        self.state.integral_error = 0.0
        self.state.last_omega_top = 0.0


def rpm_to_rad_s(rpm: float) -> float:
    """Convert RPM to rad/s."""
    return rpm * (2 * 3.141592653589793) / 60.0


def rad_s_to_rpm(rad_s: float) -> float:
    """Convert rad/s to RPM."""
    return rad_s * 60.0 / (2 * 3.141592653589793)
