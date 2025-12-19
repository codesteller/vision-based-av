#!/usr/bin/env python3
"""
PID Controller Implementation
"""

import time
from typing import Optional
from dataclasses import dataclass


@dataclass
class PIDConfig:
    """PID Controller Configuration"""
    kp: float = 1.0  # Proportional gain
    ki: float = 0.0  # Integral gain
    kd: float = 0.0  # Derivative gain
    output_min: float = -1.0  # Minimum output
    output_max: float = 1.0  # Maximum output
    integral_min: float = -10.0  # Anti-windup minimum
    integral_max: float = 10.0  # Anti-windup maximum
    deadband: float = 0.0  # Error deadband
    derivative_filter: float = 0.1  # Derivative low-pass filter coefficient


class PIDController:
    """
    PID Controller with Anti-Windup and Derivative Filtering
    
    Features:
    - Anti-windup for integral term
    - Low-pass filter for derivative term
    - Configurable output limits
    - Error deadband
    """
    
    def __init__(self, config: Optional[PIDConfig] = None):
        """
        Initialize PID controller
        
        Args:
            config: PID configuration
        """
        self.config = config or PIDConfig()
        
        # State
        self.integral = 0.0
        self.last_error = 0.0
        self.last_derivative = 0.0
        self.last_time: Optional[float] = None
    
    def compute(self, error: float, dt: Optional[float] = None) -> float:
        """
        Compute PID output
        
        Args:
            error: Current error (setpoint - measured)
            dt: Time step (seconds). If None, uses wall clock.
            
        Returns:
            Control output
        """
        current_time = time.perf_counter()
        
        if dt is None:
            if self.last_time is None:
                dt = 0.0
            else:
                dt = current_time - self.last_time
        
        self.last_time = current_time
        
        # Apply deadband
        if abs(error) < self.config.deadband:
            error = 0.0
        
        # Proportional term
        p_term = self.config.kp * error
        
        # Integral term with anti-windup
        if dt > 0:
            self.integral += error * dt
            self.integral = max(
                self.config.integral_min,
                min(self.config.integral_max, self.integral)
            )
        
        i_term = self.config.ki * self.integral
        
        # Derivative term with filtering
        if dt > 0:
            raw_derivative = (error - self.last_error) / dt
            # Low-pass filter
            alpha = self.config.derivative_filter
            self.last_derivative = alpha * raw_derivative + (1 - alpha) * self.last_derivative
        
        d_term = self.config.kd * self.last_derivative
        
        self.last_error = error
        
        # Compute output
        output = p_term + i_term + d_term
        
        # Clamp output
        output = max(
            self.config.output_min,
            min(self.config.output_max, output)
        )
        
        return output
    
    def reset(self) -> None:
        """Reset controller state"""
        self.integral = 0.0
        self.last_error = 0.0
        self.last_derivative = 0.0
        self.last_time = None
    
    def set_gains(self, kp: float, ki: float, kd: float) -> None:
        """Update PID gains"""
        self.config.kp = kp
        self.config.ki = ki
        self.config.kd = kd
    
    def set_output_limits(self, min_val: float, max_val: float) -> None:
        """Update output limits"""
        self.config.output_min = min_val
        self.config.output_max = max_val
    
    def get_terms(self) -> tuple:
        """Get individual PID terms for debugging"""
        p = self.config.kp * self.last_error
        i = self.config.ki * self.integral
        d = self.config.kd * self.last_derivative
        return p, i, d
