#!/usr/bin/env python3
"""
Speed Controller
Longitudinal control for velocity tracking
"""

import numpy as np
from typing import Optional, Tuple
from dataclasses import dataclass
from .pid_controller import PIDController, PIDConfig


@dataclass
class SpeedControllerConfig:
    """Speed Controller Configuration"""
    # Speed PID gains
    speed_kp: float = 0.5
    speed_ki: float = 0.1
    speed_kd: float = 0.05
    
    # Limits
    max_throttle: float = 0.8  # 0-1
    max_brake: float = 0.8  # 0-1
    coast_threshold: float = 0.05  # m/s error to coast
    
    # Speed planning
    max_speed: float = 10.0  # m/s
    min_speed: float = 0.0  # m/s
    max_acceleration: float = 2.0  # m/s²
    max_deceleration: float = 3.0  # m/s²
    
    # Curvature-based speed reduction
    curvature_speed_gain: float = 5.0  # speed = max_speed / (1 + gain * curvature)


class SpeedController:
    """
    Longitudinal Speed Controller
    
    Features:
    - PID-based velocity tracking
    - Separate throttle and brake outputs
    - Curvature-based speed adaptation
    - Smooth acceleration/deceleration
    """
    
    def __init__(self, config: Optional[SpeedControllerConfig] = None):
        """
        Initialize speed controller
        
        Args:
            config: Controller configuration
        """
        self.config = config or SpeedControllerConfig()
        
        # PID for speed control
        pid_config = PIDConfig(
            kp=self.config.speed_kp,
            ki=self.config.speed_ki,
            kd=self.config.speed_kd,
            output_min=-1.0,
            output_max=1.0
        )
        self.pid = PIDController(pid_config)
        
        # Target speed
        self.target_speed = 0.0
        self.last_target_speed = 0.0
    
    def compute(
        self,
        current_speed: float,
        target_speed: Optional[float] = None,
        path_curvature: float = 0.0,
        dt: float = 0.02
    ) -> Tuple[float, float]:
        """
        Compute throttle and brake commands
        
        Args:
            current_speed: Current vehicle speed (m/s)
            target_speed: Desired speed. If None, uses internal target.
            path_curvature: Path curvature for speed adaptation (1/m)
            dt: Time step
            
        Returns:
            (throttle, brake) in range [0, 1]
        """
        if target_speed is not None:
            self.target_speed = target_speed
        
        # Adapt speed based on curvature
        curvature_factor = 1.0 / (1.0 + self.config.curvature_speed_gain * abs(path_curvature))
        adapted_speed = min(self.target_speed, self.config.max_speed * curvature_factor)
        
        # Rate limit target speed change
        max_speed_change = self.config.max_acceleration * dt
        speed_diff = adapted_speed - self.last_target_speed
        
        if abs(speed_diff) > max_speed_change:
            adapted_speed = self.last_target_speed + np.sign(speed_diff) * max_speed_change
        
        self.last_target_speed = adapted_speed
        
        # Compute speed error
        speed_error = adapted_speed - current_speed
        
        # PID control
        control = self.pid.compute(speed_error, dt)
        
        # Split into throttle and brake
        throttle = 0.0
        brake = 0.0
        
        if control > self.config.coast_threshold:
            # Accelerate
            throttle = min(control, self.config.max_throttle)
        elif control < -self.config.coast_threshold:
            # Brake
            brake = min(-control, self.config.max_brake)
        # else: coast
        
        return throttle, brake
    
    def compute_target_speed_from_path(
        self,
        path: list,
        current_idx: int = 0,
        lookahead_points: int = 5
    ) -> float:
        """
        Compute target speed based on path curvature
        
        Args:
            path: List of (x, y, theta) waypoints
            current_idx: Current position in path
            lookahead_points: Number of points to look ahead
            
        Returns:
            Recommended target speed
        """
        if len(path) < 3:
            return self.config.max_speed
        
        # Compute average curvature over lookahead
        curvatures = []
        
        end_idx = min(current_idx + lookahead_points, len(path) - 2)
        
        for i in range(max(current_idx, 1), end_idx):
            curvature = self._compute_curvature(
                path[i - 1], path[i], path[i + 1]
            )
            curvatures.append(abs(curvature))
        
        if not curvatures:
            return self.config.max_speed
        
        max_curvature = max(curvatures)
        
        # Speed based on curvature
        target = self.config.max_speed / (1.0 + self.config.curvature_speed_gain * max_curvature)
        target = max(self.config.min_speed, min(self.config.max_speed, target))
        
        return target
    
    def _compute_curvature(
        self,
        p1: tuple,
        p2: tuple,
        p3: tuple
    ) -> float:
        """Compute curvature at p2"""
        v1 = np.array([p2[0] - p1[0], p2[1] - p1[1]])
        v2 = np.array([p3[0] - p2[0], p3[1] - p2[1]])
        
        cross = v1[0] * v2[1] - v1[1] * v2[0]
        d1 = np.linalg.norm(v1)
        d2 = np.linalg.norm(v2)
        
        if d1 < 1e-6 or d2 < 1e-6:
            return 0.0
        
        return 2.0 * cross / (d1 * d2 * (d1 + d2))
    
    def set_target_speed(self, speed: float) -> None:
        """Set target speed directly"""
        self.target_speed = max(
            self.config.min_speed,
            min(self.config.max_speed, speed)
        )
    
    def emergency_stop(self) -> Tuple[float, float]:
        """Emergency stop command"""
        self.target_speed = 0.0
        self.last_target_speed = 0.0
        self.pid.reset()
        return 0.0, self.config.max_brake
    
    def reset(self) -> None:
        """Reset controller state"""
        self.target_speed = 0.0
        self.last_target_speed = 0.0
        self.pid.reset()
