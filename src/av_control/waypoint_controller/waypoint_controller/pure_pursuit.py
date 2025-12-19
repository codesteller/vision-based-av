#!/usr/bin/env python3
"""
Pure Pursuit Lateral Controller
"""

import numpy as np
from typing import List, Tuple, Optional
from dataclasses import dataclass


@dataclass
class PurePursuitConfig:
    """Configuration for Pure Pursuit controller"""
    lookahead_distance: float = 2.0  # meters
    min_lookahead: float = 1.0  # minimum lookahead
    max_lookahead: float = 5.0  # maximum lookahead
    lookahead_gain: float = 0.3  # speed-dependent lookahead gain
    wheelbase: float = 2.5  # vehicle wheelbase in meters
    max_steering_angle: float = 0.5  # radians (~28 degrees)
    steering_rate_limit: float = 0.5  # radians per second


class PurePursuitController:
    """
    Pure Pursuit Lateral Controller
    
    Computes steering angle to follow a path using the Pure Pursuit algorithm.
    The lookahead distance can be velocity-adaptive.
    """
    
    def __init__(self, config: Optional[PurePursuitConfig] = None):
        """
        Initialize Pure Pursuit controller
        
        Args:
            config: Controller configuration
        """
        self.config = config or PurePursuitConfig()
        
        # State
        self.last_steering = 0.0
        self.last_time = None
        self.current_waypoint_idx = 0
    
    def compute_steering(
        self,
        current_pose: Tuple[float, float, float],
        path: List[Tuple[float, float, float]],
        current_speed: float = 0.0
    ) -> Tuple[float, Optional[Tuple[float, float]]]:
        """
        Compute steering angle using Pure Pursuit
        
        Args:
            current_pose: (x, y, theta) current vehicle pose
            path: List of (x, y, theta) waypoints
            current_speed: Current vehicle speed (m/s)
            
        Returns:
            (steering_angle, lookahead_point)
            steering_angle in radians (positive = left)
            lookahead_point for visualization
        """
        if len(path) < 2:
            return 0.0, None
        
        x, y, theta = current_pose
        
        # Compute velocity-adaptive lookahead
        lookahead = self.config.lookahead_distance + self.config.lookahead_gain * abs(current_speed)
        lookahead = np.clip(lookahead, self.config.min_lookahead, self.config.max_lookahead)
        
        # Find lookahead point
        lookahead_point = self._find_lookahead_point(current_pose, path, lookahead)
        
        if lookahead_point is None:
            return 0.0, None
        
        # Transform lookahead point to vehicle frame
        dx = lookahead_point[0] - x
        dy = lookahead_point[1] - y
        
        # Rotate to vehicle frame
        local_x = dx * np.cos(-theta) - dy * np.sin(-theta)
        local_y = dx * np.sin(-theta) + dy * np.cos(-theta)
        
        # Pure Pursuit steering law
        # steering = atan(2 * L * sin(alpha) / ld)
        # where alpha is the angle to lookahead point
        ld = np.sqrt(local_x**2 + local_y**2)
        
        if ld < 0.001:
            return 0.0, lookahead_point
        
        # Curvature
        curvature = 2.0 * local_y / (ld**2)
        
        # Steering angle
        steering = np.arctan(curvature * self.config.wheelbase)
        
        # Clamp to max steering
        steering = np.clip(steering, -self.config.max_steering_angle, self.config.max_steering_angle)
        
        self.last_steering = steering
        
        return steering, lookahead_point
    
    def _find_lookahead_point(
        self,
        current_pose: Tuple[float, float, float],
        path: List[Tuple[float, float, float]],
        lookahead: float
    ) -> Optional[Tuple[float, float]]:
        """
        Find lookahead point on path
        
        Uses circle-line intersection to find point at lookahead distance.
        """
        x, y, _ = current_pose
        
        # Start from current waypoint index
        for i in range(self.current_waypoint_idx, len(path) - 1):
            p1 = np.array([path[i][0], path[i][1]])
            p2 = np.array([path[i + 1][0], path[i + 1][1]])
            
            # Check intersection with lookahead circle
            intersection = self._circle_line_intersection(
                np.array([x, y]), lookahead, p1, p2
            )
            
            if intersection is not None:
                self.current_waypoint_idx = i
                return tuple(intersection)
        
        # If no intersection, return last point if close enough
        last_point = np.array([path[-1][0], path[-1][1]])
        dist = np.linalg.norm(last_point - np.array([x, y]))
        
        if dist < lookahead:
            return (path[-1][0], path[-1][1])
        
        # Reset and try from beginning
        if self.current_waypoint_idx > 0:
            self.current_waypoint_idx = 0
            return self._find_lookahead_point(current_pose, path, lookahead)
        
        return None
    
    def _circle_line_intersection(
        self,
        center: np.ndarray,
        radius: float,
        p1: np.ndarray,
        p2: np.ndarray
    ) -> Optional[np.ndarray]:
        """
        Find intersection of circle and line segment
        
        Returns the intersection point closest to p2 (forward direction)
        """
        d = p2 - p1
        f = p1 - center
        
        a = np.dot(d, d)
        b = 2 * np.dot(f, d)
        c = np.dot(f, f) - radius**2
        
        discriminant = b**2 - 4 * a * c
        
        if discriminant < 0:
            return None
        
        sqrt_disc = np.sqrt(discriminant)
        t1 = (-b - sqrt_disc) / (2 * a)
        t2 = (-b + sqrt_disc) / (2 * a)
        
        # Check if intersections are on segment [0, 1]
        intersections = []
        for t in [t1, t2]:
            if 0 <= t <= 1:
                intersections.append(p1 + t * d)
        
        if not intersections:
            return None
        
        # Return the one closest to p2 (furthest along path)
        if len(intersections) == 1:
            return intersections[0]
        
        d1 = np.linalg.norm(intersections[0] - p2)
        d2 = np.linalg.norm(intersections[1] - p2)
        
        return intersections[0] if d1 < d2 else intersections[1]
    
    def reset(self) -> None:
        """Reset controller state"""
        self.last_steering = 0.0
        self.current_waypoint_idx = 0
    
    def get_cross_track_error(
        self,
        current_pose: Tuple[float, float, float],
        path: List[Tuple[float, float, float]]
    ) -> float:
        """
        Compute cross-track error (lateral deviation from path)
        
        Returns:
            Signed cross-track error (positive = left of path)
        """
        if len(path) < 2:
            return 0.0
        
        x, y, _ = current_pose
        pos = np.array([x, y])
        
        min_dist = float('inf')
        min_sign = 1.0
        
        for i in range(len(path) - 1):
            p1 = np.array([path[i][0], path[i][1]])
            p2 = np.array([path[i + 1][0], path[i + 1][1]])
            
            # Project point onto line segment
            v = p2 - p1
            u = pos - p1
            
            t = np.clip(np.dot(u, v) / (np.dot(v, v) + 1e-6), 0.0, 1.0)
            proj = p1 + t * v
            
            dist = np.linalg.norm(pos - proj)
            
            if dist < min_dist:
                min_dist = dist
                # Determine sign (left or right of path)
                cross = v[0] * (pos[1] - p1[1]) - v[1] * (pos[0] - p1[0])
                min_sign = np.sign(cross) if abs(cross) > 1e-6 else 1.0
        
        return min_dist * min_sign
