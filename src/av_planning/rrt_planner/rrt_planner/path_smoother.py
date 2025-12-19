#!/usr/bin/env python3
"""
Path Smoothing for RRT* Output
"""

import numpy as np
from typing import List, Tuple, Optional
from dataclasses import dataclass


@dataclass
class SmoothingConfig:
    """Configuration for path smoothing"""
    iterations: int = 100
    shortcut_probability: float = 0.3
    bspline_degree: int = 3
    bspline_samples: int = 50
    max_curvature: float = 0.5  # 1/min_turn_radius


class PathSmoother:
    """
    Path Smoothing Algorithms
    
    Provides:
    - Random shortcutting
    - B-spline smoothing
    - Curvature-constrained smoothing
    """
    
    def __init__(self, config: Optional[SmoothingConfig] = None):
        """
        Initialize path smoother
        
        Args:
            config: Smoothing configuration
        """
        self.config = config or SmoothingConfig()
        
        # Collision checker (set via set_collision_checker)
        self.collision_free: Optional[callable] = None
    
    def set_collision_checker(self, checker: callable) -> None:
        """
        Set collision checking function
        
        Args:
            checker: Function (x1, y1, x2, y2) -> bool (True if collision-free)
        """
        self.collision_free = checker
    
    def smooth(
        self,
        path: List[Tuple[float, float, float]],
        method: str = 'shortcut'
    ) -> List[Tuple[float, float, float]]:
        """
        Smooth path using specified method
        
        Args:
            path: List of (x, y, theta) waypoints
            method: 'shortcut', 'bspline', or 'both'
            
        Returns:
            Smoothed path
        """
        if len(path) < 3:
            return path
        
        result = path
        
        if method in ['shortcut', 'both']:
            result = self._shortcut_smoothing(result)
        
        if method in ['bspline', 'both']:
            result = self._bspline_smoothing(result)
        
        # Recalculate headings
        result = self._update_headings(result)
        
        return result
    
    def _shortcut_smoothing(
        self,
        path: List[Tuple[float, float, float]]
    ) -> List[Tuple[float, float, float]]:
        """
        Random shortcut smoothing
        
        Randomly selects pairs of points and removes intermediate
        points if direct connection is collision-free.
        """
        if len(path) < 3:
            return path
        
        result = list(path)
        
        for _ in range(self.config.iterations):
            if len(result) < 3:
                break
            
            # Random indices
            i = np.random.randint(0, len(result) - 2)
            j = np.random.randint(i + 2, len(result))
            
            # Check if shortcut is valid
            p1 = result[i]
            p2 = result[j]
            
            if self.collision_free is not None:
                if not self._check_segment(p1, p2):
                    continue
            
            # Check curvature constraint
            if not self._check_curvature(result, i, j):
                continue
            
            # Apply shortcut
            result = result[:i+1] + result[j:]
        
        return result
    
    def _bspline_smoothing(
        self,
        path: List[Tuple[float, float, float]]
    ) -> List[Tuple[float, float, float]]:
        """
        B-spline smoothing
        
        Fits a B-spline to the path for smooth curves.
        """
        if len(path) < 4:
            return path
        
        try:
            from scipy.interpolate import splprep, splev
        except ImportError:
            # Fallback to simple averaging if scipy not available
            return self._simple_smoothing(path)
        
        # Extract coordinates
        x = [p[0] for p in path]
        y = [p[1] for p in path]
        
        try:
            # Fit B-spline
            tck, u = splprep([x, y], s=0, k=min(self.config.bspline_degree, len(path) - 1))
            
            # Evaluate at more points
            u_new = np.linspace(0, 1, self.config.bspline_samples)
            x_new, y_new = splev(u_new, tck)
            
            # Create new path
            result = [(x_new[i], y_new[i], 0.0) for i in range(len(x_new))]
            
            # Validate against collisions
            if self.collision_free is not None:
                if not self._validate_path(result):
                    return path  # Return original if smoothed path has collisions
            
            return result
            
        except Exception:
            return path
    
    def _simple_smoothing(
        self,
        path: List[Tuple[float, float, float]],
        iterations: int = 5
    ) -> List[Tuple[float, float, float]]:
        """Simple averaging-based smoothing"""
        result = list(path)
        
        for _ in range(iterations):
            new_result = [result[0]]
            
            for i in range(1, len(result) - 1):
                # Average with neighbors
                x = (result[i-1][0] + result[i][0] + result[i+1][0]) / 3.0
                y = (result[i-1][1] + result[i][1] + result[i+1][1]) / 3.0
                new_result.append((x, y, 0.0))
            
            new_result.append(result[-1])
            result = new_result
        
        return result
    
    def _check_segment(self, p1: Tuple, p2: Tuple) -> bool:
        """Check if segment is collision-free"""
        if self.collision_free is None:
            return True
        
        return self.collision_free(p1[0], p1[1], p2[0], p2[1])
    
    def _check_curvature(
        self,
        path: List[Tuple],
        i: int,
        j: int
    ) -> bool:
        """Check if shortcut satisfies curvature constraint"""
        if i == 0 or j == len(path) - 1:
            return True
        
        # Check curvature at connection points
        p_prev = path[i - 1]
        p1 = path[i]
        p2 = path[j]
        
        curvature = self._compute_curvature(p_prev, p1, p2)
        
        if curvature > self.config.max_curvature:
            return False
        
        if j < len(path) - 1:
            p_next = path[j + 1]
            curvature = self._compute_curvature(p1, p2, p_next)
            if curvature > self.config.max_curvature:
                return False
        
        return True
    
    def _compute_curvature(
        self,
        p1: Tuple,
        p2: Tuple,
        p3: Tuple
    ) -> float:
        """Compute curvature at p2"""
        v1 = np.array([p2[0] - p1[0], p2[1] - p1[1]])
        v2 = np.array([p3[0] - p2[0], p3[1] - p2[1]])
        
        cross = v1[0] * v2[1] - v1[1] * v2[0]
        d1 = np.linalg.norm(v1)
        d2 = np.linalg.norm(v2)
        
        if d1 < 1e-6 or d2 < 1e-6:
            return 0.0
        
        return abs(cross) / (d1 * d2 * (d1 + d2) / 2.0)
    
    def _validate_path(self, path: List[Tuple]) -> bool:
        """Check if entire path is collision-free"""
        for i in range(len(path) - 1):
            if not self._check_segment(path[i], path[i + 1]):
                return False
        return True
    
    def _update_headings(
        self,
        path: List[Tuple[float, float, float]]
    ) -> List[Tuple[float, float, float]]:
        """Update heading angles based on path direction"""
        if len(path) < 2:
            return path
        
        result = []
        
        for i in range(len(path)):
            x, y, _ = path[i]
            
            if i == len(path) - 1:
                # Use previous segment direction
                dx = path[i][0] - path[i-1][0]
                dy = path[i][1] - path[i-1][1]
            else:
                # Use next segment direction
                dx = path[i+1][0] - path[i][0]
                dy = path[i+1][1] - path[i][1]
            
            theta = np.arctan2(dy, dx)
            result.append((x, y, theta))
        
        return result
    
    def resample(
        self,
        path: List[Tuple[float, float, float]],
        spacing: float = 0.5
    ) -> List[Tuple[float, float, float]]:
        """
        Resample path with uniform spacing
        
        Args:
            path: Original path
            spacing: Desired distance between points
            
        Returns:
            Resampled path
        """
        if len(path) < 2:
            return path
        
        result = [path[0]]
        accumulated = 0.0
        
        for i in range(1, len(path)):
            dx = path[i][0] - path[i-1][0]
            dy = path[i][1] - path[i-1][1]
            segment_length = np.sqrt(dx**2 + dy**2)
            
            if segment_length < 1e-6:
                continue
            
            while accumulated + segment_length >= spacing:
                # Interpolate point
                t = (spacing - accumulated) / segment_length
                x = path[i-1][0] + t * dx
                y = path[i-1][1] + t * dy
                theta = np.arctan2(dy, dx)
                
                result.append((x, y, theta))
                
                accumulated = 0.0
                segment_length -= (spacing - accumulated)
                dx *= (1 - t)
                dy *= (1 - t)
            
            accumulated += segment_length
        
        # Always include final point
        if result[-1] != path[-1]:
            result.append(path[-1])
        
        return result
