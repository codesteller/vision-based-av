#!/usr/bin/env python3
"""
Occupancy Grid Generator
Creates 2D occupancy grid from depth and perception data
"""

import numpy as np
import cv2
from typing import Tuple, Optional, List
from dataclasses import dataclass


@dataclass
class GridConfig:
    """Configuration for occupancy grid"""
    resolution: float = 0.1  # meters per cell
    width: float = 20.0  # grid width in meters
    height: float = 20.0  # grid height in meters
    origin_x: float = 0.0  # origin x in meters (relative to robot)
    origin_y: float = -10.0  # origin y in meters (center of grid width)
    free_threshold: float = 0.3
    occupied_threshold: float = 0.7
    unknown_value: int = -1
    free_value: int = 0
    occupied_value: int = 100
    
    @property
    def grid_width(self) -> int:
        return int(self.width / self.resolution)
    
    @property
    def grid_height(self) -> int:
        return int(self.height / self.resolution)


class OccupancyGridGenerator:
    """
    Generates 2D occupancy grid from various perception inputs
    
    Supports:
    - Depth image projection
    - Detection bounding boxes
    - Drivable area masks
    - Point cloud projection
    """
    
    def __init__(self, config: Optional[GridConfig] = None):
        """
        Initialize grid generator
        
        Args:
            config: Grid configuration
        """
        self.config = config or GridConfig()
        
        # Initialize empty grid
        self.grid = np.full(
            (self.config.grid_height, self.config.grid_width),
            self.config.unknown_value,
            dtype=np.int8
        )
        
        # Probability grid for Bayesian updates
        self.log_odds = np.zeros(
            (self.config.grid_height, self.config.grid_width),
            dtype=np.float32
        )
        
        # Camera intrinsics (set via set_camera_intrinsics)
        self.fx = 640.0
        self.fy = 640.0
        self.cx = 320.0
        self.cy = 240.0
    
    def set_camera_intrinsics(self, fx: float, fy: float, cx: float, cy: float) -> None:
        """Set camera intrinsic parameters"""
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
    
    def reset(self) -> None:
        """Reset grid to unknown state"""
        self.grid.fill(self.config.unknown_value)
        self.log_odds.fill(0.0)
    
    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        """
        Convert world coordinates to grid indices
        
        Args:
            x: World x (forward from robot)
            y: World y (left from robot)
            
        Returns:
            (row, col) grid indices
        """
        # Grid row: x maps to row (forward is down in grid)
        row = int((self.config.height - (x - self.config.origin_x)) / self.config.resolution)
        # Grid col: y maps to column
        col = int((y - self.config.origin_y) / self.config.resolution)
        
        # Clamp to grid bounds
        row = max(0, min(self.config.grid_height - 1, row))
        col = max(0, min(self.config.grid_width - 1, col))
        
        return row, col
    
    def grid_to_world(self, row: int, col: int) -> Tuple[float, float]:
        """
        Convert grid indices to world coordinates
        
        Returns:
            (x, y) world coordinates
        """
        x = self.config.height - (row * self.config.resolution) + self.config.origin_x
        y = (col * self.config.resolution) + self.config.origin_y
        return x, y
    
    def update_from_depth(
        self,
        depth_image: np.ndarray,
        max_range: float = 10.0,
        min_range: float = 0.3,
        subsample: int = 4
    ) -> None:
        """
        Update occupancy grid from depth image
        
        Args:
            depth_image: Depth image in meters (H, W)
            max_range: Maximum range to consider
            min_range: Minimum range to consider
            subsample: Subsampling factor for speed
        """
        h, w = depth_image.shape[:2]
        
        # Process subsampled pixels
        for v in range(0, h, subsample):
            for u in range(0, w, subsample):
                z = depth_image[v, u]
                
                if z < min_range or z > max_range or np.isnan(z):
                    continue
                
                # Project to 3D (camera frame)
                x = (u - self.cx) * z / self.fx
                y = (v - self.cy) * z / self.fy
                
                # Camera to robot frame (assuming camera forward = robot forward)
                # Robot X = Camera Z (forward)
                # Robot Y = -Camera X (left)
                world_x = z
                world_y = -x
                
                # Update grid cell
                row, col = self.world_to_grid(world_x, world_y)
                
                if 0 <= row < self.config.grid_height and 0 <= col < self.config.grid_width:
                    # Mark as occupied
                    self._update_cell(row, col, occupied=True)
                    
                    # Mark ray as free (simple ray casting)
                    self._mark_ray_free(row, col)
    
    def update_from_drivable_mask(
        self,
        drivable_mask: np.ndarray,
        depth_image: np.ndarray,
        max_range: float = 10.0,
        subsample: int = 8
    ) -> None:
        """
        Update grid using drivable area mask and depth
        
        Args:
            drivable_mask: Binary mask (255 = drivable)
            depth_image: Corresponding depth image
            max_range: Maximum range to consider
            subsample: Subsampling factor
        """
        h, w = drivable_mask.shape[:2]
        
        for v in range(0, h, subsample):
            for u in range(0, w, subsample):
                z = depth_image[v, u]
                
                if z < 0.3 or z > max_range or np.isnan(z):
                    continue
                
                # Project to world
                x = (u - self.cx) * z / self.fx
                world_x = z
                world_y = -x
                
                row, col = self.world_to_grid(world_x, world_y)
                
                if 0 <= row < self.config.grid_height and 0 <= col < self.config.grid_width:
                    is_drivable = drivable_mask[v, u] > 127
                    self._update_cell(row, col, occupied=not is_drivable)
    
    def update_from_detections(
        self,
        detections: List[Tuple[float, float, float, float]],
        inflation_radius: float = 0.5
    ) -> None:
        """
        Update grid from 3D object detections
        
        Args:
            detections: List of (x, y, z, size) tuples in robot frame
            inflation_radius: Radius to inflate obstacles
        """
        cells_to_inflate = int(inflation_radius / self.config.resolution)
        
        for det in detections:
            x, y, z, size = det
            
            row, col = self.world_to_grid(x, y)
            
            # Inflate obstacle
            for dr in range(-cells_to_inflate, cells_to_inflate + 1):
                for dc in range(-cells_to_inflate, cells_to_inflate + 1):
                    r, c = row + dr, col + dc
                    if 0 <= r < self.config.grid_height and 0 <= c < self.config.grid_width:
                        # Check if within inflation radius
                        dist = np.sqrt(dr**2 + dc**2) * self.config.resolution
                        if dist <= inflation_radius:
                            self._update_cell(r, c, occupied=True, weight=2.0)
    
    def _update_cell(self, row: int, col: int, occupied: bool, weight: float = 1.0) -> None:
        """
        Update single cell using log-odds Bayesian update
        
        Args:
            row, col: Grid indices
            occupied: Whether observation indicates occupied
            weight: Weight for this observation
        """
        # Log-odds update values
        l_occ = 0.85 * weight  # Log-odds for occupied
        l_free = -0.4 * weight  # Log-odds for free
        
        if occupied:
            self.log_odds[row, col] += l_occ
        else:
            self.log_odds[row, col] += l_free
        
        # Clamp log-odds
        self.log_odds[row, col] = np.clip(self.log_odds[row, col], -10.0, 10.0)
        
        # Convert to probability
        prob = 1.0 / (1.0 + np.exp(-self.log_odds[row, col]))
        
        # Update grid value
        if prob > self.config.occupied_threshold:
            self.grid[row, col] = self.config.occupied_value
        elif prob < self.config.free_threshold:
            self.grid[row, col] = self.config.free_value
        else:
            self.grid[row, col] = int(prob * 100)
    
    def _mark_ray_free(self, end_row: int, end_col: int) -> None:
        """
        Mark cells along ray from robot to endpoint as free
        Uses Bresenham's line algorithm
        """
        # Robot position in grid (bottom center)
        start_row = self.config.grid_height - 1
        start_col = self.config.grid_width // 2
        
        # Bresenham's line
        dr = abs(end_row - start_row)
        dc = abs(end_col - start_col)
        
        sr = 1 if start_row < end_row else -1
        sc = 1 if start_col < end_col else -1
        
        err = dr - dc
        
        r, c = start_row, start_col
        
        while True:
            if (r, c) == (end_row, end_col):
                break
            
            # Mark as free (but don't override strong occupied)
            if self.grid[r, c] != self.config.occupied_value:
                self._update_cell(r, c, occupied=False, weight=0.5)
            
            e2 = 2 * err
            if e2 > -dc:
                err -= dc
                r += sr
            if e2 < dr:
                err += dr
                c += sc
    
    def get_grid(self) -> np.ndarray:
        """Get current occupancy grid"""
        return self.grid.copy()
    
    def get_probability_grid(self) -> np.ndarray:
        """Get probability grid (0.0 to 1.0)"""
        return 1.0 / (1.0 + np.exp(-self.log_odds))
    
    def visualize(self, robot_pos: Optional[Tuple[int, int]] = None) -> np.ndarray:
        """
        Create visualization of occupancy grid
        
        Returns:
            BGR image visualization
        """
        # Create colored visualization
        vis = np.zeros((self.config.grid_height, self.config.grid_width, 3), dtype=np.uint8)
        
        # Unknown = gray
        vis[self.grid == self.config.unknown_value] = [128, 128, 128]
        
        # Free = white
        vis[self.grid == self.config.free_value] = [255, 255, 255]
        
        # Occupied = black
        vis[self.grid == self.config.occupied_value] = [0, 0, 0]
        
        # Intermediate values = gradient
        intermediate = (self.grid > self.config.free_value) & (self.grid < self.config.occupied_value)
        vis[intermediate] = 255 - (self.grid[intermediate, np.newaxis] * 2.55).astype(np.uint8)
        
        # Draw robot position
        if robot_pos is None:
            robot_pos = (self.config.grid_height - 5, self.config.grid_width // 2)
        
        cv2.circle(vis, (robot_pos[1], robot_pos[0]), 5, (0, 255, 0), -1)
        
        # Flip for visualization (forward = up)
        vis = cv2.flip(vis, 0)
        
        return vis
