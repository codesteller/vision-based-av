#!/usr/bin/env python3
"""
Grid Fusion
Fuses multiple perception sources into unified occupancy grid
"""

import numpy as np
from typing import Dict, Optional, List
from dataclasses import dataclass
from enum import Enum


class SourceType(Enum):
    """Types of perception sources"""
    DEPTH = "depth"
    DRIVABLE = "drivable"
    DETECTION = "detection"
    LIDAR = "lidar"


@dataclass
class SourceConfig:
    """Configuration for a perception source"""
    source_type: SourceType
    weight: float = 1.0
    max_range: float = 10.0
    enabled: bool = True


class GridFusion:
    """
    Fuses multiple perception sources into a single occupancy grid
    
    Uses weighted Bayesian update for combining evidence from
    different sensors and perception algorithms.
    """
    
    def __init__(self):
        """Initialize grid fusion"""
        self.sources: Dict[str, SourceConfig] = {}
        self.source_grids: Dict[str, np.ndarray] = {}
        
        # Default source configurations
        self.add_source("depth", SourceType.DEPTH, weight=1.0)
        self.add_source("drivable", SourceType.DRIVABLE, weight=1.5)
        self.add_source("detection", SourceType.DETECTION, weight=2.0)
    
    def add_source(
        self,
        name: str,
        source_type: SourceType,
        weight: float = 1.0,
        max_range: float = 10.0
    ) -> None:
        """
        Add a perception source
        
        Args:
            name: Unique name for source
            source_type: Type of source
            weight: Weight for fusion
            max_range: Maximum range for this source
        """
        self.sources[name] = SourceConfig(
            source_type=source_type,
            weight=weight,
            max_range=max_range
        )
    
    def update_source_grid(self, name: str, grid: np.ndarray) -> None:
        """
        Update grid from a specific source
        
        Args:
            name: Source name
            grid: Occupancy grid from source
        """
        if name in self.sources and self.sources[name].enabled:
            self.source_grids[name] = grid.copy()
    
    def fuse(self, grid_shape: tuple) -> np.ndarray:
        """
        Fuse all source grids into unified grid
        
        Args:
            grid_shape: Shape of output grid
            
        Returns:
            Fused occupancy grid
        """
        # Initialize with unknown
        fused_log_odds = np.zeros(grid_shape, dtype=np.float32)
        
        for name, config in self.sources.items():
            if name not in self.source_grids or not config.enabled:
                continue
            
            source_grid = self.source_grids[name]
            
            # Resize if needed
            if source_grid.shape != grid_shape:
                import cv2
                source_grid = cv2.resize(
                    source_grid.astype(np.float32),
                    (grid_shape[1], grid_shape[0]),
                    interpolation=cv2.INTER_NEAREST
                ).astype(np.int8)
            
            # Convert to log-odds and apply weight
            # Occupied (100) -> positive, Free (0) -> negative
            normalized = (source_grid.astype(np.float32) - 50) / 50.0
            weighted = normalized * config.weight
            
            # Only update known cells
            known = source_grid >= 0
            fused_log_odds[known] += weighted[known]
        
        # Convert back to occupancy values
        fused_log_odds = np.clip(fused_log_odds, -10.0, 10.0)
        prob = 1.0 / (1.0 + np.exp(-fused_log_odds))
        
        # Convert to 0-100 scale
        fused_grid = (prob * 100).astype(np.int8)
        
        # Mark highly uncertain as unknown
        uncertain = np.abs(fused_log_odds) < 0.1
        fused_grid[uncertain] = -1
        
        return fused_grid
    
    def get_confidence_map(self, grid_shape: tuple) -> np.ndarray:
        """
        Get confidence map based on source agreement
        
        Returns:
            Confidence values (0.0 to 1.0)
        """
        if not self.source_grids:
            return np.zeros(grid_shape, dtype=np.float32)
        
        # Count agreeing sources
        agreement = np.zeros(grid_shape, dtype=np.float32)
        count = np.zeros(grid_shape, dtype=np.float32)
        
        grids = list(self.source_grids.values())
        
        if len(grids) < 2:
            return np.ones(grid_shape, dtype=np.float32) * 0.5
        
        # Compare all pairs
        for i, g1 in enumerate(grids):
            for g2 in grids[i+1:]:
                # Resize if needed
                if g1.shape != grid_shape:
                    import cv2
                    g1 = cv2.resize(g1.astype(np.float32), (grid_shape[1], grid_shape[0])).astype(np.int8)
                if g2.shape != grid_shape:
                    import cv2
                    g2 = cv2.resize(g2.astype(np.float32), (grid_shape[1], grid_shape[0])).astype(np.int8)
                
                # Check agreement (both occupied or both free)
                both_known = (g1 >= 0) & (g2 >= 0)
                agree = ((g1 > 50) == (g2 > 50)) & both_known
                
                agreement[agree] += 1
                count[both_known] += 1
        
        # Normalize
        count[count == 0] = 1
        confidence = agreement / count
        
        return confidence
    
    def set_source_enabled(self, name: str, enabled: bool) -> None:
        """Enable or disable a source"""
        if name in self.sources:
            self.sources[name].enabled = enabled
    
    def set_source_weight(self, name: str, weight: float) -> None:
        """Update weight for a source"""
        if name in self.sources:
            self.sources[name].weight = weight
