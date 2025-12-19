#!/usr/bin/env python3
"""
RRT* Path Planning Algorithm
Optimized for real-time autonomous vehicle navigation
"""

import numpy as np
from typing import List, Optional, Tuple
from dataclasses import dataclass, field
import time


@dataclass
class RRTConfig:
    """Configuration for RRT* planner"""
    max_iterations: int = 1000
    step_size: float = 0.5  # meters
    goal_sample_rate: float = 0.1  # probability of sampling goal
    search_radius: float = 2.0  # rewiring radius
    goal_threshold: float = 0.5  # distance to consider goal reached
    collision_check_resolution: float = 0.1  # resolution for collision checking
    max_planning_time: float = 0.5  # seconds
    min_turn_radius: float = 2.0  # minimum turning radius (Ackermann constraint)
    enable_kinematic_constraints: bool = True
    use_informed_sampling: bool = True  # Informed RRT* optimization


@dataclass
class Node:
    """RRT Tree Node"""
    x: float
    y: float
    theta: float = 0.0  # heading angle
    parent: Optional['Node'] = None
    cost: float = 0.0
    children: List['Node'] = field(default_factory=list)
    
    def position(self) -> np.ndarray:
        return np.array([self.x, self.y])


class RRTStar:
    """
    RRT* Path Planner with Kinematic Constraints
    
    Features:
    - RRT* rewiring for optimal paths
    - Informed sampling for faster convergence
    - Ackermann kinematic constraints
    - Real-time performance with timeout
    """
    
    def __init__(self, config: Optional[RRTConfig] = None):
        """
        Initialize RRT* planner
        
        Args:
            config: Planner configuration
        """
        self.config = config or RRTConfig()
        
        # Tree nodes
        self.nodes: List[Node] = []
        
        # Occupancy grid reference
        self.grid: Optional[np.ndarray] = None
        self.grid_resolution: float = 0.1
        self.grid_origin: Tuple[float, float] = (0.0, 0.0)
        self.grid_size: Tuple[int, int] = (0, 0)
        
        # Bounds
        self.x_min, self.x_max = 0.0, 20.0
        self.y_min, self.y_max = -10.0, 10.0
        
        # Best solution
        self.best_path: Optional[List[Node]] = None
        self.best_cost: float = float('inf')
    
    def set_occupancy_grid(
        self,
        grid: np.ndarray,
        resolution: float,
        origin: Tuple[float, float]
    ) -> None:
        """
        Set occupancy grid for collision checking
        
        Args:
            grid: 2D numpy array (0=free, 100=occupied, -1=unknown)
            resolution: Meters per cell
            origin: (x, y) of grid origin in world frame
        """
        self.grid = grid
        self.grid_resolution = resolution
        self.grid_origin = origin
        self.grid_size = grid.shape
        
        # Update bounds
        self.x_min = origin[0]
        self.x_max = origin[0] + grid.shape[0] * resolution
        self.y_min = origin[1]
        self.y_max = origin[1] + grid.shape[1] * resolution
    
    def plan(
        self,
        start: Tuple[float, float, float],
        goal: Tuple[float, float, float]
    ) -> Optional[List[Tuple[float, float, float]]]:
        """
        Plan path from start to goal
        
        Args:
            start: (x, y, theta) start pose
            goal: (x, y, theta) goal pose
            
        Returns:
            List of (x, y, theta) waypoints or None if no path found
        """
        start_time = time.perf_counter()
        
        # Initialize tree with start node
        start_node = Node(x=start[0], y=start[1], theta=start[2], cost=0.0)
        self.nodes = [start_node]
        
        goal_node = Node(x=goal[0], y=goal[1], theta=goal[2])
        
        self.best_path = None
        self.best_cost = float('inf')
        
        # Informed RRT* ellipse parameters
        c_best = float('inf')
        c_min = self._distance(start_node.position(), goal_node.position())
        
        for iteration in range(self.config.max_iterations):
            # Check timeout
            elapsed = time.perf_counter() - start_time
            if elapsed > self.config.max_planning_time:
                break
            
            # Sample random point
            if self.config.use_informed_sampling and c_best < float('inf'):
                sample = self._informed_sample(start_node, goal_node, c_best, c_min)
            else:
                sample = self._sample(goal_node)
            
            # Find nearest node
            nearest = self._nearest(sample)
            
            # Steer towards sample
            new_node = self._steer(nearest, sample)
            
            if new_node is None:
                continue
            
            # Check collision
            if not self._is_collision_free(nearest, new_node):
                continue
            
            # Find near nodes for rewiring
            near_nodes = self._near(new_node)
            
            # Choose best parent
            best_parent = nearest
            min_cost = nearest.cost + self._cost(nearest, new_node)
            
            for near in near_nodes:
                if self._is_collision_free(near, new_node):
                    cost = near.cost + self._cost(near, new_node)
                    if cost < min_cost:
                        best_parent = near
                        min_cost = cost
            
            # Add node to tree
            new_node.parent = best_parent
            new_node.cost = min_cost
            best_parent.children.append(new_node)
            self.nodes.append(new_node)
            
            # Rewire tree
            for near in near_nodes:
                if near == best_parent:
                    continue
                
                if self._is_collision_free(new_node, near):
                    cost = new_node.cost + self._cost(new_node, near)
                    if cost < near.cost:
                        # Rewire
                        if near.parent:
                            near.parent.children.remove(near)
                        near.parent = new_node
                        near.cost = cost
                        new_node.children.append(near)
                        self._propagate_cost(near)
            
            # Check if goal reached
            if self._distance(new_node.position(), goal_node.position()) < self.config.goal_threshold:
                total_cost = new_node.cost + self._cost(new_node, goal_node)
                if total_cost < self.best_cost:
                    goal_node.parent = new_node
                    goal_node.cost = total_cost
                    self.best_cost = total_cost
                    c_best = total_cost
                    self.best_path = self._extract_path(goal_node)
        
        if self.best_path:
            return [(n.x, n.y, n.theta) for n in self.best_path]
        
        return None
    
    def _sample(self, goal: Node) -> np.ndarray:
        """Sample random point in configuration space"""
        if np.random.random() < self.config.goal_sample_rate:
            return goal.position()
        
        x = np.random.uniform(self.x_min, self.x_max)
        y = np.random.uniform(self.y_min, self.y_max)
        
        return np.array([x, y])
    
    def _informed_sample(
        self,
        start: Node,
        goal: Node,
        c_best: float,
        c_min: float
    ) -> np.ndarray:
        """Sample from informed ellipse"""
        if c_best >= float('inf'):
            return self._sample(goal)
        
        # Ellipse parameters
        c_best = max(c_best, c_min + 1e-6)
        a = c_best / 2.0
        b = np.sqrt(c_best**2 - c_min**2) / 2.0
        
        # Center of ellipse
        center = (start.position() + goal.position()) / 2.0
        
        # Rotation angle
        d = goal.position() - start.position()
        angle = np.arctan2(d[1], d[0])
        
        # Sample in unit circle and transform
        r = np.sqrt(np.random.random())
        theta = np.random.uniform(0, 2 * np.pi)
        
        x_unit = r * np.cos(theta)
        y_unit = r * np.sin(theta)
        
        # Scale and rotate
        x = a * x_unit * np.cos(angle) - b * y_unit * np.sin(angle) + center[0]
        y = a * x_unit * np.sin(angle) + b * y_unit * np.cos(angle) + center[1]
        
        # Clamp to bounds
        x = np.clip(x, self.x_min, self.x_max)
        y = np.clip(y, self.y_min, self.y_max)
        
        return np.array([x, y])
    
    def _nearest(self, point: np.ndarray) -> Node:
        """Find nearest node to point"""
        min_dist = float('inf')
        nearest = self.nodes[0]
        
        for node in self.nodes:
            dist = self._distance(node.position(), point)
            if dist < min_dist:
                min_dist = dist
                nearest = node
        
        return nearest
    
    def _near(self, node: Node) -> List[Node]:
        """Find all nodes within search radius"""
        n = len(self.nodes)
        radius = min(
            self.config.search_radius * np.sqrt(np.log(n + 1) / (n + 1)),
            self.config.step_size * 2
        )
        
        near_nodes = []
        for other in self.nodes:
            if self._distance(other.position(), node.position()) <= radius:
                near_nodes.append(other)
        
        return near_nodes
    
    def _steer(self, from_node: Node, to_point: np.ndarray) -> Optional[Node]:
        """Steer from node towards point with kinematic constraints"""
        direction = to_point - from_node.position()
        distance = np.linalg.norm(direction)
        
        if distance < 1e-6:
            return None
        
        # Limit step size
        if distance > self.config.step_size:
            direction = direction / distance * self.config.step_size
            distance = self.config.step_size
        
        new_pos = from_node.position() + direction
        
        # Calculate heading
        new_theta = np.arctan2(direction[1], direction[0])
        
        # Check kinematic constraints
        if self.config.enable_kinematic_constraints:
            theta_diff = self._normalize_angle(new_theta - from_node.theta)
            max_theta = distance / self.config.min_turn_radius
            
            if abs(theta_diff) > max_theta:
                # Limit steering angle
                new_theta = from_node.theta + np.sign(theta_diff) * max_theta
                new_theta = self._normalize_angle(new_theta)
                
                # Recalculate position
                new_pos = from_node.position() + distance * np.array([
                    np.cos(new_theta), np.sin(new_theta)
                ])
        
        return Node(x=new_pos[0], y=new_pos[1], theta=new_theta)
    
    def _is_collision_free(self, from_node: Node, to_node: Node) -> bool:
        """Check if path between nodes is collision-free"""
        if self.grid is None:
            return True
        
        # Check intermediate points
        distance = self._distance(from_node.position(), to_node.position())
        n_checks = max(2, int(distance / self.config.collision_check_resolution))
        
        for i in range(n_checks + 1):
            t = i / n_checks
            x = from_node.x + t * (to_node.x - from_node.x)
            y = from_node.y + t * (to_node.y - from_node.y)
            
            if not self._is_point_free(x, y):
                return False
        
        return True
    
    def _is_point_free(self, x: float, y: float) -> bool:
        """Check if point is in free space"""
        if self.grid is None:
            return True
        
        # Convert to grid coordinates
        row = int((x - self.grid_origin[0]) / self.grid_resolution)
        col = int((y - self.grid_origin[1]) / self.grid_resolution)
        
        # Check bounds
        if row < 0 or row >= self.grid_size[0]:
            return False
        if col < 0 or col >= self.grid_size[1]:
            return False
        
        # Check occupancy (occupied = 100, threshold at 50)
        return self.grid[row, col] < 50
    
    def _distance(self, p1: np.ndarray, p2: np.ndarray) -> float:
        """Euclidean distance between points"""
        return np.linalg.norm(p1 - p2)
    
    def _cost(self, from_node: Node, to_node: Node) -> float:
        """Cost between two nodes (Euclidean distance)"""
        return self._distance(from_node.position(), to_node.position())
    
    def _propagate_cost(self, node: Node) -> None:
        """Propagate cost update to children"""
        for child in node.children:
            child.cost = node.cost + self._cost(node, child)
            self._propagate_cost(child)
    
    def _extract_path(self, goal: Node) -> List[Node]:
        """Extract path from goal to start"""
        path = []
        node = goal
        
        while node is not None:
            path.append(node)
            node = node.parent
        
        return list(reversed(path))
    
    def _normalize_angle(self, angle: float) -> float:
        """Normalize angle to [-pi, pi]"""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle
    
    def get_tree_edges(self) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
        """Get all edges in the tree for visualization"""
        edges = []
        for node in self.nodes:
            if node.parent:
                edges.append((
                    (node.parent.x, node.parent.y),
                    (node.x, node.y)
                ))
        return edges
