#!/usr/bin/env python3
"""
RRT* Path Planner ROS2 Node
Real-time path planning for autonomous vehicles
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header, ColorRGBA
import numpy as np
from typing import Optional, Tuple

try:
    from rrt_planner.rrt_star import RRTStar, RRTConfig
    from rrt_planner.path_smoother import PathSmoother, SmoothingConfig
except ImportError:
    import sys
    import os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
    from rrt_planner.rrt_star import RRTStar, RRTConfig
    from rrt_planner.path_smoother import PathSmoother, SmoothingConfig


class RRTPlannerNode(Node):
    """
    ROS2 Node for RRT* Path Planning
    
    Subscribes:
        /occupancy_grid: nav_msgs/OccupancyGrid
        /goal_pose: geometry_msgs/PoseStamped
    
    Publishes:
        /planned_path: nav_msgs/Path
        /planned_path/markers: visualization_msgs/MarkerArray
        /rrt_tree: visualization_msgs/MarkerArray (for debugging)
    """
    
    def __init__(self):
        super().__init__('rrt_planner_node')
        
        # Declare parameters
        self.declare_parameter('max_iterations', 1000)
        self.declare_parameter('step_size', 0.5)
        self.declare_parameter('goal_sample_rate', 0.1)
        self.declare_parameter('search_radius', 2.0)
        self.declare_parameter('goal_threshold', 0.5)
        self.declare_parameter('max_planning_time', 0.5)
        self.declare_parameter('min_turn_radius', 2.0)
        self.declare_parameter('enable_kinematic_constraints', True)
        self.declare_parameter('use_informed_sampling', True)
        self.declare_parameter('smoothing_method', 'both')
        self.declare_parameter('path_spacing', 0.5)
        self.declare_parameter('replan_rate', 5.0)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('lookahead_distance', 5.0)
        self.declare_parameter('publish_tree', False)
        
        # Get parameters
        rrt_config = RRTConfig(
            max_iterations=self.get_parameter('max_iterations').value,
            step_size=self.get_parameter('step_size').value,
            goal_sample_rate=self.get_parameter('goal_sample_rate').value,
            search_radius=self.get_parameter('search_radius').value,
            goal_threshold=self.get_parameter('goal_threshold').value,
            max_planning_time=self.get_parameter('max_planning_time').value,
            min_turn_radius=self.get_parameter('min_turn_radius').value,
            enable_kinematic_constraints=self.get_parameter('enable_kinematic_constraints').value,
            use_informed_sampling=self.get_parameter('use_informed_sampling').value,
        )
        
        self.smoothing_method = self.get_parameter('smoothing_method').value
        self.path_spacing = self.get_parameter('path_spacing').value
        replan_rate = self.get_parameter('replan_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.lookahead = self.get_parameter('lookahead_distance').value
        self.publish_tree = self.get_parameter('publish_tree').value
        
        # QoS profiles
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        default_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Publishers
        self.path_pub = self.create_publisher(Path, '/planned_path', default_qos)
        self.path_marker_pub = self.create_publisher(
            MarkerArray, '/planned_path/markers', default_qos
        )
        
        if self.publish_tree:
            self.tree_pub = self.create_publisher(
                MarkerArray, '/rrt_tree', default_qos
            )
        
        # Initialize planner
        self.planner = RRTStar(rrt_config)
        self.smoother = PathSmoother(SmoothingConfig())
        
        # Set collision checker for smoother
        self.smoother.set_collision_checker(self._check_segment)
        
        # State
        self.current_grid: Optional[OccupancyGrid] = None
        self.current_goal: Optional[PoseStamped] = None
        self.current_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # Robot at origin
        
        # Subscribers
        self.grid_sub = self.create_subscription(
            OccupancyGrid,
            '/occupancy_grid',
            self.grid_callback,
            map_qos
        )
        
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            default_qos
        )
        
        # Planning timer
        self.plan_timer = self.create_timer(1.0 / replan_rate, self.planning_callback)
        
        self.get_logger().info('RRT* Planner Node initialized')
        self.get_logger().info(f'  Max iterations: {rrt_config.max_iterations}')
        self.get_logger().info(f'  Planning time: {rrt_config.max_planning_time}s')
    
    def grid_callback(self, msg: OccupancyGrid) -> None:
        """Handle incoming occupancy grid"""
        self.current_grid = msg
        
        # Convert to numpy array
        grid = np.array(msg.data, dtype=np.int8).reshape(
            (msg.info.height, msg.info.width)
        )
        
        # Update planner
        self.planner.set_occupancy_grid(
            grid,
            msg.info.resolution,
            (msg.info.origin.position.x, msg.info.origin.position.y)
        )
    
    def goal_callback(self, msg: PoseStamped) -> None:
        """Handle incoming goal pose"""
        self.current_goal = msg
        self.get_logger().info(
            f'New goal: ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})'
        )
    
    def planning_callback(self) -> None:
        """Periodic planning callback"""
        if self.current_grid is None:
            return
        
        # Determine goal
        if self.current_goal is not None:
            goal = (
                self.current_goal.pose.position.x,
                self.current_goal.pose.position.y,
                self._quaternion_to_yaw(self.current_goal.pose.orientation)
            )
        else:
            # Default: lookahead point straight ahead
            goal = (self.lookahead, 0.0, 0.0)
        
        # Plan path
        start = self.current_pose
        
        path = self.planner.plan(start, goal)
        
        if path is None:
            self.get_logger().debug('No path found')
            return
        
        # Smooth path
        if self.smoothing_method != 'none':
            path = self.smoother.smooth(path, method=self.smoothing_method)
        
        # Resample
        path = self.smoother.resample(path, self.path_spacing)
        
        # Publish
        self._publish_path(path)
        
        if self.publish_tree:
            self._publish_tree()
    
    def _publish_path(self, path: list) -> None:
        """Publish planned path"""
        # Create Path message
        msg = Path()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        
        for x, y, theta in path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            
            # Convert theta to quaternion
            pose.pose.orientation.z = np.sin(theta / 2)
            pose.pose.orientation.w = np.cos(theta / 2)
            
            msg.poses.append(pose)
        
        self.path_pub.publish(msg)
        
        # Create visualization markers
        markers = MarkerArray()
        
        # Path line
        line_marker = Marker()
        line_marker.header = msg.header
        line_marker.ns = "path"
        line_marker.id = 0
        line_marker.type = Marker.LINE_STRIP
        line_marker.action = Marker.ADD
        line_marker.scale.x = 0.2
        line_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
        
        for x, y, _ in path:
            line_marker.points.append(Point(x=x, y=y, z=0.1))
        
        markers.markers.append(line_marker)
        
        # Goal marker
        if len(path) > 0:
            goal_marker = Marker()
            goal_marker.header = msg.header
            goal_marker.ns = "goal"
            goal_marker.id = 0
            goal_marker.type = Marker.SPHERE
            goal_marker.action = Marker.ADD
            goal_marker.pose.position.x = path[-1][0]
            goal_marker.pose.position.y = path[-1][1]
            goal_marker.pose.position.z = 0.2
            goal_marker.scale.x = 0.5
            goal_marker.scale.y = 0.5
            goal_marker.scale.z = 0.5
            goal_marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
            markers.markers.append(goal_marker)
        
        self.path_marker_pub.publish(markers)
    
    def _publish_tree(self) -> None:
        """Publish RRT tree for visualization"""
        edges = self.planner.get_tree_edges()
        
        markers = MarkerArray()
        
        # Tree edges
        tree_marker = Marker()
        tree_marker.header.stamp = self.get_clock().now().to_msg()
        tree_marker.header.frame_id = self.frame_id
        tree_marker.ns = "tree"
        tree_marker.id = 0
        tree_marker.type = Marker.LINE_LIST
        tree_marker.action = Marker.ADD
        tree_marker.scale.x = 0.05
        tree_marker.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.5)
        
        for (x1, y1), (x2, y2) in edges:
            tree_marker.points.append(Point(x=x1, y=y1, z=0.05))
            tree_marker.points.append(Point(x=x2, y=y2, z=0.05))
        
        markers.markers.append(tree_marker)
        self.tree_pub.publish(markers)
    
    def _check_segment(self, x1: float, y1: float, x2: float, y2: float) -> bool:
        """Check if line segment is collision-free"""
        # Use planner's collision checker
        from rrt_planner.rrt_star import Node
        n1 = Node(x=x1, y=y1)
        n2 = Node(x=x2, y=y2)
        return self.planner._is_collision_free(n1, n2)
    
    def _quaternion_to_yaw(self, q) -> float:
        """Convert quaternion to yaw angle"""
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return np.arctan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = RRTPlannerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
