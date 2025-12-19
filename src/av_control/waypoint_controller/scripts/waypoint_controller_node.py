#!/usr/bin/env python3
"""
Waypoint Controller ROS2 Node
Pure Pursuit + PID control for path following with DBW output
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Header, Float32
from adas_interfaces.msg import SteeringCommand, ThrottleCommand, BrakeCommand

import numpy as np
from typing import Optional, List, Tuple

try:
    from waypoint_controller.pure_pursuit import PurePursuitController, PurePursuitConfig
    from waypoint_controller.speed_controller import SpeedController, SpeedControllerConfig
except ImportError:
    import sys
    import os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
    from waypoint_controller.pure_pursuit import PurePursuitController, PurePursuitConfig
    from waypoint_controller.speed_controller import SpeedController, SpeedControllerConfig


class WaypointControllerNode(Node):
    """
    ROS2 Node for Waypoint Following Control
    
    Subscribes:
        /planned_path: nav_msgs/Path
        /odom: nav_msgs/Odometry (vehicle state)
    
    Publishes:
        /dbw/steering_cmd: adas_interfaces/SteeringCommand
        /dbw/throttle_cmd: adas_interfaces/ThrottleCommand
        /dbw/brake_cmd: adas_interfaces/BrakeCommand
        /cmd_vel: geometry_msgs/Twist (for simulation)
        /control/cross_track_error: std_msgs/Float32
    """
    
    def __init__(self):
        super().__init__('waypoint_controller_node')
        
        # Declare parameters
        # Pure Pursuit
        self.declare_parameter('lookahead_distance', 2.0)
        self.declare_parameter('min_lookahead', 1.0)
        self.declare_parameter('max_lookahead', 5.0)
        self.declare_parameter('lookahead_gain', 0.3)
        self.declare_parameter('wheelbase', 2.5)
        self.declare_parameter('max_steering_angle', 0.5)
        
        # Speed control
        self.declare_parameter('speed_kp', 0.5)
        self.declare_parameter('speed_ki', 0.1)
        self.declare_parameter('speed_kd', 0.05)
        self.declare_parameter('max_speed', 10.0)
        self.declare_parameter('target_speed', 5.0)
        self.declare_parameter('max_throttle', 0.8)
        self.declare_parameter('max_brake', 0.8)
        
        # Control settings
        self.declare_parameter('control_rate', 50.0)
        self.declare_parameter('enable_dbw', True)
        self.declare_parameter('publish_cmd_vel', True)
        self.declare_parameter('frame_id', 'base_link')
        
        # Get parameters
        pp_config = PurePursuitConfig(
            lookahead_distance=self.get_parameter('lookahead_distance').value,
            min_lookahead=self.get_parameter('min_lookahead').value,
            max_lookahead=self.get_parameter('max_lookahead').value,
            lookahead_gain=self.get_parameter('lookahead_gain').value,
            wheelbase=self.get_parameter('wheelbase').value,
            max_steering_angle=self.get_parameter('max_steering_angle').value,
        )
        
        sc_config = SpeedControllerConfig(
            speed_kp=self.get_parameter('speed_kp').value,
            speed_ki=self.get_parameter('speed_ki').value,
            speed_kd=self.get_parameter('speed_kd').value,
            max_speed=self.get_parameter('max_speed').value,
            max_throttle=self.get_parameter('max_throttle').value,
            max_brake=self.get_parameter('max_brake').value,
        )
        
        self.target_speed = self.get_parameter('target_speed').value
        control_rate = self.get_parameter('control_rate').value
        self.enable_dbw = self.get_parameter('enable_dbw').value
        self.publish_cmd_vel = self.get_parameter('publish_cmd_vel').value
        self.frame_id = self.get_parameter('frame_id').value
        
        # QoS profiles
        default_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Publishers
        if self.enable_dbw:
            self.steering_pub = self.create_publisher(
                SteeringCommand, '/dbw/steering_cmd', default_qos
            )
            self.throttle_pub = self.create_publisher(
                ThrottleCommand, '/dbw/throttle_cmd', default_qos
            )
            self.brake_pub = self.create_publisher(
                BrakeCommand, '/dbw/brake_cmd', default_qos
            )
        
        if self.publish_cmd_vel:
            self.cmd_vel_pub = self.create_publisher(
                Twist, '/cmd_vel', default_qos
            )
        
        self.cte_pub = self.create_publisher(
            Float32, '/control/cross_track_error', default_qos
        )
        
        # Initialize controllers
        self.lateral_controller = PurePursuitController(pp_config)
        self.speed_controller = SpeedController(sc_config)
        self.speed_controller.set_target_speed(self.target_speed)
        
        # State
        self.current_path: Optional[List[Tuple[float, float, float]]] = None
        self.current_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.current_speed: float = 0.0
        self.control_enabled: bool = True
        
        # Subscribers
        self.path_sub = self.create_subscription(
            Path, '/planned_path', self.path_callback, default_qos
        )
        
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, default_qos
        )
        
        # Control timer
        self.dt = 1.0 / control_rate
        self.control_timer = self.create_timer(self.dt, self.control_callback)
        
        self.get_logger().info('Waypoint Controller Node initialized')
        self.get_logger().info(f'  Control rate: {control_rate} Hz')
        self.get_logger().info(f'  Target speed: {self.target_speed} m/s')
    
    def path_callback(self, msg: Path) -> None:
        """Handle incoming path"""
        if len(msg.poses) < 2:
            self.current_path = None
            return
        
        # Convert to list of tuples
        path = []
        for pose in msg.poses:
            x = pose.pose.position.x
            y = pose.pose.position.y
            theta = self._quaternion_to_yaw(pose.pose.orientation)
            path.append((x, y, theta))
        
        self.current_path = path
        
        # Reset controller for new path
        self.lateral_controller.reset()
    
    def odom_callback(self, msg: Odometry) -> None:
        """Handle odometry update"""
        self.current_pose = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            self._quaternion_to_yaw(msg.pose.pose.orientation)
        )
        
        # Get speed from twist
        self.current_speed = np.sqrt(
            msg.twist.twist.linear.x**2 +
            msg.twist.twist.linear.y**2
        )
    
    def control_callback(self) -> None:
        """Periodic control update"""
        if not self.control_enabled or self.current_path is None:
            self._publish_zero_commands()
            return
        
        # Compute lateral control (steering)
        steering, lookahead_point = self.lateral_controller.compute_steering(
            self.current_pose,
            self.current_path,
            self.current_speed
        )
        
        # Compute cross-track error
        cte = self.lateral_controller.get_cross_track_error(
            self.current_pose, self.current_path
        )
        
        # Compute longitudinal control (throttle/brake)
        target = self.speed_controller.compute_target_speed_from_path(
            self.current_path,
            self.lateral_controller.current_waypoint_idx
        )
        
        throttle, brake = self.speed_controller.compute(
            self.current_speed,
            target_speed=target,
            dt=self.dt
        )
        
        # Publish commands
        self._publish_commands(steering, throttle, brake)
        
        # Publish cross-track error
        cte_msg = Float32()
        cte_msg.data = float(cte)
        self.cte_pub.publish(cte_msg)
    
    def _publish_commands(self, steering: float, throttle: float, brake: float) -> None:
        """Publish control commands"""
        stamp = self.get_clock().now().to_msg()
        
        if self.enable_dbw:
            # Steering command
            steer_msg = SteeringCommand()
            steer_msg.header.stamp = stamp
            steer_msg.header.frame_id = self.frame_id
            # Convert radians to appropriate scale for adas_interfaces
            # Assuming position is in degrees or normalized [-1, 1]
            steer_msg.position = steering / self.lateral_controller.config.max_steering_angle
            steer_msg.intensity = 1.0
            steer_msg.enable = True
            self.steering_pub.publish(steer_msg)
            
            # Throttle command
            throttle_msg = ThrottleCommand()
            throttle_msg.header.stamp = stamp
            throttle_msg.header.frame_id = self.frame_id
            throttle_msg.position = throttle
            throttle_msg.intensity = 1.0
            throttle_msg.enable = True
            self.throttle_pub.publish(throttle_msg)
            
            # Brake command
            brake_msg = BrakeCommand()
            brake_msg.header.stamp = stamp
            brake_msg.header.frame_id = self.frame_id
            brake_msg.position = brake
            brake_msg.intensity = 1.0
            brake_msg.enable = True
            self.brake_pub.publish(brake_msg)
        
        if self.publish_cmd_vel:
            # cmd_vel for simulation
            cmd_vel = Twist()
            cmd_vel.linear.x = self.current_speed + (throttle - brake) * self.dt * 2.0
            cmd_vel.angular.z = steering * self.current_speed / self.lateral_controller.config.wheelbase
            self.cmd_vel_pub.publish(cmd_vel)
    
    def _publish_zero_commands(self) -> None:
        """Publish zero/stop commands"""
        self._publish_commands(0.0, 0.0, 0.1)
    
    def _quaternion_to_yaw(self, q) -> float:
        """Convert quaternion to yaw angle"""
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return np.arctan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointControllerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
