#!/usr/bin/env python3
"""
DBW Emulator Node
Simulates vehicle response for testing
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from adas_interfaces.msg import SteeringCommand, ThrottleCommand, BrakeCommand
from tf2_ros import TransformBroadcaster

import numpy as np
from dataclasses import dataclass


@dataclass
class VehicleModel:
    """Simple bicycle model for vehicle dynamics"""
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    speed: float = 0.0
    steering: float = 0.0
    wheelbase: float = 2.5
    max_speed: float = 15.0
    max_acceleration: float = 3.0
    max_deceleration: float = 5.0
    max_steering: float = 0.5
    
    def update(self, throttle: float, brake: float, steering: float, dt: float) -> None:
        """Update vehicle state using bicycle model"""
        # Acceleration
        if brake > 0.01:
            accel = -brake * self.max_deceleration
        else:
            accel = throttle * self.max_acceleration
        
        # Apply drag
        drag = 0.1 * self.speed * abs(self.speed)
        accel -= drag
        
        # Update speed
        self.speed += accel * dt
        self.speed = max(0.0, min(self.max_speed, self.speed))
        
        # Update steering (with rate limit)
        max_steer_change = 0.5 * dt
        steer_diff = steering - self.steering
        if abs(steer_diff) > max_steer_change:
            self.steering += np.sign(steer_diff) * max_steer_change
        else:
            self.steering = steering
        
        self.steering = max(-self.max_steering, min(self.max_steering, self.steering))
        
        # Bicycle model kinematics
        if abs(self.speed) > 0.01:
            beta = np.arctan(0.5 * np.tan(self.steering))
            
            self.x += self.speed * np.cos(self.theta + beta) * dt
            self.y += self.speed * np.sin(self.theta + beta) * dt
            self.theta += (self.speed / self.wheelbase) * np.sin(beta) * dt
            
            # Normalize theta
            while self.theta > np.pi:
                self.theta -= 2 * np.pi
            while self.theta < -np.pi:
                self.theta += 2 * np.pi


class DBWEmulatorNode(Node):
    """
    ROS2 Node for Vehicle Simulation
    
    Subscribes:
        /dbw/steering_cmd
        /dbw/throttle_cmd
        /dbw/brake_cmd
    
    Publishes:
        /odom: nav_msgs/Odometry
        TF: base_link -> odom
    """
    
    def __init__(self):
        super().__init__('dbw_emulator_node')
        
        # Declare parameters
        self.declare_parameter('wheelbase', 2.5)
        self.declare_parameter('max_speed', 15.0)
        self.declare_parameter('update_rate', 100.0)
        self.declare_parameter('publish_tf', True)
        
        # Get parameters
        wheelbase = self.get_parameter('wheelbase').value
        max_speed = self.get_parameter('max_speed').value
        update_rate = self.get_parameter('update_rate').value
        self.publish_tf = self.get_parameter('publish_tf').value
        
        # QoS profile
        default_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Initialize vehicle model
        self.vehicle = VehicleModel(
            wheelbase=wheelbase,
            max_speed=max_speed
        )
        
        # Command state
        self.throttle_cmd = 0.0
        self.brake_cmd = 0.0
        self.steering_cmd = 0.0
        
        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/odom', default_qos)
        
        # TF broadcaster
        if self.publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)
        
        # Subscribers
        self.steering_sub = self.create_subscription(
            SteeringCommand, '/dbw/steering_cmd',
            self.steering_callback, default_qos
        )
        
        self.throttle_sub = self.create_subscription(
            ThrottleCommand, '/dbw/throttle_cmd',
            self.throttle_callback, default_qos
        )
        
        self.brake_sub = self.create_subscription(
            BrakeCommand, '/dbw/brake_cmd',
            self.brake_callback, default_qos
        )
        
        # Update timer
        self.dt = 1.0 / update_rate
        self.update_timer = self.create_timer(self.dt, self.update_callback)
        
        self.get_logger().info('DBW Emulator Node initialized')
    
    def steering_callback(self, msg: SteeringCommand) -> None:
        """Handle steering command"""
        self.steering_cmd = msg.position * self.vehicle.max_steering
    
    def throttle_callback(self, msg: ThrottleCommand) -> None:
        """Handle throttle command"""
        self.throttle_cmd = msg.position
    
    def brake_callback(self, msg: BrakeCommand) -> None:
        """Handle brake command"""
        self.brake_cmd = msg.position
    
    def update_callback(self) -> None:
        """Update vehicle simulation"""
        # Update vehicle model
        self.vehicle.update(
            self.throttle_cmd,
            self.brake_cmd,
            self.steering_cmd,
            self.dt
        )
        
        # Publish odometry
        self._publish_odometry()
        
        # Publish TF
        if self.publish_tf:
            self._publish_tf()
    
    def _publish_odometry(self) -> None:
        """Publish vehicle odometry"""
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        
        # Position
        msg.pose.pose.position.x = self.vehicle.x
        msg.pose.pose.position.y = self.vehicle.y
        msg.pose.pose.position.z = 0.0
        
        # Orientation (yaw only)
        msg.pose.pose.orientation.z = np.sin(self.vehicle.theta / 2)
        msg.pose.pose.orientation.w = np.cos(self.vehicle.theta / 2)
        
        # Velocity
        msg.twist.twist.linear.x = self.vehicle.speed
        msg.twist.twist.angular.z = (
            self.vehicle.speed * np.tan(self.vehicle.steering) / self.vehicle.wheelbase
        )
        
        self.odom_pub.publish(msg)
    
    def _publish_tf(self) -> None:
        """Publish transform"""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        
        t.transform.translation.x = self.vehicle.x
        t.transform.translation.y = self.vehicle.y
        t.transform.translation.z = 0.0
        
        t.transform.rotation.z = np.sin(self.vehicle.theta / 2)
        t.transform.rotation.w = np.cos(self.vehicle.theta / 2)
        
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = DBWEmulatorNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
