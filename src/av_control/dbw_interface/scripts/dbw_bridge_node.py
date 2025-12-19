#!/usr/bin/env python3
"""
DBW Bridge ROS2 Node
Interface between ROS2 and Drive-by-Wire ECU
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Header, Bool
from geometry_msgs.msg import Twist
from adas_interfaces.msg import (
    SystemCommand, SystemFeedback,
    SteeringCommand, ThrottleCommand, BrakeCommand,
    DioCommand, VehicleFeedback, BatteryFeedback
)

from typing import Optional

try:
    from dbw_interface.dbw_bridge import DBWBridge, DBWMessageID
    from dbw_interface.can_protocol import CANProtocol, MockCANBus
except ImportError:
    import sys
    import os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
    from dbw_interface.dbw_bridge import DBWBridge, DBWMessageID
    from dbw_interface.can_protocol import CANProtocol, MockCANBus


class DBWBridgeNode(Node):
    """
    ROS2 Node for DBW ECU Communication
    
    Subscribes:
        /dbw/steering_cmd: adas_interfaces/SteeringCommand
        /dbw/throttle_cmd: adas_interfaces/ThrottleCommand
        /dbw/brake_cmd: adas_interfaces/BrakeCommand
        /dbw/dio_cmd: adas_interfaces/DioCommand
        /dbw/system_cmd: adas_interfaces/SystemCommand
    
    Publishes:
        /dbw/system_feedback: adas_interfaces/SystemFeedback
        /dbw/vehicle_feedback: adas_interfaces/VehicleFeedback
        /dbw/battery_feedback: adas_interfaces/BatteryFeedback
        /dbw/enabled: std_msgs/Bool
    """
    
    def __init__(self):
        super().__init__('dbw_bridge_node')
        
        # Declare parameters
        self.declare_parameter('can_interface', 'can0')
        self.declare_parameter('can_bitrate', 500000)
        self.declare_parameter('use_mock', True)  # Use mock for testing
        self.declare_parameter('update_rate', 100.0)
        self.declare_parameter('watchdog_timeout', 0.1)
        self.declare_parameter('frame_id', 'base_link')
        
        # Get parameters
        can_interface = self.get_parameter('can_interface').value
        can_bitrate = self.get_parameter('can_bitrate').value
        self.use_mock = self.get_parameter('use_mock').value
        update_rate = self.get_parameter('update_rate').value
        self.watchdog_timeout = self.get_parameter('watchdog_timeout').value
        self.frame_id = self.get_parameter('frame_id').value
        
        # QoS profile
        default_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Publishers
        self.system_fb_pub = self.create_publisher(
            SystemFeedback, '/dbw/system_feedback', default_qos
        )
        self.vehicle_fb_pub = self.create_publisher(
            VehicleFeedback, '/dbw/vehicle_feedback', default_qos
        )
        self.battery_fb_pub = self.create_publisher(
            BatteryFeedback, '/dbw/battery_feedback', default_qos
        )
        self.enabled_pub = self.create_publisher(
            Bool, '/dbw/enabled', default_qos
        )
        
        # Initialize DBW bridge
        self.bridge = DBWBridge(can_interface)
        
        # Initialize CAN protocol
        if self.use_mock:
            self.get_logger().info('Using mock CAN bus for testing')
            self.can = MockCANBus()
        else:
            self.can = CANProtocol(can_interface, can_bitrate)
            if not self.can.connect():
                self.get_logger().error('Failed to connect to CAN bus')
        
        # State
        self.dbw_enabled = False
        self.last_cmd_time = self.get_clock().now()
        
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
        
        self.dio_sub = self.create_subscription(
            DioCommand, '/dbw/dio_cmd',
            self.dio_callback, default_qos
        )
        
        self.system_sub = self.create_subscription(
            SystemCommand, '/dbw/system_cmd',
            self.system_callback, default_qos
        )
        
        # Update timer
        self.update_timer = self.create_timer(1.0 / update_rate, self.update_callback)
        
        # Watchdog timer
        self.watchdog_timer = self.create_timer(0.02, self.watchdog_callback)
        
        self.get_logger().info('DBW Bridge Node initialized')
        self.get_logger().info(f'  CAN interface: {can_interface}')
        self.get_logger().info(f'  Mock mode: {self.use_mock}')
    
    def steering_callback(self, msg: SteeringCommand) -> None:
        """Handle steering command"""
        self.last_cmd_time = self.get_clock().now()
        
        if not self.dbw_enabled and msg.enable:
            self.get_logger().debug('Steering command received but DBW not enabled')
            return
        
        data = self.bridge.encode_steering_command(
            msg.position, msg.intensity, msg.enable
        )
        self.can.send(DBWMessageID.STEERING_CMD, data)
    
    def throttle_callback(self, msg: ThrottleCommand) -> None:
        """Handle throttle command"""
        self.last_cmd_time = self.get_clock().now()
        
        if not self.dbw_enabled and msg.enable:
            return
        
        data = self.bridge.encode_throttle_command(
            msg.position, msg.intensity, msg.enable
        )
        self.can.send(DBWMessageID.THROTTLE_CMD, data)
    
    def brake_callback(self, msg: BrakeCommand) -> None:
        """Handle brake command"""
        self.last_cmd_time = self.get_clock().now()
        
        data = self.bridge.encode_brake_command(
            msg.position, msg.intensity, msg.enable
        )
        self.can.send(DBWMessageID.BRAKE_CMD, data)
    
    def dio_callback(self, msg: DioCommand) -> None:
        """Handle digital I/O command"""
        data = self.bridge.encode_dio_command(
            msg.headlight, msg.taillight,
            msg.left_indicator, msg.right_indicator,
            msg.horn, msg.hazard
        )
        self.can.send(DBWMessageID.DIO_CMD, data)
    
    def system_callback(self, msg: SystemCommand) -> None:
        """Handle system command"""
        self.dbw_enabled = msg.enable
        
        if msg.emergency_stop:
            self.get_logger().warn('Emergency stop activated')
            cmds = self.bridge.emergency_stop()
            self.can.send(DBWMessageID.BRAKE_CMD, cmds['brake'])
            self.can.send(DBWMessageID.THROTTLE_CMD, cmds['throttle'])
            self.dbw_enabled = False
        
        # Publish enabled state
        enabled_msg = Bool()
        enabled_msg.data = self.dbw_enabled
        self.enabled_pub.publish(enabled_msg)
    
    def update_callback(self) -> None:
        """Periodic update - process feedback from ECU"""
        # Process incoming CAN messages
        if hasattr(self.can, 'process_messages'):
            self.can.process_messages()
        
        # For mock mode, generate feedback
        if self.use_mock:
            self._publish_mock_feedback()
    
    def watchdog_callback(self) -> None:
        """Check for command timeout"""
        current_time = self.get_clock().now()
        time_since_cmd = (current_time - self.last_cmd_time).nanoseconds / 1e9
        
        if time_since_cmd > self.watchdog_timeout and self.dbw_enabled:
            self.get_logger().warn('Command timeout - disabling DBW')
            self.dbw_enabled = False
            
            # Send stop commands
            cmds = self.bridge.emergency_stop()
            self.can.send(DBWMessageID.BRAKE_CMD, cmds['brake'])
            self.can.send(DBWMessageID.THROTTLE_CMD, cmds['throttle'])
    
    def _publish_mock_feedback(self) -> None:
        """Publish mock feedback for testing"""
        stamp = self.get_clock().now().to_msg()
        
        # System feedback
        sys_fb = SystemFeedback()
        sys_fb.header.stamp = stamp
        sys_fb.header.frame_id = self.frame_id
        sys_fb.enabled = self.dbw_enabled
        sys_fb.ready = True
        sys_fb.fault = False
        sys_fb.mode = 1  # Auto mode
        self.system_fb_pub.publish(sys_fb)
        
        # Vehicle feedback
        veh_fb = VehicleFeedback()
        veh_fb.header.stamp = stamp
        veh_fb.header.frame_id = self.frame_id
        veh_fb.speed = 5.0  # m/s
        veh_fb.rpm = 1500.0
        veh_fb.fuel_level = 0.8
        veh_fb.gear = 3  # Drive
        veh_fb.faults = 0
        self.vehicle_fb_pub.publish(veh_fb)
        
        # Battery feedback
        bat_fb = BatteryFeedback()
        bat_fb.header.stamp = stamp
        bat_fb.header.frame_id = self.frame_id
        bat_fb.voltage = 12.8
        bat_fb.current = 2.5
        bat_fb.soc = 0.9
        bat_fb.temperature = 25.0
        bat_fb.status = 0  # Normal
        self.battery_fb_pub.publish(bat_fb)


def main(args=None):
    rclpy.init(args=args)
    node = DBWBridgeNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
