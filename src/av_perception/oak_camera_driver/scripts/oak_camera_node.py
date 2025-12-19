#!/usr/bin/env python3
"""
OAK-D Lite Camera ROS2 Node
Publishes RGB, depth, and IMU data from OAK-D Lite camera
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo, Imu
from std_msgs.msg import Header
from cv_bridge import CvBridge
import numpy as np
from typing import Optional

# Import OAK camera interface
try:
    from oak_camera_driver.oak_camera import OakCamera, CameraConfig
    from oak_camera_driver.utils import (
        create_camera_info,
        imu_data_to_msg,
        colorize_depth
    )
except ImportError:
    # Fallback for direct execution
    import sys
    import os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
    from oak_camera_driver.oak_camera import OakCamera, CameraConfig
    from oak_camera_driver.utils import (
        create_camera_info,
        imu_data_to_msg,
        colorize_depth
    )


class OakCameraNode(Node):
    """
    ROS2 Node for OAK-D Lite Camera
    
    Publishes:
        /camera/rgb/image_raw: RGB image
        /camera/rgb/camera_info: RGB camera info
        /camera/depth/image_raw: Depth image (16UC1, millimeters)
        /camera/depth/camera_info: Depth camera info
        /camera/depth/image_color: Colorized depth for visualization
        /camera/imu: IMU data
    """
    
    def __init__(self):
        super().__init__('oak_camera_node')
        
        # Declare parameters
        self.declare_parameter('fps', 30)
        self.declare_parameter('enable_rgb', True)
        self.declare_parameter('enable_depth', True)
        self.declare_parameter('enable_imu', True)
        self.declare_parameter('depth_align', True)
        self.declare_parameter('publish_depth_color', True)
        self.declare_parameter('rgb_frame_id', 'camera_rgb_optical_frame')
        self.declare_parameter('depth_frame_id', 'camera_depth_optical_frame')
        self.declare_parameter('imu_frame_id', 'camera_imu_frame')
        
        # Get parameters
        self.fps = self.get_parameter('fps').value
        self.enable_rgb = self.get_parameter('enable_rgb').value
        self.enable_depth = self.get_parameter('enable_depth').value
        self.enable_imu = self.get_parameter('enable_imu').value
        self.depth_align = self.get_parameter('depth_align').value
        self.publish_depth_color = self.get_parameter('publish_depth_color').value
        self.rgb_frame_id = self.get_parameter('rgb_frame_id').value
        self.depth_frame_id = self.get_parameter('depth_frame_id').value
        self.imu_frame_id = self.get_parameter('imu_frame_id').value
        
        # QoS profile for image topics
        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # QoS profile for IMU
        imu_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Create publishers
        if self.enable_rgb:
            self.rgb_pub = self.create_publisher(
                Image, '/camera/rgb/image_raw', image_qos
            )
            self.rgb_info_pub = self.create_publisher(
                CameraInfo, '/camera/rgb/camera_info', image_qos
            )
        
        if self.enable_depth:
            self.depth_pub = self.create_publisher(
                Image, '/camera/depth/image_raw', image_qos
            )
            self.depth_info_pub = self.create_publisher(
                CameraInfo, '/camera/depth/camera_info', image_qos
            )
            if self.publish_depth_color:
                self.depth_color_pub = self.create_publisher(
                    Image, '/camera/depth/image_color', image_qos
                )
        
        if self.enable_imu:
            self.imu_pub = self.create_publisher(
                Imu, '/camera/imu', imu_qos
            )
        
        # Initialize CV bridge
        self.cv_bridge = CvBridge()
        
        # Camera configuration
        config = CameraConfig(
            fps=self.fps,
            enable_rgb=self.enable_rgb,
            enable_depth=self.enable_depth,
            enable_imu=self.enable_imu,
            depth_align=self.depth_align
        )
        
        # Initialize camera
        self.camera: Optional[OakCamera] = None
        self.rgb_camera_info: Optional[CameraInfo] = None
        self.depth_camera_info: Optional[CameraInfo] = None
        
        try:
            self.camera = OakCamera(config)
            if self.camera.start():
                self.get_logger().info('OAK-D Lite camera started successfully')
                self._setup_camera_info()
            else:
                self.get_logger().error('Failed to start OAK-D Lite camera')
                return
        except Exception as e:
            self.get_logger().error(f'Camera initialization failed: {e}')
            return
        
        # Create timer for publishing
        timer_period = 1.0 / self.fps
        self.timer = self.create_timer(timer_period, self.publish_callback)
        
        self.get_logger().info(f'OAK Camera Node initialized at {self.fps} FPS')
    
    def _setup_camera_info(self) -> None:
        """Setup camera info messages from calibration"""
        if self.camera is None:
            return
        
        if self.enable_rgb:
            rgb_intrinsics = self.camera.get_camera_info('rgb')
            if rgb_intrinsics:
                self.rgb_camera_info = create_camera_info(
                    rgb_intrinsics, frame_id=self.rgb_frame_id
                )
        
        if self.enable_depth:
            depth_intrinsics = self.camera.get_camera_info('depth')
            if depth_intrinsics:
                self.depth_camera_info = create_camera_info(
                    depth_intrinsics, frame_id=self.depth_frame_id
                )
    
    def publish_callback(self) -> None:
        """Timer callback to publish camera data"""
        if self.camera is None:
            return
        
        # Get current timestamp
        now = self.get_clock().now().to_msg()
        
        # Get synchronized frames
        rgb_frame, depth_frame, imu_data = self.camera.get_synchronized_frames()
        
        # Publish RGB
        if self.enable_rgb and rgb_frame is not None:
            self._publish_rgb(rgb_frame, now)
        
        # Publish depth
        if self.enable_depth and depth_frame is not None:
            self._publish_depth(depth_frame, now)
        
        # Publish IMU
        if self.enable_imu and imu_data is not None:
            self._publish_imu(imu_data, now)
    
    def _publish_rgb(self, frame: np.ndarray, timestamp) -> None:
        """Publish RGB image and camera info"""
        header = Header()
        header.stamp = timestamp
        header.frame_id = self.rgb_frame_id
        
        # Publish image
        img_msg = self.cv_bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img_msg.header = header
        self.rgb_pub.publish(img_msg)
        
        # Publish camera info
        if self.rgb_camera_info is not None:
            self.rgb_camera_info.header = header
            self.rgb_info_pub.publish(self.rgb_camera_info)
    
    def _publish_depth(self, frame: np.ndarray, timestamp) -> None:
        """Publish depth image and camera info"""
        header = Header()
        header.stamp = timestamp
        header.frame_id = self.depth_frame_id
        
        # Publish depth image (16-bit, millimeters)
        depth_msg = self.cv_bridge.cv2_to_imgmsg(frame, encoding='16UC1')
        depth_msg.header = header
        self.depth_pub.publish(depth_msg)
        
        # Publish camera info
        if self.depth_camera_info is not None:
            self.depth_camera_info.header = header
            self.depth_info_pub.publish(self.depth_camera_info)
        
        # Publish colorized depth for visualization
        if self.publish_depth_color:
            depth_color = colorize_depth(frame)
            color_msg = self.cv_bridge.cv2_to_imgmsg(depth_color, encoding='bgr8')
            color_msg.header = header
            self.depth_color_pub.publish(color_msg)
    
    def _publish_imu(self, imu_data: dict, timestamp) -> None:
        """Publish IMU data"""
        header = Header()
        header.stamp = timestamp
        header.frame_id = self.imu_frame_id
        
        imu_msg = imu_data_to_msg(imu_data, header, self.imu_frame_id)
        self.imu_pub.publish(imu_msg)
    
    def destroy_node(self) -> None:
        """Cleanup on node shutdown"""
        if self.camera is not None:
            self.camera.stop()
            self.get_logger().info('OAK-D Lite camera stopped')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OakCameraNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
