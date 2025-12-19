#!/usr/bin/env python3
"""
Occupancy Grid ROS2 Node
Generates and publishes occupancy grid from perception data
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import OccupancyGrid, MapMetaData
from geometry_msgs.msg import Pose
from std_msgs.msg import Header
from cv_bridge import CvBridge
from message_filters import Subscriber, ApproximateTimeSynchronizer
import numpy as np
from typing import Optional

try:
    from occupancy_grid.grid_generator import OccupancyGridGenerator, GridConfig
    from occupancy_grid.grid_fusion import GridFusion
except ImportError:
    import sys
    import os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
    from occupancy_grid.grid_generator import OccupancyGridGenerator, GridConfig
    from occupancy_grid.grid_fusion import GridFusion


class OccupancyGridNode(Node):
    """
    ROS2 Node for Occupancy Grid Generation
    
    Subscribes:
        /camera/depth/image_raw: Depth image
        /camera/rgb/camera_info: Camera intrinsics
        /segmentation/drivable: Drivable area mask
    
    Publishes:
        /occupancy_grid: nav_msgs/OccupancyGrid
        /occupancy_grid/visualization: Visualization image
    """
    
    def __init__(self):
        super().__init__('occupancy_grid_node')
        
        # Declare parameters
        self.declare_parameter('resolution', 0.1)
        self.declare_parameter('width', 20.0)
        self.declare_parameter('height', 20.0)
        self.declare_parameter('origin_x', 0.0)
        self.declare_parameter('origin_y', -10.0)
        self.declare_parameter('max_range', 10.0)
        self.declare_parameter('use_depth', True)
        self.declare_parameter('use_drivable', True)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('depth_subsample', 4)
        
        # Get parameters
        resolution = self.get_parameter('resolution').value
        width = self.get_parameter('width').value
        height = self.get_parameter('height').value
        origin_x = self.get_parameter('origin_x').value
        origin_y = self.get_parameter('origin_y').value
        self.max_range = self.get_parameter('max_range').value
        self.use_depth = self.get_parameter('use_depth').value
        self.use_drivable = self.get_parameter('use_drivable').value
        publish_rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.depth_subsample = self.get_parameter('depth_subsample').value
        
        # QoS profiles
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Publishers
        self.grid_pub = self.create_publisher(
            OccupancyGrid, '/occupancy_grid', map_qos
        )
        
        self.vis_pub = self.create_publisher(
            Image, '/occupancy_grid/visualization', sensor_qos
        )
        
        # CV Bridge
        self.cv_bridge = CvBridge()
        
        # Initialize grid generator
        config = GridConfig(
            resolution=resolution,
            width=width,
            height=height,
            origin_x=origin_x,
            origin_y=origin_y
        )
        
        self.grid_generator = OccupancyGridGenerator(config)
        self.grid_fusion = GridFusion()
        
        self.get_logger().info(f'Grid config: {config.grid_width}x{config.grid_height} cells')
        self.get_logger().info(f'Resolution: {resolution}m, Size: {width}x{height}m')
        
        # Store camera info
        self.camera_info: Optional[CameraInfo] = None
        
        # Camera info subscriber
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera/rgb/camera_info',
            self.camera_info_callback,
            sensor_qos
        )
        
        # Synchronized subscribers for depth and drivable
        self.depth_sub = Subscriber(self, Image, '/camera/depth/image_raw', qos_profile=sensor_qos)
        self.drivable_sub = Subscriber(self, Image, '/segmentation/drivable', qos_profile=sensor_qos)
        
        # Time synchronizer
        self.sync = ApproximateTimeSynchronizer(
            [self.depth_sub, self.drivable_sub],
            queue_size=5,
            slop=0.1
        )
        self.sync.registerCallback(self.synchronized_callback)
        
        # Also accept depth-only if drivable not available
        self.depth_only_sub = self.create_subscription(
            Image,
            '/camera/depth/image_raw',
            self.depth_callback,
            sensor_qos
        )
        
        # Timer for publishing
        self.publish_timer = self.create_timer(1.0 / publish_rate, self.publish_grid)
        
        # Last update time
        self.last_sync_time = self.get_clock().now()
        self.sync_timeout = 0.5  # seconds
        
        self.get_logger().info('Occupancy Grid Node initialized')
    
    def camera_info_callback(self, msg: CameraInfo) -> None:
        """Store camera intrinsics"""
        if self.camera_info is None:
            self.get_logger().info('Camera info received')
        
        self.camera_info = msg
        self.grid_generator.set_camera_intrinsics(
            msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        )
    
    def depth_callback(self, msg: Image) -> None:
        """Handle depth-only updates (fallback when drivable not available)"""
        current_time = self.get_clock().now()
        time_since_sync = (current_time - self.last_sync_time).nanoseconds / 1e9
        
        # Only use if sync not working
        if time_since_sync > self.sync_timeout and self.use_depth:
            self.process_depth(msg)
    
    def synchronized_callback(self, depth_msg: Image, drivable_msg: Image) -> None:
        """Handle synchronized depth and drivable updates"""
        self.last_sync_time = self.get_clock().now()
        
        if self.camera_info is None:
            return
        
        try:
            # Convert depth
            if depth_msg.encoding == '16UC1':
                depth = self.cv_bridge.imgmsg_to_cv2(depth_msg, '16UC1')
                depth = depth.astype(np.float32) / 1000.0  # mm to m
            else:
                depth = self.cv_bridge.imgmsg_to_cv2(depth_msg, '32FC1')
            
            # Convert drivable mask
            drivable = self.cv_bridge.imgmsg_to_cv2(drivable_msg, 'mono8')
            
            # Update grid from both sources
            if self.use_depth:
                self.grid_generator.update_from_depth(
                    depth,
                    max_range=self.max_range,
                    subsample=self.depth_subsample
                )
            
            if self.use_drivable:
                self.grid_generator.update_from_drivable_mask(
                    drivable,
                    depth,
                    max_range=self.max_range
                )
                
        except Exception as e:
            self.get_logger().error(f'Failed to process synchronized data: {e}')
    
    def process_depth(self, msg: Image) -> None:
        """Process depth image only"""
        if self.camera_info is None:
            return
        
        try:
            if msg.encoding == '16UC1':
                depth = self.cv_bridge.imgmsg_to_cv2(msg, '16UC1')
                depth = depth.astype(np.float32) / 1000.0
            else:
                depth = self.cv_bridge.imgmsg_to_cv2(msg, '32FC1')
            
            self.grid_generator.update_from_depth(
                depth,
                max_range=self.max_range,
                subsample=self.depth_subsample
            )
            
        except Exception as e:
            self.get_logger().error(f'Failed to process depth: {e}')
    
    def publish_grid(self) -> None:
        """Publish occupancy grid"""
        grid = self.grid_generator.get_grid()
        
        # Create OccupancyGrid message
        msg = OccupancyGrid()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        
        # Map metadata
        msg.info = MapMetaData()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = self.grid_generator.config.resolution
        msg.info.width = self.grid_generator.config.grid_width
        msg.info.height = self.grid_generator.config.grid_height
        
        # Origin pose (bottom-left corner of grid in world)
        msg.info.origin = Pose()
        msg.info.origin.position.x = self.grid_generator.config.origin_x
        msg.info.origin.position.y = self.grid_generator.config.origin_y
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        
        # Grid data (row-major, starting from origin)
        # Flip to match ROS convention
        grid_flipped = np.flip(grid, axis=0)
        msg.data = grid_flipped.flatten().tolist()
        
        self.grid_pub.publish(msg)
        
        # Publish visualization
        vis = self.grid_generator.visualize()
        vis_msg = self.cv_bridge.cv2_to_imgmsg(vis, 'bgr8')
        vis_msg.header = msg.header
        self.vis_pub.publish(vis_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OccupancyGridNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
