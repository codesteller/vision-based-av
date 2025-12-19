#!/usr/bin/env python3
"""
OAK-D Lite RGB-D Synchronized Node
Publishes synchronized RGB-D frames with time synchronization
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from message_filters import Subscriber, ApproximateTimeSynchronizer
from std_msgs.msg import Header
from cv_bridge import CvBridge
import numpy as np
import depthai as dai
from typing import Optional


class OakRGBDNode(Node):
    """
    Synchronized RGB-D publishing node using DepthAI sync
    
    This node provides hardware-synchronized RGB and depth frames
    with aligned depth to RGB camera.
    """
    
    def __init__(self):
        super().__init__('oak_rgbd_node')
        
        # Declare parameters
        self.declare_parameter('fps', 30)
        self.declare_parameter('rgb_resolution', '720p')
        self.declare_parameter('depth_resolution', '400p')
        self.declare_parameter('rgb_frame_id', 'camera_rgb_optical_frame')
        self.declare_parameter('depth_frame_id', 'camera_depth_optical_frame')
        self.declare_parameter('extended_disparity', False)
        self.declare_parameter('subpixel', True)
        self.declare_parameter('lr_check', True)
        self.declare_parameter('confidence_threshold', 200)
        
        # Get parameters
        self.fps = self.get_parameter('fps').value
        self.rgb_frame_id = self.get_parameter('rgb_frame_id').value
        self.depth_frame_id = self.get_parameter('depth_frame_id').value
        
        # QoS profile
        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Publishers
        self.rgb_pub = self.create_publisher(
            Image, '/camera/rgb/image_raw', image_qos
        )
        self.depth_pub = self.create_publisher(
            Image, '/camera/depth/image_raw', image_qos
        )
        self.rgb_info_pub = self.create_publisher(
            CameraInfo, '/camera/rgb/camera_info', image_qos
        )
        self.depth_info_pub = self.create_publisher(
            CameraInfo, '/camera/depth/camera_info', image_qos
        )
        self.aligned_depth_pub = self.create_publisher(
            Image, '/camera/aligned_depth_to_rgb/image_raw', image_qos
        )
        
        # CV Bridge
        self.cv_bridge = CvBridge()
        
        # Create DepthAI pipeline
        self.pipeline = self._create_pipeline()
        self.device: Optional[dai.Device] = None
        
        # Camera info
        self.rgb_camera_info: Optional[CameraInfo] = None
        self.depth_camera_info: Optional[CameraInfo] = None
        
        # Start device
        self._start_device()
        
        self.get_logger().info(f'OAK RGB-D Node initialized at {self.fps} FPS')
    
    def _create_pipeline(self) -> dai.Pipeline:
        """Create synchronized RGB-D pipeline"""
        pipeline = dai.Pipeline()
        
        # RGB Camera
        cam_rgb = pipeline.create(dai.node.ColorCamera)
        cam_rgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        cam_rgb.setIspScale(2, 3)  # 720p output
        cam_rgb.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        cam_rgb.setFps(self.fps)
        cam_rgb.setInterleaved(False)
        
        # Mono cameras for stereo depth
        mono_left = pipeline.create(dai.node.MonoCamera)
        mono_left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        mono_left.setCamera("left")
        mono_left.setFps(self.fps)
        
        mono_right = pipeline.create(dai.node.MonoCamera)
        mono_right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        mono_right.setCamera("right")
        mono_right.setFps(self.fps)
        
        # Stereo depth
        stereo = pipeline.create(dai.node.StereoDepth)
        stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
        stereo.setLeftRightCheck(self.get_parameter('lr_check').value)
        stereo.setExtendedDisparity(self.get_parameter('extended_disparity').value)
        stereo.setSubpixel(self.get_parameter('subpixel').value)
        stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)  # Align to RGB
        
        # Median filter
        stereo.initialConfig.setMedianFilter(dai.MedianFilter.KERNEL_7x7)
        
        # Confidence threshold
        config = stereo.initialConfig.get()
        config.postProcessing.thresholdFilter.minRange = 300   # 30cm
        config.postProcessing.thresholdFilter.maxRange = 15000  # 15m
        stereo.initialConfig.set(config)
        
        # Sync node for hardware synchronization
        sync = pipeline.create(dai.node.Sync)
        sync.setSyncThreshold(dai.timedelta(milliseconds=50))
        
        # XLink outputs
        xout_rgb = pipeline.create(dai.node.XLinkOut)
        xout_rgb.setStreamName("rgb")
        
        xout_depth = pipeline.create(dai.node.XLinkOut)
        xout_depth.setStreamName("depth")
        
        xout_sync = pipeline.create(dai.node.XLinkOut)
        xout_sync.setStreamName("sync")
        
        # Link nodes
        mono_left.out.link(stereo.left)
        mono_right.out.link(stereo.right)
        
        cam_rgb.isp.link(sync.inputs["rgb"])
        stereo.depth.link(sync.inputs["depth"])
        
        sync.out.link(xout_sync.input)
        
        # Also output individual streams
        cam_rgb.isp.link(xout_rgb.input)
        stereo.depth.link(xout_depth.input)
        
        return pipeline
    
    def _start_device(self) -> None:
        """Start OAK device and setup queues"""
        try:
            self.device = dai.Device(self.pipeline)
            
            # Get synchronized queue
            self.sync_queue = self.device.getOutputQueue(
                name="sync", maxSize=4, blocking=False
            )
            
            # Load calibration
            self._load_calibration()
            
            # Create timer for publishing
            timer_period = 1.0 / self.fps
            self.timer = self.create_timer(timer_period, self.publish_callback)
            
            self.get_logger().info('OAK-D Lite device started successfully')
            
        except Exception as e:
            self.get_logger().error(f'Failed to start device: {e}')
    
    def _load_calibration(self) -> None:
        """Load camera calibration and create CameraInfo messages"""
        if self.device is None:
            return
        
        calib = self.device.readCalibration()
        
        # RGB camera info
        rgb_intrinsics = calib.getCameraIntrinsics(
            dai.CameraBoardSocket.CAM_A, 1280, 720
        )
        self.rgb_camera_info = self._create_camera_info(
            rgb_intrinsics, 1280, 720, self.rgb_frame_id
        )
        
        # Depth camera info (aligned to RGB)
        self.depth_camera_info = self._create_camera_info(
            rgb_intrinsics, 1280, 720, self.depth_frame_id
        )
    
    def _create_camera_info(
        self, intrinsics, width: int, height: int, frame_id: str
    ) -> CameraInfo:
        """Create CameraInfo message from intrinsics matrix"""
        msg = CameraInfo()
        msg.header.frame_id = frame_id
        msg.width = width
        msg.height = height
        msg.distortion_model = 'plumb_bob'
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        
        # Camera matrix
        fx, fy = intrinsics[0][0], intrinsics[1][1]
        cx, cy = intrinsics[0][2], intrinsics[1][2]
        
        msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        
        return msg
    
    def publish_callback(self) -> None:
        """Publish synchronized RGB-D data"""
        if self.device is None or self.sync_queue is None:
            return
        
        sync_msg = self.sync_queue.tryGet()
        if sync_msg is None:
            return
        
        # Get timestamp
        now = self.get_clock().now().to_msg()
        
        # Extract synchronized frames
        rgb_frame = sync_msg["rgb"].getCvFrame()
        depth_frame = sync_msg["depth"].getFrame()
        
        # Create headers
        rgb_header = Header()
        rgb_header.stamp = now
        rgb_header.frame_id = self.rgb_frame_id
        
        depth_header = Header()
        depth_header.stamp = now
        depth_header.frame_id = self.depth_frame_id
        
        # Publish RGB
        rgb_msg = self.cv_bridge.cv2_to_imgmsg(rgb_frame, encoding='bgr8')
        rgb_msg.header = rgb_header
        self.rgb_pub.publish(rgb_msg)
        
        if self.rgb_camera_info is not None:
            self.rgb_camera_info.header = rgb_header
            self.rgb_info_pub.publish(self.rgb_camera_info)
        
        # Publish aligned depth
        depth_msg = self.cv_bridge.cv2_to_imgmsg(depth_frame, encoding='16UC1')
        depth_msg.header = depth_header
        self.depth_pub.publish(depth_msg)
        self.aligned_depth_pub.publish(depth_msg)
        
        if self.depth_camera_info is not None:
            self.depth_camera_info.header = depth_header
            self.depth_info_pub.publish(self.depth_camera_info)
    
    def destroy_node(self) -> None:
        """Cleanup on shutdown"""
        if self.device is not None:
            self.device.close()
            self.get_logger().info('OAK device closed')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OakRGBDNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
