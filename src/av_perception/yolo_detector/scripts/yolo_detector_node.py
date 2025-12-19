#!/usr/bin/env python3
"""
YOLOv11s Object Detection ROS2 Node
Subscribes to camera images and publishes detections
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray, Marker
from cv_bridge import CvBridge
from message_filters import Subscriber, ApproximateTimeSynchronizer
import numpy as np
from typing import Optional, Dict, Any

# Import detector
try:
    from yolo_detector.yolo_inference import YOLODetector, YOLOConfig
    from yolo_detector.detection_types import DetectionResult, AV_CLASS_IDS
    from yolo_detector.tracker import ByteTracker
except ImportError:
    import sys
    import os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
    from yolo_detector.yolo_inference import YOLODetector, YOLOConfig
    from yolo_detector.detection_types import DetectionResult, AV_CLASS_IDS
    from yolo_detector.tracker import ByteTracker


class YOLODetectorNode(Node):
    """
    ROS2 Node for YOLOv11s Object Detection
    
    Subscribes:
        /camera/rgb/image_raw: RGB image
        /camera/depth/image_raw: Depth image (optional)
        /camera/rgb/camera_info: Camera intrinsics
    
    Publishes:
        /detection/image: Annotated image with bounding boxes
        /detection/markers: 3D visualization markers
    """
    
    def __init__(self):
        super().__init__('yolo_detector_node')
        
        # Declare parameters
        self.declare_parameter('model_path', 'yolov11s.pt')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('nms_threshold', 0.45)
        self.declare_parameter('input_size', 640)
        self.declare_parameter('use_tensorrt', True)
        self.declare_parameter('half_precision', True)
        self.declare_parameter('enable_tracking', True)
        self.declare_parameter('use_depth', True)
        self.declare_parameter('av_classes_only', True)
        self.declare_parameter('publish_markers', True)
        self.declare_parameter('frame_id', 'camera_rgb_optical_frame')
        
        # Get parameters
        model_path = self.get_parameter('model_path').value
        conf_thresh = self.get_parameter('confidence_threshold').value
        nms_thresh = self.get_parameter('nms_threshold').value
        input_size = self.get_parameter('input_size').value
        use_tensorrt = self.get_parameter('use_tensorrt').value
        half_precision = self.get_parameter('half_precision').value
        self.enable_tracking = self.get_parameter('enable_tracking').value
        self.use_depth = self.get_parameter('use_depth').value
        av_classes_only = self.get_parameter('av_classes_only').value
        self.publish_markers = self.get_parameter('publish_markers').value
        self.frame_id = self.get_parameter('frame_id').value
        
        # QoS profiles
        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Publishers
        self.detection_image_pub = self.create_publisher(
            Image, '/detection/image', image_qos
        )
        
        if self.publish_markers:
            self.marker_pub = self.create_publisher(
                MarkerArray, '/detection/markers', reliable_qos
            )
        
        # CV Bridge
        self.cv_bridge = CvBridge()
        
        # Camera info storage
        self.camera_intrinsics: Optional[Dict[str, Any]] = None
        
        # Initialize detector
        config = YOLOConfig(
            model_path=model_path,
            confidence_threshold=conf_thresh,
            nms_threshold=nms_thresh,
            input_size=(input_size, input_size),
            use_tensorrt=use_tensorrt,
            half_precision=half_precision,
            classes=AV_CLASS_IDS if av_classes_only else None
        )
        
        self.get_logger().info(f'Initializing YOLOv11s detector...')
        self.get_logger().info(f'  Model: {model_path}')
        self.get_logger().info(f'  TensorRT: {use_tensorrt}')
        self.get_logger().info(f'  FP16: {half_precision}')
        
        try:
            self.detector = YOLODetector(config)
            self.get_logger().info('YOLOv11s detector initialized successfully')
        except Exception as e:
            self.get_logger().error(f'Failed to initialize detector: {e}')
            self.detector = None
            return
        
        # Initialize tracker
        self.tracker: Optional[ByteTracker] = None
        if self.enable_tracking:
            self.tracker = ByteTracker(
                max_age=30,
                min_hits=3,
                iou_threshold=0.3
            )
            self.get_logger().info('Object tracker enabled')
        
        # Subscribe to camera info
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera/rgb/camera_info',
            self.camera_info_callback,
            image_qos
        )
        
        # Setup synchronized subscribers for RGB and depth
        if self.use_depth:
            self.rgb_sub = Subscriber(self, Image, '/camera/rgb/image_raw', qos_profile=image_qos)
            self.depth_sub = Subscriber(self, Image, '/camera/depth/image_raw', qos_profile=image_qos)
            
            self.sync = ApproximateTimeSynchronizer(
                [self.rgb_sub, self.depth_sub],
                queue_size=5,
                slop=0.1
            )
            self.sync.registerCallback(self.synced_callback)
            self.get_logger().info('Subscribed to synchronized RGB-D')
        else:
            self.rgb_sub = self.create_subscription(
                Image,
                '/camera/rgb/image_raw',
                self.rgb_callback,
                image_qos
            )
            self.get_logger().info('Subscribed to RGB only')
        
        self.get_logger().info('YOLO Detector Node initialized')
    
    def camera_info_callback(self, msg: CameraInfo) -> None:
        """Store camera intrinsics"""
        if self.camera_intrinsics is None:
            self.camera_intrinsics = {
                'fx': msg.k[0],
                'fy': msg.k[4],
                'cx': msg.k[2],
                'cy': msg.k[5],
                'width': msg.width,
                'height': msg.height
            }
            self.get_logger().info(f'Received camera intrinsics: {msg.width}x{msg.height}')
    
    def rgb_callback(self, rgb_msg: Image) -> None:
        """Process RGB image only"""
        self._process_detection(rgb_msg, None)
    
    def synced_callback(self, rgb_msg: Image, depth_msg: Image) -> None:
        """Process synchronized RGB-D images"""
        self._process_detection(rgb_msg, depth_msg)
    
    def _process_detection(
        self,
        rgb_msg: Image,
        depth_msg: Optional[Image]
    ) -> None:
        """Run detection and publish results"""
        if self.detector is None:
            return
        
        # Convert images
        try:
            rgb_image = self.cv_bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'Failed to convert RGB image: {e}')
            return
        
        depth_image = None
        if depth_msg is not None:
            try:
                depth_image = self.cv_bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
            except Exception as e:
                self.get_logger().warn(f'Failed to convert depth image: {e}')
        
        # Run detection
        detections = self.detector.detect(
            rgb_image,
            depth_image=depth_image,
            camera_intrinsics=self.camera_intrinsics
        )
        
        # Run tracking
        if self.tracker is not None:
            detections = self.tracker.update(detections)
        
        # Draw and publish annotated image
        annotated = self.detector.draw_detections(
            rgb_image,
            detections,
            show_distance=depth_image is not None,
            show_confidence=True
        )
        
        det_msg = self.cv_bridge.cv2_to_imgmsg(annotated, 'bgr8')
        det_msg.header = rgb_msg.header
        self.detection_image_pub.publish(det_msg)
        
        # Publish 3D markers
        if self.publish_markers and depth_image is not None:
            markers = self._create_markers(detections, rgb_msg.header)
            self.marker_pub.publish(markers)
    
    def _create_markers(
        self,
        detections: DetectionResult,
        header: Header
    ) -> MarkerArray:
        """Create visualization markers for detected objects"""
        marker_array = MarkerArray()
        
        # Delete old markers
        delete_marker = Marker()
        delete_marker.header = header
        delete_marker.action = Marker.DELETEALL
        marker_array.markers.append(delete_marker)
        
        # Create markers for each detection
        for i, det in enumerate(detections):
            if det.position_3d is None:
                continue
            
            x, y, z = det.position_3d
            
            # Cube marker for object
            marker = Marker()
            marker.header = header
            marker.ns = "detections"
            marker.id = i
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            marker.pose.position.x = float(z)  # Forward
            marker.pose.position.y = float(-x)  # Left
            marker.pose.position.z = float(-y)  # Up
            marker.pose.orientation.w = 1.0
            
            # Size based on class
            if det.class_name in ['person', 'bicycle']:
                marker.scale.x = 0.5
                marker.scale.y = 0.5
                marker.scale.z = 1.7
            elif det.class_name in ['car', 'motorcycle']:
                marker.scale.x = 4.0
                marker.scale.y = 2.0
                marker.scale.z = 1.5
            elif det.class_name in ['bus', 'truck']:
                marker.scale.x = 8.0
                marker.scale.y = 2.5
                marker.scale.z = 3.0
            else:
                marker.scale.x = 0.5
                marker.scale.y = 0.5
                marker.scale.z = 0.5
            
            # Color based on distance
            if det.distance is not None and det.distance < 5.0:
                marker.color.r = 1.0
                marker.color.g = 0.0
            elif det.distance is not None and det.distance < 10.0:
                marker.color.r = 1.0
                marker.color.g = 0.5
            else:
                marker.color.r = 0.0
                marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 0.7
            
            marker.lifetime.sec = 0
            marker.lifetime.nanosec = 200000000  # 200ms
            
            marker_array.markers.append(marker)
            
            # Text marker for label
            text_marker = Marker()
            text_marker.header = header
            text_marker.ns = "labels"
            text_marker.id = i
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            
            text_marker.pose.position.x = float(z)
            text_marker.pose.position.y = float(-x)
            text_marker.pose.position.z = float(-y) + marker.scale.z / 2 + 0.3
            
            label = f"{det.class_name}"
            if det.distance is not None:
                label += f" {det.distance:.1f}m"
            if det.track_id >= 0:
                label = f"[{det.track_id}] " + label
            
            text_marker.text = label
            text_marker.scale.z = 0.3
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 1.0
            
            text_marker.lifetime.sec = 0
            text_marker.lifetime.nanosec = 200000000
            
            marker_array.markers.append(text_marker)
        
        return marker_array


def main(args=None):
    rclpy.init(args=args)
    node = YOLODetectorNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
