#!/usr/bin/env python3
"""
Semantic Segmentation ROS2 Node
Publishes segmentation masks and drivable area for AV navigation
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Header, Float32
from cv_bridge import CvBridge
import numpy as np
from typing import Optional

# Import segmentation modules
try:
    from segmentation.segmentation_model import (
        SegmentationModel, SegmentationConfig, ModelType
    )
    from segmentation.drivable_area import DrivableAreaExtractor
except ImportError:
    import sys
    import os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
    from segmentation.segmentation_model import (
        SegmentationModel, SegmentationConfig, ModelType
    )
    from segmentation.drivable_area import DrivableAreaExtractor


class SegmentationNode(Node):
    """
    ROS2 Node for Semantic Segmentation
    
    Subscribes:
        /camera/rgb/image_raw: RGB image
    
    Publishes:
        /segmentation/mask: Full segmentation mask (class IDs)
        /segmentation/colored: Colorized segmentation visualization
        /segmentation/drivable: Binary drivable area mask
        /segmentation/drivable_overlay: Drivable area overlaid on image
        /segmentation/steering_suggestion: Suggested steering from lane center
    """
    
    def __init__(self):
        super().__init__('segmentation_node')
        
        # Declare parameters
        self.declare_parameter('model_type', 'deeplabv3')
        self.declare_parameter('model_path', '')
        self.declare_parameter('input_size', 512)
        self.declare_parameter('use_tensorrt', True)
        self.declare_parameter('half_precision', True)
        self.declare_parameter('drivable_class_ids', [0, 1])  # road, sidewalk
        self.declare_parameter('publish_colored', True)
        self.declare_parameter('publish_drivable_overlay', True)
        self.declare_parameter('compute_steering', True)
        self.declare_parameter('frame_id', 'camera_rgb_optical_frame')
        
        # Get parameters
        model_type_str = self.get_parameter('model_type').value
        model_path = self.get_parameter('model_path').value
        input_size = self.get_parameter('input_size').value
        use_tensorrt = self.get_parameter('use_tensorrt').value
        half_precision = self.get_parameter('half_precision').value
        drivable_ids = self.get_parameter('drivable_class_ids').value
        self.publish_colored = self.get_parameter('publish_colored').value
        self.publish_overlay = self.get_parameter('publish_drivable_overlay').value
        self.compute_steering = self.get_parameter('compute_steering').value
        self.frame_id = self.get_parameter('frame_id').value
        
        # Map model type string to enum
        model_type_map = {
            'deeplabv3': ModelType.DEEPLABV3,
            'bisenetv2': ModelType.BISENETV2,
            'pidnet': ModelType.PIDNET,
            'yoloseg': ModelType.YOLOSEG,
        }
        model_type = model_type_map.get(model_type_str, ModelType.DEEPLABV3)
        
        # QoS profile
        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Publishers
        self.mask_pub = self.create_publisher(
            Image, '/segmentation/mask', image_qos
        )
        
        self.drivable_pub = self.create_publisher(
            Image, '/segmentation/drivable', image_qos
        )
        
        if self.publish_colored:
            self.colored_pub = self.create_publisher(
                Image, '/segmentation/colored', image_qos
            )
        
        if self.publish_overlay:
            self.overlay_pub = self.create_publisher(
                Image, '/segmentation/drivable_overlay', image_qos
            )
        
        if self.compute_steering:
            self.steering_pub = self.create_publisher(
                Float32, '/segmentation/steering_suggestion', 10
            )
        
        # CV Bridge
        self.cv_bridge = CvBridge()
        
        # Initialize segmentation model
        config = SegmentationConfig(
            model_type=model_type,
            model_path=model_path,
            input_size=(input_size, input_size),
            use_tensorrt=use_tensorrt,
            half_precision=half_precision,
            drivable_class_ids=drivable_ids
        )
        
        self.get_logger().info(f'Initializing segmentation model...')
        self.get_logger().info(f'  Model type: {model_type_str}')
        self.get_logger().info(f'  TensorRT: {use_tensorrt}')
        self.get_logger().info(f'  Input size: {input_size}')
        
        try:
            self.model = SegmentationModel(config)
            self.get_logger().info('Segmentation model initialized successfully')
        except Exception as e:
            self.get_logger().error(f'Failed to initialize model: {e}')
            self.model = None
            return
        
        # Initialize drivable area extractor
        self.drivable_extractor = DrivableAreaExtractor(
            min_area_ratio=0.05,
            morph_kernel_size=5,
            smooth_contours=True
        )
        
        # Subscribe to camera
        self.image_sub = self.create_subscription(
            Image,
            '/camera/rgb/image_raw',
            self.image_callback,
            image_qos
        )
        
        self.get_logger().info('Segmentation Node initialized')
    
    def image_callback(self, msg: Image) -> None:
        """Process incoming image"""
        if self.model is None:
            return
        
        # Convert image
        try:
            image = self.cv_bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')
            return
        
        # Run segmentation
        segmentation, inference_time = self.model.segment(image)
        
        # Get drivable mask
        drivable_mask = self.model.get_drivable_mask(segmentation)
        
        # Extract drivable area features
        drivable_result = self.drivable_extractor.extract(drivable_mask)
        
        # Create header
        header = Header()
        header.stamp = msg.header.stamp
        header.frame_id = self.frame_id
        
        # Publish segmentation mask
        mask_msg = self.cv_bridge.cv2_to_imgmsg(segmentation, 'mono8')
        mask_msg.header = header
        self.mask_pub.publish(mask_msg)
        
        # Publish drivable mask
        drivable_msg = self.cv_bridge.cv2_to_imgmsg(drivable_result.mask, 'mono8')
        drivable_msg.header = header
        self.drivable_pub.publish(drivable_msg)
        
        # Publish colored visualization
        if self.publish_colored:
            colored = self.model.colorize_segmentation(segmentation)
            colored_msg = self.cv_bridge.cv2_to_imgmsg(colored, 'bgr8')
            colored_msg.header = header
            self.colored_pub.publish(colored_msg)
        
        # Publish drivable overlay
        if self.publish_overlay:
            overlay = self.drivable_extractor.visualize(
                image, drivable_result,
                show_mask=True,
                show_contours=True,
                show_center_line=True
            )
            
            # Add inference time
            import cv2
            cv2.putText(
                overlay, f"Seg: {inference_time:.1f}ms",
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                (0, 255, 0), 2
            )
            
            overlay_msg = self.cv_bridge.cv2_to_imgmsg(overlay, 'bgr8')
            overlay_msg.header = header
            self.overlay_pub.publish(overlay_msg)
        
        # Compute and publish steering suggestion
        if self.compute_steering and drivable_result.center_line is not None:
            steering = self.drivable_extractor.compute_steering_angle(
                drivable_result.center_line,
                image.shape[1]
            )
            steering_msg = Float32()
            steering_msg.data = steering
            self.steering_pub.publish(steering_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SegmentationNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
