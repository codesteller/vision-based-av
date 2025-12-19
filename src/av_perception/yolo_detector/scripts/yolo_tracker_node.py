#!/usr/bin/env python3
"""
YOLO Tracker Node - Object detection with tracking.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from visualization_msgs.msg import MarkerArray, Marker
from adas_interfaces.msg import DetectionArray, Detection
from cv_bridge import CvBridge
import cv2
import numpy as np
from typing import Dict, List, Tuple
import time


class SimpleTracker:
    """Simple IOU-based tracker for object tracking."""
    
    def __init__(self, max_age: int = 30, min_hits: int = 3, iou_threshold: float = 0.3):
        self.max_age = max_age
        self.min_hits = min_hits
        self.iou_threshold = iou_threshold
        self.tracks: Dict[int, dict] = {}
        self.next_id = 0
        
    def _iou(self, box1: np.ndarray, box2: np.ndarray) -> float:
        """Calculate IoU between two boxes [x1, y1, x2, y2]."""
        x1 = max(box1[0], box2[0])
        y1 = max(box1[1], box2[1])
        x2 = min(box1[2], box2[2])
        y2 = min(box1[3], box2[3])
        
        inter = max(0, x2 - x1) * max(0, y2 - y1)
        area1 = (box1[2] - box1[0]) * (box1[3] - box1[1])
        area2 = (box2[2] - box2[0]) * (box2[3] - box2[1])
        union = area1 + area2 - inter
        
        return inter / union if union > 0 else 0
        
    def update(self, detections: List[dict]) -> List[dict]:
        """Update tracker with new detections."""
        tracked = []
        
        # Match detections to existing tracks
        det_boxes = np.array([[d['x_min'], d['y_min'], d['x_max'], d['y_max']] 
                              for d in detections]) if detections else np.array([])
        
        # Simple greedy matching
        matched_tracks = set()
        matched_dets = set()
        
        for det_idx, det in enumerate(detections):
            best_iou = 0
            best_track_id = None
            det_box = np.array([det['x_min'], det['y_min'], det['x_max'], det['y_max']])
            
            for track_id, track in self.tracks.items():
                if track_id in matched_tracks:
                    continue
                iou = self._iou(det_box, track['box'])
                if iou > best_iou and iou >= self.iou_threshold:
                    best_iou = iou
                    best_track_id = track_id
                    
            if best_track_id is not None:
                # Update existing track
                self.tracks[best_track_id]['box'] = det_box
                self.tracks[best_track_id]['age'] = 0
                self.tracks[best_track_id]['hits'] += 1
                self.tracks[best_track_id]['class_name'] = det['class_name']
                self.tracks[best_track_id]['confidence'] = det['confidence']
                matched_tracks.add(best_track_id)
                matched_dets.add(det_idx)
                
                if self.tracks[best_track_id]['hits'] >= self.min_hits:
                    tracked.append({
                        **det,
                        'track_id': best_track_id,
                        'is_tracked': True
                    })
                    
        # Create new tracks for unmatched detections
        for det_idx, det in enumerate(detections):
            if det_idx not in matched_dets:
                det_box = np.array([det['x_min'], det['y_min'], det['x_max'], det['y_max']])
                self.tracks[self.next_id] = {
                    'box': det_box,
                    'age': 0,
                    'hits': 1,
                    'class_name': det['class_name'],
                    'confidence': det['confidence']
                }
                self.next_id += 1
                
        # Age tracks and remove old ones
        tracks_to_remove = []
        for track_id in self.tracks:
            if track_id not in matched_tracks:
                self.tracks[track_id]['age'] += 1
                if self.tracks[track_id]['age'] > self.max_age:
                    tracks_to_remove.append(track_id)
                    
        for track_id in tracks_to_remove:
            del self.tracks[track_id]
            
        return tracked


class YoloTrackerNode(Node):
    """ROS2 node for YOLO detection with tracking."""
    
    def __init__(self):
        super().__init__('yolo_tracker_node')
        
        # Declare parameters
        self.declare_parameter('model_path', 'yolov8s.pt')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('nms_threshold', 0.4)
        self.declare_parameter('device', 'cuda:0')
        self.declare_parameter('track_max_age', 30)
        self.declare_parameter('track_min_hits', 3)
        self.declare_parameter('track_iou_threshold', 0.3)
        
        # Get parameters
        self.model_path = self.get_parameter('model_path').value
        self.conf_thresh = self.get_parameter('confidence_threshold').value
        self.nms_thresh = self.get_parameter('nms_threshold').value
        self.device = self.get_parameter('device').value
        
        # Initialize tracker
        max_age = self.get_parameter('track_max_age').value
        min_hits = self.get_parameter('track_min_hits').value
        iou_thresh = self.get_parameter('track_iou_threshold').value
        self.tracker = SimpleTracker(max_age, min_hits, iou_thresh)
        
        # Initialize model (lazy loading)
        self.model = None
        self.bridge = CvBridge()
        
        # QoS profile
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            'camera/rgb/image_raw',
            self.image_callback,
            qos
        )
        
        # Publishers
        self.detection_pub = self.create_publisher(DetectionArray, 'detection/tracked', 10)
        self.image_pub = self.create_publisher(Image, 'detection/image_tracked', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'detection/markers', 10)
        
        self.get_logger().info(f'YOLO Tracker node initialized with model: {self.model_path}')
        
    def _load_model(self):
        """Lazy load the YOLO model."""
        if self.model is None:
            try:
                from ultralytics import YOLO
                self.model = YOLO(self.model_path)
                self.model.to(self.device)
                self.get_logger().info(f'Model loaded on {self.device}')
            except Exception as e:
                self.get_logger().error(f'Failed to load model: {e}')
                
    def image_callback(self, msg: Image):
        """Process incoming image with detection and tracking."""
        self._load_model()
        if self.model is None:
            return
            
        try:
            # Convert ROS image to OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            
            # Run detection
            results = self.model(cv_image, conf=self.conf_thresh, verbose=False)
            
            # Parse detections
            detections = []
            if len(results) > 0 and results[0].boxes is not None:
                boxes = results[0].boxes
                for i in range(len(boxes)):
                    box = boxes.xyxy[i].cpu().numpy()
                    conf = float(boxes.conf[i].cpu().numpy())
                    cls = int(boxes.cls[i].cpu().numpy())
                    
                    detections.append({
                        'x_min': float(box[0]),
                        'y_min': float(box[1]),
                        'x_max': float(box[2]),
                        'y_max': float(box[3]),
                        'confidence': conf,
                        'class_id': cls,
                        'class_name': self.model.names[cls]
                    })
                    
            # Update tracker
            tracked = self.tracker.update(detections)
            
            # Publish detection array
            det_array = DetectionArray()
            det_array.header = msg.header
            
            for det in tracked:
                d = Detection()
                d.header = msg.header
                d.id = det['track_id']
                d.class_name = det['class_name']
                d.class_id = det['class_id']
                d.confidence = det['confidence']
                d.x_min = det['x_min']
                d.y_min = det['y_min']
                d.x_max = det['x_max']
                d.y_max = det['y_max']
                d.is_tracked = True
                det_array.detections.append(d)
                
            self.detection_pub.publish(det_array)
            
            # Draw and publish annotated image
            for det in tracked:
                x1, y1 = int(det['x_min']), int(det['y_min'])
                x2, y2 = int(det['x_max']), int(det['y_max'])
                
                # Color based on track ID
                color = ((det['track_id'] * 50) % 255, 
                        (det['track_id'] * 80) % 255, 
                        (det['track_id'] * 110) % 255)
                
                cv2.rectangle(cv_image, (x1, y1), (x2, y2), color, 2)
                label = f"ID:{det['track_id']} {det['class_name']} {det['confidence']:.2f}"
                cv2.putText(cv_image, label, (x1, y1 - 10),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
                           
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, 'bgr8'))
            
            # Publish markers
            self._publish_markers(tracked, msg.header)
            
        except Exception as e:
            self.get_logger().error(f'Detection error: {e}')
            
    def _publish_markers(self, tracked: List[dict], header):
        """Publish visualization markers."""
        marker_array = MarkerArray()
        
        # Clear previous markers
        clear_marker = Marker()
        clear_marker.header = header
        clear_marker.action = Marker.DELETEALL
        marker_array.markers.append(clear_marker)
        
        for i, det in enumerate(tracked):
            marker = Marker()
            marker.header = header
            marker.ns = 'tracked_objects'
            marker.id = det['track_id']
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            # Estimate 3D position (simplified)
            cx = (det['x_min'] + det['x_max']) / 2 / 640 - 0.5
            cy = (det['y_min'] + det['y_max']) / 2 / 480 - 0.5
            
            marker.pose.position.x = 5.0  # Fixed distance
            marker.pose.position.y = -cx * 5.0
            marker.pose.position.z = -cy * 3.0
            marker.pose.orientation.w = 1.0
            
            marker.scale.x = 1.0
            marker.scale.y = 1.0
            marker.scale.z = 1.0
            
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 0.7
            
            marker.lifetime.sec = 0
            marker.lifetime.nanosec = 100000000
            
            marker_array.markers.append(marker)
            
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = YoloTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
