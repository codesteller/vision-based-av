#!/usr/bin/env python3
"""
Detection data types for YOLO detector
"""

from dataclasses import dataclass, field
from typing import List, Optional, Tuple
import numpy as np


@dataclass
class Detection:
    """Single object detection"""
    class_id: int
    class_name: str
    confidence: float
    bbox: Tuple[int, int, int, int]  # x, y, width, height
    bbox_xyxy: Tuple[int, int, int, int]  # x1, y1, x2, y2
    center: Tuple[int, int]  # center x, y
    
    # 3D position (if depth available)
    position_3d: Optional[Tuple[float, float, float]] = None  # x, y, z in meters
    distance: Optional[float] = None  # distance in meters
    
    # Tracking
    track_id: int = -1
    track_age: int = 0
    
    def to_dict(self) -> dict:
        """Convert to dictionary"""
        return {
            'class_id': self.class_id,
            'class_name': self.class_name,
            'confidence': self.confidence,
            'bbox': self.bbox,
            'bbox_xyxy': self.bbox_xyxy,
            'center': self.center,
            'position_3d': self.position_3d,
            'distance': self.distance,
            'track_id': self.track_id,
            'track_age': self.track_age
        }


@dataclass
class DetectionResult:
    """Result from YOLO detection"""
    detections: List[Detection] = field(default_factory=list)
    inference_time_ms: float = 0.0
    image_width: int = 0
    image_height: int = 0
    timestamp: float = 0.0
    
    def filter_by_class(self, class_ids: List[int]) -> 'DetectionResult':
        """Filter detections by class IDs"""
        filtered = [d for d in self.detections if d.class_id in class_ids]
        return DetectionResult(
            detections=filtered,
            inference_time_ms=self.inference_time_ms,
            image_width=self.image_width,
            image_height=self.image_height,
            timestamp=self.timestamp
        )
    
    def filter_by_confidence(self, min_confidence: float) -> 'DetectionResult':
        """Filter detections by minimum confidence"""
        filtered = [d for d in self.detections if d.confidence >= min_confidence]
        return DetectionResult(
            detections=filtered,
            inference_time_ms=self.inference_time_ms,
            image_width=self.image_width,
            image_height=self.image_height,
            timestamp=self.timestamp
        )
    
    def get_closest_detection(self) -> Optional[Detection]:
        """Get the closest detected object"""
        valid_detections = [d for d in self.detections if d.distance is not None]
        if not valid_detections:
            return None
        return min(valid_detections, key=lambda d: d.distance)
    
    def __len__(self) -> int:
        return len(self.detections)
    
    def __iter__(self):
        return iter(self.detections)


# COCO class names for YOLOv11
COCO_CLASSES = [
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck',
    'boat', 'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench',
    'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra',
    'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove',
    'skateboard', 'surfboard', 'tennis racket', 'bottle', 'wine glass', 'cup',
    'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear', 'hair drier',
    'toothbrush'
]

# AV-relevant classes
AV_CLASSES = {
    0: 'person',
    1: 'bicycle',
    2: 'car',
    3: 'motorcycle',
    5: 'bus',
    7: 'truck',
    9: 'traffic light',
    11: 'stop sign',
}

AV_CLASS_IDS = list(AV_CLASSES.keys())
