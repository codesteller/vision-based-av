# YOLO Detector Package
# YOLOv11s object detection with TensorRT optimization

from .yolo_inference import YOLODetector
from .detection_types import Detection, DetectionResult
from .tracker import ByteTracker

__all__ = ['YOLODetector', 'Detection', 'DetectionResult', 'ByteTracker']
__version__ = '0.1.0'
