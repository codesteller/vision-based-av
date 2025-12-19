#!/usr/bin/env python3
"""
YOLOv11s Inference Engine with TensorRT Optimization
Optimized for NVIDIA Jetson AGX Orin
"""

import numpy as np
import cv2
import time
from typing import List, Optional, Tuple, Union
from pathlib import Path
from dataclasses import dataclass

from .detection_types import Detection, DetectionResult, COCO_CLASSES


@dataclass
class YOLOConfig:
    """Configuration for YOLO detector"""
    model_path: str = "yolov11s.pt"
    confidence_threshold: float = 0.5
    nms_threshold: float = 0.45
    input_size: Tuple[int, int] = (640, 640)
    device: str = "cuda:0"  # cuda:0 for Jetson
    half_precision: bool = True  # FP16 for Jetson
    use_tensorrt: bool = True
    max_detections: int = 100
    classes: Optional[List[int]] = None  # Filter specific classes


class YOLODetector:
    """
    YOLOv11s Object Detector
    
    Supports:
    - PyTorch inference
    - TensorRT acceleration (recommended for Jetson)
    - ONNX Runtime
    """
    
    def __init__(self, config: Optional[YOLOConfig] = None):
        """
        Initialize YOLO detector
        
        Args:
            config: Detector configuration
        """
        self.config = config or YOLOConfig()
        self.model = None
        self.class_names = COCO_CLASSES
        self._load_model()
    
    def _load_model(self) -> None:
        """Load YOLO model with appropriate backend"""
        try:
            from ultralytics import YOLO
            
            model_path = Path(self.config.model_path)
            
            # Check if TensorRT engine exists
            if self.config.use_tensorrt:
                engine_path = model_path.with_suffix('.engine')
                if engine_path.exists():
                    print(f"Loading TensorRT engine: {engine_path}")
                    self.model = YOLO(str(engine_path))
                else:
                    print(f"Loading model and exporting to TensorRT: {model_path}")
                    self.model = YOLO(str(model_path))
                    # Export to TensorRT (this happens once)
                    self._export_to_tensorrt()
            else:
                print(f"Loading PyTorch model: {model_path}")
                self.model = YOLO(str(model_path))
            
            # Warmup
            self._warmup()
            
        except ImportError:
            raise ImportError("Ultralytics package not found. Install with: pip install ultralytics")
        except Exception as e:
            raise RuntimeError(f"Failed to load YOLO model: {e}")
    
    def _export_to_tensorrt(self) -> None:
        """Export model to TensorRT engine for Jetson optimization"""
        if self.model is None:
            return
        
        print("Exporting to TensorRT (this may take a few minutes)...")
        try:
            self.model.export(
                format='engine',
                device=0,
                half=self.config.half_precision,
                imgsz=self.config.input_size[0],
                simplify=True,
                workspace=4  # GB
            )
            print("TensorRT export complete!")
        except Exception as e:
            print(f"TensorRT export failed: {e}")
            print("Falling back to PyTorch inference")
    
    def _warmup(self, iterations: int = 3) -> None:
        """Warmup model with dummy inference"""
        if self.model is None:
            return
        
        dummy_input = np.zeros(
            (self.config.input_size[1], self.config.input_size[0], 3),
            dtype=np.uint8
        )
        
        for _ in range(iterations):
            self.model.predict(
                dummy_input,
                verbose=False,
                conf=self.config.confidence_threshold
            )
        
        print("Model warmup complete")
    
    def detect(
        self,
        image: np.ndarray,
        depth_image: Optional[np.ndarray] = None,
        camera_intrinsics: Optional[dict] = None
    ) -> DetectionResult:
        """
        Run object detection on image
        
        Args:
            image: BGR image (H, W, 3)
            depth_image: Optional depth image in mm (H, W)
            camera_intrinsics: Optional camera intrinsics for 3D position
            
        Returns:
            DetectionResult with all detections
        """
        if self.model is None:
            return DetectionResult()
        
        start_time = time.perf_counter()
        
        # Run inference
        results = self.model.predict(
            image,
            verbose=False,
            conf=self.config.confidence_threshold,
            iou=self.config.nms_threshold,
            max_det=self.config.max_detections,
            classes=self.config.classes,
            device=self.config.device
        )
        
        inference_time = (time.perf_counter() - start_time) * 1000
        
        # Parse results
        detections = self._parse_results(
            results[0],
            image.shape[:2],
            depth_image,
            camera_intrinsics
        )
        
        return DetectionResult(
            detections=detections,
            inference_time_ms=inference_time,
            image_width=image.shape[1],
            image_height=image.shape[0],
            timestamp=time.time()
        )
    
    def _parse_results(
        self,
        result,
        image_shape: Tuple[int, int],
        depth_image: Optional[np.ndarray],
        camera_intrinsics: Optional[dict]
    ) -> List[Detection]:
        """Parse YOLO results into Detection objects"""
        detections = []
        
        if result.boxes is None:
            return detections
        
        boxes = result.boxes
        
        for i in range(len(boxes)):
            # Get bounding box
            xyxy = boxes.xyxy[i].cpu().numpy().astype(int)
            x1, y1, x2, y2 = xyxy
            
            # Calculate center and dimensions
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            w, h = x2 - x1, y2 - y1
            
            # Get class and confidence
            class_id = int(boxes.cls[i].cpu().numpy())
            confidence = float(boxes.conf[i].cpu().numpy())
            class_name = self.class_names[class_id] if class_id < len(self.class_names) else 'unknown'
            
            # Calculate 3D position if depth available
            position_3d = None
            distance = None
            
            if depth_image is not None and camera_intrinsics is not None:
                position_3d, distance = self._calculate_3d_position(
                    cx, cy, x1, y1, x2, y2,
                    depth_image, camera_intrinsics
                )
            
            detection = Detection(
                class_id=class_id,
                class_name=class_name,
                confidence=confidence,
                bbox=(x1, y1, w, h),
                bbox_xyxy=(x1, y1, x2, y2),
                center=(cx, cy),
                position_3d=position_3d,
                distance=distance
            )
            
            detections.append(detection)
        
        return detections
    
    def _calculate_3d_position(
        self,
        cx: int, cy: int,
        x1: int, y1: int, x2: int, y2: int,
        depth_image: np.ndarray,
        intrinsics: dict
    ) -> Tuple[Optional[Tuple[float, float, float]], Optional[float]]:
        """
        Calculate 3D position from depth
        
        Uses median depth in center region of bounding box
        """
        h, w = depth_image.shape[:2]
        
        # Clamp coordinates
        x1, x2 = max(0, x1), min(w, x2)
        y1, y2 = max(0, y1), min(h, y2)
        
        # Get center region (50% of bbox)
        margin_x = (x2 - x1) // 4
        margin_y = (y2 - y1) // 4
        roi_x1, roi_x2 = x1 + margin_x, x2 - margin_x
        roi_y1, roi_y2 = y1 + margin_y, y2 - margin_y
        
        # Extract depth ROI
        depth_roi = depth_image[roi_y1:roi_y2, roi_x1:roi_x2]
        
        # Get valid depths
        valid_depths = depth_roi[depth_roi > 0]
        
        if len(valid_depths) == 0:
            return None, None
        
        # Use median for robustness
        depth_mm = np.median(valid_depths)
        depth_m = depth_mm / 1000.0
        
        # Calculate 3D position using pinhole camera model
        fx = intrinsics.get('fx', 500.0)
        fy = intrinsics.get('fy', 500.0)
        cx_cam = intrinsics.get('cx', w / 2)
        cy_cam = intrinsics.get('cy', h / 2)
        
        # 3D position in camera frame
        x = (cx - cx_cam) * depth_m / fx
        y = (cy - cy_cam) * depth_m / fy
        z = depth_m
        
        return (x, y, z), depth_m
    
    def draw_detections(
        self,
        image: np.ndarray,
        detections: DetectionResult,
        show_distance: bool = True,
        show_confidence: bool = True,
        thickness: int = 2
    ) -> np.ndarray:
        """
        Draw detection boxes on image
        
        Args:
            image: Input image
            detections: Detection results
            show_distance: Show distance to objects
            show_confidence: Show confidence scores
            thickness: Line thickness
            
        Returns:
            Annotated image
        """
        output = image.copy()
        
        # Color palette for different classes
        colors = {
            'person': (0, 255, 0),      # Green
            'bicycle': (255, 255, 0),    # Cyan
            'car': (0, 0, 255),          # Red
            'motorcycle': (255, 0, 255), # Magenta
            'bus': (0, 165, 255),        # Orange
            'truck': (0, 128, 255),      # Orange-red
            'traffic light': (255, 255, 0),  # Yellow
            'stop sign': (0, 0, 255),    # Red
        }
        default_color = (255, 0, 0)  # Blue
        
        for det in detections:
            x1, y1, x2, y2 = det.bbox_xyxy
            color = colors.get(det.class_name, default_color)
            
            # Draw bounding box
            cv2.rectangle(output, (x1, y1), (x2, y2), color, thickness)
            
            # Build label
            label_parts = [det.class_name]
            
            if show_confidence:
                label_parts.append(f"{det.confidence:.2f}")
            
            if show_distance and det.distance is not None:
                label_parts.append(f"{det.distance:.1f}m")
            
            if det.track_id >= 0:
                label_parts.insert(0, f"ID:{det.track_id}")
            
            label = " | ".join(label_parts)
            
            # Draw label background
            (label_w, label_h), baseline = cv2.getTextSize(
                label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1
            )
            cv2.rectangle(
                output,
                (x1, y1 - label_h - 10),
                (x1 + label_w + 5, y1),
                color, -1
            )
            
            # Draw label text
            cv2.putText(
                output, label,
                (x1 + 2, y1 - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 255), 1, cv2.LINE_AA
            )
        
        # Draw inference time
        fps_text = f"Inference: {detections.inference_time_ms:.1f}ms"
        cv2.putText(
            output, fps_text,
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7,
            (0, 255, 0), 2, cv2.LINE_AA
        )
        
        return output
