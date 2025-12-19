#!/usr/bin/env python3
"""
Semantic Segmentation Model with TensorRT Support
Optimized for NVIDIA Jetson AGX Orin
"""

import numpy as np
import cv2
import time
from typing import Optional, Tuple, List
from pathlib import Path
from dataclasses import dataclass
from enum import Enum


class ModelType(Enum):
    """Supported segmentation model types"""
    DEEPLABV3 = "deeplabv3"
    BISENETV2 = "bisenetv2"
    PIDNET = "pidnet"
    YOLOSEG = "yoloseg"


@dataclass
class SegmentationConfig:
    """Configuration for segmentation model"""
    model_type: ModelType = ModelType.DEEPLABV3
    model_path: str = ""
    input_size: Tuple[int, int] = (512, 512)
    device: str = "cuda:0"
    half_precision: bool = True
    use_tensorrt: bool = True
    num_classes: int = 19  # Cityscapes
    drivable_class_ids: List[int] = None  # Road class IDs
    
    def __post_init__(self):
        if self.drivable_class_ids is None:
            # Default: road (0) and sidewalk (1) from Cityscapes
            self.drivable_class_ids = [0, 1]


# Cityscapes class definitions
CITYSCAPES_CLASSES = [
    'road', 'sidewalk', 'building', 'wall', 'fence', 'pole',
    'traffic light', 'traffic sign', 'vegetation', 'terrain',
    'sky', 'person', 'rider', 'car', 'truck', 'bus',
    'train', 'motorcycle', 'bicycle'
]

# Color palette for visualization (Cityscapes)
CITYSCAPES_COLORS = np.array([
    [128, 64, 128],   # road
    [244, 35, 232],   # sidewalk
    [70, 70, 70],     # building
    [102, 102, 156],  # wall
    [190, 153, 153],  # fence
    [153, 153, 153],  # pole
    [250, 170, 30],   # traffic light
    [220, 220, 0],    # traffic sign
    [107, 142, 35],   # vegetation
    [152, 251, 152],  # terrain
    [70, 130, 180],   # sky
    [220, 20, 60],    # person
    [255, 0, 0],      # rider
    [0, 0, 142],      # car
    [0, 0, 70],       # truck
    [0, 60, 100],     # bus
    [0, 80, 100],     # train
    [0, 0, 230],      # motorcycle
    [119, 11, 32],    # bicycle
], dtype=np.uint8)


class SegmentationModel:
    """
    Semantic Segmentation Model
    
    Supports multiple backends:
    - PyTorch with torchvision models
    - TensorRT for Jetson optimization
    - ONNX Runtime
    """
    
    def __init__(self, config: Optional[SegmentationConfig] = None):
        """
        Initialize segmentation model
        
        Args:
            config: Model configuration
        """
        self.config = config or SegmentationConfig()
        self.model = None
        self.preprocessor = None
        self.class_names = CITYSCAPES_CLASSES
        self.colors = CITYSCAPES_COLORS
        
        self._load_model()
    
    def _load_model(self) -> None:
        """Load segmentation model based on configuration"""
        if self.config.model_type == ModelType.DEEPLABV3:
            self._load_deeplabv3()
        elif self.config.model_type == ModelType.YOLOSEG:
            self._load_yoloseg()
        else:
            self._load_deeplabv3()  # Default
    
    def _load_deeplabv3(self) -> None:
        """Load DeepLabV3 model from torchvision"""
        try:
            import torch
            import torchvision.models.segmentation as seg_models
            from torchvision import transforms
            
            print("Loading DeepLabV3-MobileNetV3 model...")
            
            # Use MobileNetV3 backbone for speed
            self.model = seg_models.deeplabv3_mobilenet_v3_large(
                weights='DEFAULT',
                weights_backbone='DEFAULT'
            )
            
            # Set to evaluation mode
            self.model.eval()
            
            # Move to GPU
            if 'cuda' in self.config.device:
                self.model = self.model.to(self.config.device)
                if self.config.half_precision:
                    self.model = self.model.half()
            
            # Preprocessing
            self.preprocessor = transforms.Compose([
                transforms.ToPILImage(),
                transforms.Resize(self.config.input_size),
                transforms.ToTensor(),
                transforms.Normalize(
                    mean=[0.485, 0.456, 0.406],
                    std=[0.229, 0.224, 0.225]
                ),
            ])
            
            # Warmup
            self._warmup()
            
            print("DeepLabV3 model loaded successfully")
            
        except Exception as e:
            print(f"Failed to load DeepLabV3: {e}")
            self.model = None
    
    def _load_yoloseg(self) -> None:
        """Load YOLOv8/v11 segmentation model"""
        try:
            from ultralytics import YOLO
            
            model_path = self.config.model_path or "yolov11s-seg.pt"
            print(f"Loading YOLO segmentation model: {model_path}")
            
            # Check for TensorRT engine
            if self.config.use_tensorrt:
                engine_path = Path(model_path).with_suffix('.engine')
                if engine_path.exists():
                    model_path = str(engine_path)
            
            self.model = YOLO(model_path)
            
            # Warmup
            self._warmup()
            
            print("YOLO segmentation model loaded")
            
        except Exception as e:
            print(f"Failed to load YOLO seg: {e}")
            self.model = None
    
    def _warmup(self, iterations: int = 3) -> None:
        """Warmup model with dummy inference"""
        if self.model is None:
            return
        
        dummy = np.zeros(
            (self.config.input_size[1], self.config.input_size[0], 3),
            dtype=np.uint8
        )
        
        for _ in range(iterations):
            self.segment(dummy)
        
        print("Model warmup complete")
    
    def segment(self, image: np.ndarray) -> Tuple[np.ndarray, float]:
        """
        Run semantic segmentation on image
        
        Args:
            image: BGR image (H, W, 3)
            
        Returns:
            Tuple of (segmentation_mask, inference_time_ms)
            segmentation_mask: (H, W) with class IDs
        """
        if self.model is None:
            return np.zeros(image.shape[:2], dtype=np.uint8), 0.0
        
        start_time = time.perf_counter()
        
        if self.config.model_type == ModelType.YOLOSEG:
            mask = self._segment_yolo(image)
        else:
            mask = self._segment_deeplabv3(image)
        
        inference_time = (time.perf_counter() - start_time) * 1000
        
        return mask, inference_time
    
    def _segment_deeplabv3(self, image: np.ndarray) -> np.ndarray:
        """Run DeepLabV3 segmentation"""
        import torch
        
        original_size = image.shape[:2]
        
        # Preprocess
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        input_tensor = self.preprocessor(rgb).unsqueeze(0)
        
        if 'cuda' in self.config.device:
            input_tensor = input_tensor.to(self.config.device)
            if self.config.half_precision:
                input_tensor = input_tensor.half()
        
        # Inference
        with torch.no_grad():
            output = self.model(input_tensor)['out']
        
        # Get predictions
        pred = output.argmax(1).squeeze().cpu().numpy().astype(np.uint8)
        
        # Resize to original
        mask = cv2.resize(
            pred,
            (original_size[1], original_size[0]),
            interpolation=cv2.INTER_NEAREST
        )
        
        return mask
    
    def _segment_yolo(self, image: np.ndarray) -> np.ndarray:
        """Run YOLO segmentation"""
        results = self.model.predict(image, verbose=False)
        
        if results[0].masks is None:
            return np.zeros(image.shape[:2], dtype=np.uint8)
        
        # Combine all masks
        masks = results[0].masks.data.cpu().numpy()
        classes = results[0].boxes.cls.cpu().numpy().astype(int)
        
        combined = np.zeros(image.shape[:2], dtype=np.uint8)
        
        for mask, cls in zip(masks, classes):
            resized = cv2.resize(mask, (image.shape[1], image.shape[0]))
            combined[resized > 0.5] = cls
        
        return combined
    
    def get_drivable_mask(
        self,
        segmentation: np.ndarray,
        drivable_ids: Optional[List[int]] = None
    ) -> np.ndarray:
        """
        Extract binary drivable area mask from segmentation
        
        Args:
            segmentation: Segmentation mask with class IDs
            drivable_ids: List of drivable class IDs (default: road, sidewalk)
            
        Returns:
            Binary mask (255 = drivable, 0 = not drivable)
        """
        if drivable_ids is None:
            drivable_ids = self.config.drivable_class_ids
        
        drivable = np.zeros(segmentation.shape, dtype=np.uint8)
        
        for class_id in drivable_ids:
            drivable[segmentation == class_id] = 255
        
        return drivable
    
    def colorize_segmentation(self, segmentation: np.ndarray) -> np.ndarray:
        """
        Colorize segmentation mask for visualization
        
        Args:
            segmentation: Segmentation mask with class IDs
            
        Returns:
            Colored visualization (H, W, 3)
        """
        colored = np.zeros((*segmentation.shape, 3), dtype=np.uint8)
        
        for class_id in range(len(self.colors)):
            colored[segmentation == class_id] = self.colors[class_id]
        
        return colored
    
    def overlay_segmentation(
        self,
        image: np.ndarray,
        segmentation: np.ndarray,
        alpha: float = 0.5
    ) -> np.ndarray:
        """
        Overlay segmentation on original image
        
        Args:
            image: Original BGR image
            segmentation: Segmentation mask
            alpha: Overlay transparency
            
        Returns:
            Overlaid image
        """
        colored = self.colorize_segmentation(segmentation)
        overlaid = cv2.addWeighted(image, 1 - alpha, colored, alpha, 0)
        return overlaid
