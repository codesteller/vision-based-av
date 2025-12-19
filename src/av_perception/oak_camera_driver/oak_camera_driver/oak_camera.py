#!/usr/bin/env python3
"""
OAK-D Lite Camera Interface Class
Provides abstraction for OAK-D Lite camera operations using DepthAI SDK
"""

import depthai as dai
import numpy as np
from typing import Tuple, Optional, Dict, Any
from dataclasses import dataclass
from enum import Enum


class Resolution(Enum):
    """Supported camera resolutions"""
    RES_1080P = (1920, 1080)
    RES_720P = (1280, 720)
    RES_480P = (640, 480)
    RES_400P = (640, 400)
    RES_THE_1080_P = dai.ColorCameraProperties.SensorResolution.THE_1080_P
    RES_THE_720_P = dai.ColorCameraProperties.SensorResolution.THE_720_P
    RES_THE_480_P = dai.ColorCameraProperties.SensorResolution.THE_480_P


@dataclass
class CameraConfig:
    """Configuration for OAK-D Lite camera"""
    rgb_resolution: Resolution = Resolution.RES_1080P
    depth_resolution: Resolution = Resolution.RES_400P
    fps: int = 30
    enable_imu: bool = True
    enable_depth: bool = True
    enable_rgb: bool = True
    depth_align: bool = True  # Align depth to RGB
    extended_disparity: bool = False
    subpixel: bool = True
    lr_check: bool = True  # Left-right consistency check
    confidence_threshold: int = 200
    median_filter: dai.MedianFilter = dai.MedianFilter.KERNEL_7x7


class OakCamera:
    """
    OAK-D Lite Camera Interface
    
    Provides synchronized RGB, depth, and IMU data streams from OAK-D Lite camera.
    Optimized for real-time autonomous vehicle perception.
    """
    
    def __init__(self, config: Optional[CameraConfig] = None):
        """
        Initialize OAK-D Lite camera interface
        
        Args:
            config: Camera configuration. Uses defaults if None.
        """
        self.config = config or CameraConfig()
        self.pipeline: Optional[dai.Pipeline] = None
        self.device: Optional[dai.Device] = None
        
        # Output queues
        self.rgb_queue = None
        self.depth_queue = None
        self.imu_queue = None
        
        # Camera intrinsics
        self.rgb_intrinsics: Optional[np.ndarray] = None
        self.depth_intrinsics: Optional[np.ndarray] = None
        
        self._create_pipeline()
    
    def _create_pipeline(self) -> None:
        """Create DepthAI pipeline for OAK-D Lite"""
        self.pipeline = dai.Pipeline()
        
        # Define sources
        if self.config.enable_rgb:
            self._setup_rgb_camera()
        
        if self.config.enable_depth:
            self._setup_stereo_depth()
        
        if self.config.enable_imu:
            self._setup_imu()
    
    def _setup_rgb_camera(self) -> None:
        """Setup RGB camera node"""
        cam_rgb = self.pipeline.create(dai.node.ColorCamera)
        xout_rgb = self.pipeline.create(dai.node.XLinkOut)
        xout_rgb.setStreamName("rgb")
        
        # Configure RGB camera
        cam_rgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        cam_rgb.setInterleaved(False)
        cam_rgb.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        cam_rgb.setFps(self.config.fps)
        cam_rgb.setIspScale(2, 3)  # Scale down for performance
        
        # Link to output
        cam_rgb.isp.link(xout_rgb.input)
        
        self._cam_rgb = cam_rgb
    
    def _setup_stereo_depth(self) -> None:
        """Setup stereo depth pipeline"""
        # Define mono cameras
        mono_left = self.pipeline.create(dai.node.MonoCamera)
        mono_right = self.pipeline.create(dai.node.MonoCamera)
        stereo = self.pipeline.create(dai.node.StereoDepth)
        xout_depth = self.pipeline.create(dai.node.XLinkOut)
        xout_depth.setStreamName("depth")
        
        # Configure mono cameras
        mono_left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        mono_left.setCamera("left")
        mono_left.setFps(self.config.fps)
        
        mono_right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        mono_right.setCamera("right")
        mono_right.setFps(self.config.fps)
        
        # Configure stereo depth
        stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
        stereo.initialConfig.setMedianFilter(self.config.median_filter)
        stereo.setLeftRightCheck(self.config.lr_check)
        stereo.setExtendedDisparity(self.config.extended_disparity)
        stereo.setSubpixel(self.config.subpixel)
        
        if self.config.depth_align and hasattr(self, '_cam_rgb'):
            stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
        
        # Set confidence threshold
        config = stereo.initialConfig.get()
        config.postProcessing.thresholdFilter.minRange = 200  # mm
        config.postProcessing.thresholdFilter.maxRange = 15000  # mm (15m)
        stereo.initialConfig.set(config)
        
        # Link nodes
        mono_left.out.link(stereo.left)
        mono_right.out.link(stereo.right)
        stereo.depth.link(xout_depth.input)
        
        self._stereo = stereo
    
    def _setup_imu(self) -> None:
        """Setup IMU node"""
        imu = self.pipeline.create(dai.node.IMU)
        xout_imu = self.pipeline.create(dai.node.XLinkOut)
        xout_imu.setStreamName("imu")
        
        # Configure IMU
        imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER_RAW, 200)
        imu.enableIMUSensor(dai.IMUSensor.GYROSCOPE_RAW, 200)
        imu.enableIMUSensor(dai.IMUSensor.ROTATION_VECTOR, 100)
        imu.setBatchReportThreshold(1)
        imu.setMaxBatchReports(10)
        
        # Link to output
        imu.out.link(xout_imu.input)
    
    def start(self) -> bool:
        """
        Start the camera and begin streaming
        
        Returns:
            True if camera started successfully
        """
        try:
            self.device = dai.Device(self.pipeline)
            
            # Get output queues
            if self.config.enable_rgb:
                self.rgb_queue = self.device.getOutputQueue(
                    name="rgb", maxSize=4, blocking=False
                )
            
            if self.config.enable_depth:
                self.depth_queue = self.device.getOutputQueue(
                    name="depth", maxSize=4, blocking=False
                )
            
            if self.config.enable_imu:
                self.imu_queue = self.device.getOutputQueue(
                    name="imu", maxSize=50, blocking=False
                )
            
            # Get camera calibration
            self._load_calibration()
            
            return True
            
        except Exception as e:
            print(f"Failed to start camera: {e}")
            return False
    
    def _load_calibration(self) -> None:
        """Load camera calibration data"""
        if self.device is None:
            return
        
        calib_data = self.device.readCalibration()
        
        # RGB camera intrinsics
        if self.config.enable_rgb:
            self.rgb_intrinsics = np.array(
                calib_data.getCameraIntrinsics(
                    dai.CameraBoardSocket.CAM_A,
                    resizeWidth=1280,
                    resizeHeight=720
                )
            )
        
        # Depth camera intrinsics (right mono camera)
        if self.config.enable_depth:
            self.depth_intrinsics = np.array(
                calib_data.getCameraIntrinsics(
                    dai.CameraBoardSocket.CAM_C,
                    resizeWidth=640,
                    resizeHeight=400
                )
            )
    
    def get_rgb_frame(self) -> Optional[np.ndarray]:
        """
        Get latest RGB frame
        
        Returns:
            RGB image as numpy array (H, W, 3) or None
        """
        if self.rgb_queue is None:
            return None
        
        in_rgb = self.rgb_queue.tryGet()
        if in_rgb is not None:
            return in_rgb.getCvFrame()
        return None
    
    def get_depth_frame(self) -> Optional[np.ndarray]:
        """
        Get latest depth frame
        
        Returns:
            Depth image as numpy array (H, W) in millimeters or None
        """
        if self.depth_queue is None:
            return None
        
        in_depth = self.depth_queue.tryGet()
        if in_depth is not None:
            return in_depth.getFrame()
        return None
    
    def get_imu_data(self) -> Optional[Dict[str, Any]]:
        """
        Get latest IMU data
        
        Returns:
            Dictionary with accelerometer, gyroscope, and rotation data or None
        """
        if self.imu_queue is None:
            return None
        
        in_imu = self.imu_queue.tryGet()
        if in_imu is not None:
            imu_packets = in_imu.packets
            if len(imu_packets) > 0:
                packet = imu_packets[-1]  # Get latest
                return {
                    'accelerometer': {
                        'x': packet.acceleroMeter.x,
                        'y': packet.acceleroMeter.y,
                        'z': packet.acceleroMeter.z,
                        'timestamp': packet.acceleroMeter.getTimestampDevice()
                    },
                    'gyroscope': {
                        'x': packet.gyroscope.x,
                        'y': packet.gyroscope.y,
                        'z': packet.gyroscope.z,
                        'timestamp': packet.gyroscope.getTimestampDevice()
                    },
                    'rotation': {
                        'i': packet.rotationVector.i,
                        'j': packet.rotationVector.j,
                        'k': packet.rotationVector.k,
                        'real': packet.rotationVector.real,
                        'timestamp': packet.rotationVector.getTimestampDevice()
                    }
                }
        return None
    
    def get_synchronized_frames(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[Dict]]:
        """
        Get synchronized RGB, depth, and IMU data
        
        Returns:
            Tuple of (rgb_frame, depth_frame, imu_data)
        """
        rgb = self.get_rgb_frame()
        depth = self.get_depth_frame()
        imu = self.get_imu_data()
        return rgb, depth, imu
    
    def get_camera_info(self, camera: str = 'rgb') -> Dict[str, Any]:
        """
        Get camera intrinsic parameters
        
        Args:
            camera: 'rgb' or 'depth'
            
        Returns:
            Dictionary with camera info (fx, fy, cx, cy, etc.)
        """
        intrinsics = self.rgb_intrinsics if camera == 'rgb' else self.depth_intrinsics
        
        if intrinsics is None:
            return {}
        
        return {
            'fx': intrinsics[0, 0],
            'fy': intrinsics[1, 1],
            'cx': intrinsics[0, 2],
            'cy': intrinsics[1, 2],
            'width': 1280 if camera == 'rgb' else 640,
            'height': 720 if camera == 'rgb' else 400,
            'distortion_model': 'plumb_bob',
            'D': [0.0, 0.0, 0.0, 0.0, 0.0],  # OAK cameras are rectified
            'K': intrinsics.flatten().tolist()
        }
    
    def stop(self) -> None:
        """Stop the camera and release resources"""
        if self.device is not None:
            self.device.close()
            self.device = None
        
        self.rgb_queue = None
        self.depth_queue = None
        self.imu_queue = None
    
    def __enter__(self):
        self.start()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        self.stop()
        return False
