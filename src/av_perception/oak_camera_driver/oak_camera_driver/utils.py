#!/usr/bin/env python3
"""
Utility functions for OAK Camera Driver
"""

import numpy as np
from typing import Dict, Any, Optional
from sensor_msgs.msg import CameraInfo, Image, Imu
from geometry_msgs.msg import Vector3, Quaternion
from std_msgs.msg import Header
from builtin_interfaces.msg import Time
import cv2


def create_camera_info(
    intrinsics: Dict[str, Any],
    header: Optional[Header] = None,
    frame_id: str = "camera_optical_frame"
) -> CameraInfo:
    """
    Create ROS2 CameraInfo message from intrinsics dictionary
    
    Args:
        intrinsics: Dictionary with fx, fy, cx, cy, width, height, K, D
        header: Optional ROS2 header
        frame_id: TF frame ID
        
    Returns:
        CameraInfo message
    """
    msg = CameraInfo()
    
    if header is not None:
        msg.header = header
    else:
        msg.header.frame_id = frame_id
    
    msg.width = intrinsics.get('width', 640)
    msg.height = intrinsics.get('height', 480)
    msg.distortion_model = intrinsics.get('distortion_model', 'plumb_bob')
    
    # Distortion coefficients
    D = intrinsics.get('D', [0.0, 0.0, 0.0, 0.0, 0.0])
    msg.d = D
    
    # Camera matrix K
    fx = intrinsics.get('fx', 500.0)
    fy = intrinsics.get('fy', 500.0)
    cx = intrinsics.get('cx', msg.width / 2)
    cy = intrinsics.get('cy', msg.height / 2)
    
    msg.k = [
        fx, 0.0, cx,
        0.0, fy, cy,
        0.0, 0.0, 1.0
    ]
    
    # Rectification matrix (identity for monocular)
    msg.r = [
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    ]
    
    # Projection matrix
    msg.p = [
        fx, 0.0, cx, 0.0,
        0.0, fy, cy, 0.0,
        0.0, 0.0, 1.0, 0.0
    ]
    
    return msg


def depth_to_pointcloud(
    depth_image: np.ndarray,
    camera_info: Dict[str, Any],
    rgb_image: Optional[np.ndarray] = None,
    max_depth: float = 15.0
) -> np.ndarray:
    """
    Convert depth image to 3D point cloud
    
    Args:
        depth_image: Depth image in millimeters (H, W)
        camera_info: Dictionary with fx, fy, cx, cy
        rgb_image: Optional RGB image for colored point cloud (H, W, 3)
        max_depth: Maximum depth in meters
        
    Returns:
        Point cloud as numpy array (N, 3) or (N, 6) if RGB provided
    """
    fx = camera_info.get('fx', 500.0)
    fy = camera_info.get('fy', 500.0)
    cx = camera_info.get('cx', depth_image.shape[1] / 2)
    cy = camera_info.get('cy', depth_image.shape[0] / 2)
    
    height, width = depth_image.shape
    
    # Create pixel coordinate grids
    u = np.arange(width)
    v = np.arange(height)
    u, v = np.meshgrid(u, v)
    
    # Convert depth to meters
    z = depth_image.astype(np.float32) / 1000.0
    
    # Filter invalid depths
    valid_mask = (z > 0.1) & (z < max_depth)
    
    # Calculate 3D coordinates
    x = (u - cx) * z / fx
    y = (v - cy) * z / fy
    
    # Extract valid points
    points = np.stack([x[valid_mask], y[valid_mask], z[valid_mask]], axis=-1)
    
    if rgb_image is not None and rgb_image.shape[:2] == depth_image.shape:
        colors = rgb_image[valid_mask] / 255.0
        points = np.hstack([points, colors])
    
    return points


def numpy_to_image_msg(
    image: np.ndarray,
    header: Optional[Header] = None,
    encoding: str = "bgr8",
    frame_id: str = "camera_optical_frame"
) -> Image:
    """
    Convert numpy array to ROS2 Image message
    
    Args:
        image: Image as numpy array
        header: Optional ROS2 header
        encoding: Image encoding (bgr8, rgb8, mono8, 16UC1, etc.)
        frame_id: TF frame ID
        
    Returns:
        Image message
    """
    msg = Image()
    
    if header is not None:
        msg.header = header
    else:
        msg.header.frame_id = frame_id
    
    if len(image.shape) == 2:
        msg.height, msg.width = image.shape
        msg.step = msg.width * image.dtype.itemsize
    else:
        msg.height, msg.width, channels = image.shape
        msg.step = msg.width * channels * image.dtype.itemsize
    
    msg.encoding = encoding
    msg.is_bigendian = False
    msg.data = image.tobytes()
    
    return msg


def imu_data_to_msg(
    imu_data: Dict[str, Any],
    header: Optional[Header] = None,
    frame_id: str = "imu_link"
) -> Imu:
    """
    Convert IMU data dictionary to ROS2 Imu message
    
    Args:
        imu_data: Dictionary with accelerometer, gyroscope, rotation data
        header: Optional ROS2 header
        frame_id: TF frame ID
        
    Returns:
        Imu message
    """
    msg = Imu()
    
    if header is not None:
        msg.header = header
    else:
        msg.header.frame_id = frame_id
    
    # Angular velocity (gyroscope)
    if 'gyroscope' in imu_data:
        gyro = imu_data['gyroscope']
        msg.angular_velocity.x = float(gyro.get('x', 0.0))
        msg.angular_velocity.y = float(gyro.get('y', 0.0))
        msg.angular_velocity.z = float(gyro.get('z', 0.0))
    
    # Linear acceleration (accelerometer)
    if 'accelerometer' in imu_data:
        accel = imu_data['accelerometer']
        msg.linear_acceleration.x = float(accel.get('x', 0.0))
        msg.linear_acceleration.y = float(accel.get('y', 0.0))
        msg.linear_acceleration.z = float(accel.get('z', 0.0))
    
    # Orientation (rotation vector to quaternion)
    if 'rotation' in imu_data:
        rot = imu_data['rotation']
        msg.orientation.x = float(rot.get('i', 0.0))
        msg.orientation.y = float(rot.get('j', 0.0))
        msg.orientation.z = float(rot.get('k', 0.0))
        msg.orientation.w = float(rot.get('real', 1.0))
    
    # Covariance (set to -1 if unknown)
    msg.orientation_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
    msg.angular_velocity_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
    msg.linear_acceleration_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
    
    return msg


def colorize_depth(
    depth_image: np.ndarray,
    min_depth: float = 0.3,
    max_depth: float = 10.0,
    colormap: int = cv2.COLORMAP_JET
) -> np.ndarray:
    """
    Colorize depth image for visualization
    
    Args:
        depth_image: Depth image in millimeters
        min_depth: Minimum depth in meters
        max_depth: Maximum depth in meters
        colormap: OpenCV colormap
        
    Returns:
        Colorized depth image (H, W, 3)
    """
    # Convert to meters and normalize
    depth_m = depth_image.astype(np.float32) / 1000.0
    depth_norm = np.clip((depth_m - min_depth) / (max_depth - min_depth), 0, 1)
    depth_uint8 = (depth_norm * 255).astype(np.uint8)
    
    # Apply colormap
    colored = cv2.applyColorMap(depth_uint8, colormap)
    
    # Set invalid depths to black
    colored[depth_image == 0] = [0, 0, 0]
    
    return colored
