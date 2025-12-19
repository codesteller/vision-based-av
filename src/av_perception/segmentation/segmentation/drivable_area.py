#!/usr/bin/env python3
"""
Drivable Area Extraction and Processing
"""

import numpy as np
import cv2
from typing import Tuple, Optional, List
from dataclasses import dataclass


@dataclass
class DrivableAreaResult:
    """Result from drivable area extraction"""
    mask: np.ndarray  # Binary mask (255 = drivable)
    contours: List[np.ndarray]  # Contour polygons
    largest_contour: Optional[np.ndarray]  # Main drivable area
    center_line: Optional[np.ndarray]  # Center line points
    area_ratio: float  # Ratio of drivable area to image
    
    def get_boundary_points(self, num_points: int = 50) -> np.ndarray:
        """Get evenly spaced boundary points"""
        if self.largest_contour is None:
            return np.array([])
        
        # Resample contour
        contour = self.largest_contour.squeeze()
        if len(contour) < num_points:
            return contour
        
        indices = np.linspace(0, len(contour) - 1, num_points, dtype=int)
        return contour[indices]


class DrivableAreaExtractor:
    """
    Extracts and processes drivable area from segmentation masks
    """
    
    def __init__(
        self,
        min_area_ratio: float = 0.05,
        morph_kernel_size: int = 5,
        smooth_contours: bool = True
    ):
        """
        Initialize extractor
        
        Args:
            min_area_ratio: Minimum area ratio for valid contour
            morph_kernel_size: Kernel size for morphological operations
            smooth_contours: Whether to smooth contour boundaries
        """
        self.min_area_ratio = min_area_ratio
        self.morph_kernel_size = morph_kernel_size
        self.smooth_contours = smooth_contours
        
        self.kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (morph_kernel_size, morph_kernel_size)
        )
    
    def extract(self, drivable_mask: np.ndarray) -> DrivableAreaResult:
        """
        Extract drivable area information from binary mask
        
        Args:
            drivable_mask: Binary mask (255 = drivable)
            
        Returns:
            DrivableAreaResult with processed information
        """
        h, w = drivable_mask.shape[:2]
        total_area = h * w
        
        # Clean up mask with morphological operations
        cleaned = self._clean_mask(drivable_mask)
        
        # Find contours
        contours, _ = cv2.findContours(
            cleaned,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )
        
        # Filter and sort contours by area
        valid_contours = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area / total_area >= self.min_area_ratio:
                if self.smooth_contours:
                    epsilon = 0.005 * cv2.arcLength(contour, True)
                    contour = cv2.approxPolyDP(contour, epsilon, True)
                valid_contours.append(contour)
        
        valid_contours.sort(key=cv2.contourArea, reverse=True)
        
        # Get largest contour
        largest = valid_contours[0] if valid_contours else None
        
        # Calculate center line
        center_line = None
        if largest is not None:
            center_line = self._compute_center_line(cleaned, h)
        
        # Calculate area ratio
        drivable_area = np.sum(cleaned > 0)
        area_ratio = drivable_area / total_area
        
        return DrivableAreaResult(
            mask=cleaned,
            contours=valid_contours,
            largest_contour=largest,
            center_line=center_line,
            area_ratio=area_ratio
        )
    
    def _clean_mask(self, mask: np.ndarray) -> np.ndarray:
        """Apply morphological operations to clean mask"""
        # Close small holes
        cleaned = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        
        # Remove small noise
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, self.kernel)
        
        return cleaned
    
    def _compute_center_line(
        self,
        mask: np.ndarray,
        height: int,
        num_points: int = 20
    ) -> np.ndarray:
        """
        Compute center line of drivable area
        
        Scans from bottom to top and finds center point at each row
        """
        center_points = []
        
        # Sample rows from bottom to top
        rows = np.linspace(height - 1, height // 3, num_points, dtype=int)
        
        for row in rows:
            row_data = mask[row, :]
            drivable_cols = np.where(row_data > 0)[0]
            
            if len(drivable_cols) > 0:
                center_x = (drivable_cols[0] + drivable_cols[-1]) // 2
                center_points.append([center_x, row])
        
        return np.array(center_points) if center_points else np.array([])
    
    def get_lookahead_point(
        self,
        center_line: np.ndarray,
        current_y: int,
        lookahead_distance: int = 100
    ) -> Optional[Tuple[int, int]]:
        """
        Get lookahead point on center line for path following
        
        Args:
            center_line: Center line points
            current_y: Current y position (bottom of image)
            lookahead_distance: Pixels ahead to look
            
        Returns:
            (x, y) lookahead point or None
        """
        if len(center_line) == 0:
            return None
        
        target_y = current_y - lookahead_distance
        
        # Find point closest to target y
        for point in center_line:
            if point[1] <= target_y:
                return tuple(point)
        
        # Return furthest point if target not reached
        return tuple(center_line[-1])
    
    def compute_steering_angle(
        self,
        center_line: np.ndarray,
        image_width: int,
        lookahead_rows: int = 5
    ) -> float:
        """
        Compute suggested steering angle from center line deviation
        
        Args:
            center_line: Center line points
            image_width: Image width
            lookahead_rows: Number of rows ahead to consider
            
        Returns:
            Steering angle in radians (negative = left, positive = right)
        """
        if len(center_line) < lookahead_rows:
            return 0.0
        
        # Get lookahead points
        lookahead_points = center_line[:lookahead_rows]
        avg_x = np.mean(lookahead_points[:, 0])
        
        # Calculate deviation from center
        center_x = image_width / 2
        deviation = (avg_x - center_x) / (image_width / 2)
        
        # Map to steering angle (simple proportional)
        max_angle = 0.5  # radians (~28 degrees)
        steering = deviation * max_angle
        
        return float(steering)
    
    def visualize(
        self,
        image: np.ndarray,
        result: DrivableAreaResult,
        show_mask: bool = True,
        show_contours: bool = True,
        show_center_line: bool = True,
        mask_alpha: float = 0.3
    ) -> np.ndarray:
        """
        Visualize drivable area on image
        
        Args:
            image: Original BGR image
            result: DrivableAreaResult
            show_mask: Show filled drivable area
            show_contours: Show contour boundaries
            show_center_line: Show center line
            mask_alpha: Mask transparency
            
        Returns:
            Visualized image
        """
        output = image.copy()
        
        # Show filled mask
        if show_mask:
            mask_colored = np.zeros_like(output)
            mask_colored[result.mask > 0] = [0, 255, 0]  # Green
            output = cv2.addWeighted(output, 1, mask_colored, mask_alpha, 0)
        
        # Show contours
        if show_contours and result.contours:
            cv2.drawContours(output, result.contours, -1, (0, 255, 255), 2)
        
        # Show center line
        if show_center_line and result.center_line is not None and len(result.center_line) > 1:
            points = result.center_line.reshape(-1, 1, 2).astype(np.int32)
            cv2.polylines(output, [points], False, (255, 0, 0), 3)
            
            # Draw points
            for point in result.center_line:
                cv2.circle(output, tuple(point.astype(int)), 4, (0, 0, 255), -1)
        
        # Add area ratio text
        text = f"Drivable: {result.area_ratio * 100:.1f}%"
        cv2.putText(
            output, text,
            (10, 60),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7,
            (0, 255, 0), 2
        )
        
        return output
