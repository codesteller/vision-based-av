#!/usr/bin/env python3
"""
ByteTrack-based object tracker for YOLO detections
Maintains object IDs across frames
"""

import numpy as np
from typing import List, Optional, Tuple
from dataclasses import dataclass, field
from collections import deque

from .detection_types import Detection, DetectionResult


@dataclass
class Track:
    """Single tracked object"""
    track_id: int
    class_id: int
    class_name: str
    bbox: Tuple[int, int, int, int]  # x, y, w, h
    confidence: float
    age: int = 0
    hits: int = 1
    time_since_update: int = 0
    position_history: deque = field(default_factory=lambda: deque(maxlen=30))
    velocity: Tuple[float, float] = (0.0, 0.0)
    
    def predict(self) -> Tuple[int, int, int, int]:
        """Predict next position based on velocity"""
        x, y, w, h = self.bbox
        vx, vy = self.velocity
        return (int(x + vx), int(y + vy), w, h)
    
    def update(self, detection: Detection) -> None:
        """Update track with new detection"""
        old_cx = self.bbox[0] + self.bbox[2] // 2
        old_cy = self.bbox[1] + self.bbox[3] // 2
        
        new_cx = detection.bbox[0] + detection.bbox[2] // 2
        new_cy = detection.bbox[1] + detection.bbox[3] // 2
        
        # Update velocity with smoothing
        alpha = 0.3
        self.velocity = (
            alpha * (new_cx - old_cx) + (1 - alpha) * self.velocity[0],
            alpha * (new_cy - old_cy) + (1 - alpha) * self.velocity[1]
        )
        
        self.bbox = detection.bbox
        self.confidence = detection.confidence
        self.hits += 1
        self.time_since_update = 0
        self.position_history.append((new_cx, new_cy))
    
    def mark_missed(self) -> None:
        """Mark track as missed in current frame"""
        self.time_since_update += 1
        self.age += 1


class ByteTracker:
    """
    Simple ByteTrack-style tracker for object tracking
    
    Matches detections to existing tracks using IoU and manages track lifecycle.
    """
    
    def __init__(
        self,
        max_age: int = 30,
        min_hits: int = 3,
        iou_threshold: float = 0.3,
        high_thresh: float = 0.5,
        low_thresh: float = 0.1
    ):
        """
        Initialize tracker
        
        Args:
            max_age: Maximum frames to keep track without detection
            min_hits: Minimum hits before track is confirmed
            iou_threshold: IoU threshold for matching
            high_thresh: High confidence threshold
            low_thresh: Low confidence threshold for second matching
        """
        self.max_age = max_age
        self.min_hits = min_hits
        self.iou_threshold = iou_threshold
        self.high_thresh = high_thresh
        self.low_thresh = low_thresh
        
        self.tracks: List[Track] = []
        self.next_id = 1
        self.frame_count = 0
    
    def update(self, detections: DetectionResult) -> DetectionResult:
        """
        Update tracker with new detections
        
        Args:
            detections: Detection results from detector
            
        Returns:
            Updated detections with track IDs
        """
        self.frame_count += 1
        
        if len(detections) == 0:
            # Mark all tracks as missed
            for track in self.tracks:
                track.mark_missed()
            self._remove_stale_tracks()
            return detections
        
        # Split detections by confidence
        high_conf = [d for d in detections if d.confidence >= self.high_thresh]
        low_conf = [d for d in detections if self.low_thresh <= d.confidence < self.high_thresh]
        
        # First association: high confidence detections
        unmatched_tracks = list(range(len(self.tracks)))
        unmatched_dets = list(range(len(high_conf)))
        matches = []
        
        if len(self.tracks) > 0 and len(high_conf) > 0:
            iou_matrix = self._compute_iou_matrix(
                [t.bbox for t in self.tracks],
                [d.bbox for d in high_conf]
            )
            matches, unmatched_tracks, unmatched_dets = self._hungarian_match(
                iou_matrix, self.iou_threshold
            )
        
        # Update matched tracks
        for track_idx, det_idx in matches:
            self.tracks[track_idx].update(high_conf[det_idx])
            high_conf[det_idx].track_id = self.tracks[track_idx].track_id
            high_conf[det_idx].track_age = self.tracks[track_idx].age
        
        # Second association: unmatched tracks with low confidence detections
        if len(unmatched_tracks) > 0 and len(low_conf) > 0:
            remaining_tracks = [self.tracks[i] for i in unmatched_tracks]
            iou_matrix = self._compute_iou_matrix(
                [t.bbox for t in remaining_tracks],
                [d.bbox for d in low_conf]
            )
            matches2, still_unmatched, _ = self._hungarian_match(
                iou_matrix, self.iou_threshold
            )
            
            for rel_track_idx, det_idx in matches2:
                actual_track_idx = unmatched_tracks[rel_track_idx]
                self.tracks[actual_track_idx].update(low_conf[det_idx])
                low_conf[det_idx].track_id = self.tracks[actual_track_idx].track_id
                low_conf[det_idx].track_age = self.tracks[actual_track_idx].age
            
            unmatched_tracks = [unmatched_tracks[i] for i in still_unmatched]
        
        # Mark unmatched tracks as missed
        for track_idx in unmatched_tracks:
            self.tracks[track_idx].mark_missed()
        
        # Create new tracks for unmatched high confidence detections
        for det_idx in unmatched_dets:
            det = high_conf[det_idx]
            new_track = Track(
                track_id=self.next_id,
                class_id=det.class_id,
                class_name=det.class_name,
                bbox=det.bbox,
                confidence=det.confidence
            )
            self.tracks.append(new_track)
            det.track_id = self.next_id
            det.track_age = 0
            self.next_id += 1
        
        # Remove stale tracks
        self._remove_stale_tracks()
        
        # Update detection results with track info
        tracked_detections = []
        for det in list(high_conf) + list(low_conf):
            if det.track_id >= 0:
                tracked_detections.append(det)
        
        return DetectionResult(
            detections=tracked_detections,
            inference_time_ms=detections.inference_time_ms,
            image_width=detections.image_width,
            image_height=detections.image_height,
            timestamp=detections.timestamp
        )
    
    def _compute_iou_matrix(
        self,
        boxes1: List[Tuple[int, int, int, int]],
        boxes2: List[Tuple[int, int, int, int]]
    ) -> np.ndarray:
        """Compute IoU matrix between two sets of boxes"""
        n, m = len(boxes1), len(boxes2)
        iou_matrix = np.zeros((n, m))
        
        for i, box1 in enumerate(boxes1):
            for j, box2 in enumerate(boxes2):
                iou_matrix[i, j] = self._compute_iou(box1, box2)
        
        return iou_matrix
    
    def _compute_iou(
        self,
        box1: Tuple[int, int, int, int],
        box2: Tuple[int, int, int, int]
    ) -> float:
        """Compute IoU between two boxes (x, y, w, h format)"""
        x1, y1, w1, h1 = box1
        x2, y2, w2, h2 = box2
        
        # Convert to xyxy
        ax1, ay1, ax2, ay2 = x1, y1, x1 + w1, y1 + h1
        bx1, by1, bx2, by2 = x2, y2, x2 + w2, y2 + h2
        
        # Intersection
        inter_x1 = max(ax1, bx1)
        inter_y1 = max(ay1, by1)
        inter_x2 = min(ax2, bx2)
        inter_y2 = min(ay2, by2)
        
        inter_area = max(0, inter_x2 - inter_x1) * max(0, inter_y2 - inter_y1)
        
        # Union
        area1 = w1 * h1
        area2 = w2 * h2
        union_area = area1 + area2 - inter_area
        
        if union_area == 0:
            return 0.0
        
        return inter_area / union_area
    
    def _hungarian_match(
        self,
        iou_matrix: np.ndarray,
        threshold: float
    ) -> Tuple[List[Tuple[int, int]], List[int], List[int]]:
        """
        Simple greedy matching (can be replaced with Hungarian algorithm)
        
        Returns:
            matches: List of (track_idx, det_idx) pairs
            unmatched_tracks: List of unmatched track indices
            unmatched_dets: List of unmatched detection indices
        """
        n, m = iou_matrix.shape
        matched_tracks = set()
        matched_dets = set()
        matches = []
        
        # Greedy matching by highest IoU
        while True:
            # Find best match
            best_iou = threshold
            best_i, best_j = -1, -1
            
            for i in range(n):
                if i in matched_tracks:
                    continue
                for j in range(m):
                    if j in matched_dets:
                        continue
                    if iou_matrix[i, j] > best_iou:
                        best_iou = iou_matrix[i, j]
                        best_i, best_j = i, j
            
            if best_i < 0:
                break
            
            matches.append((best_i, best_j))
            matched_tracks.add(best_i)
            matched_dets.add(best_j)
        
        unmatched_tracks = [i for i in range(n) if i not in matched_tracks]
        unmatched_dets = [j for j in range(m) if j not in matched_dets]
        
        return matches, unmatched_tracks, unmatched_dets
    
    def _remove_stale_tracks(self) -> None:
        """Remove tracks that have been missing too long"""
        self.tracks = [
            t for t in self.tracks
            if t.time_since_update <= self.max_age
        ]
    
    def get_confirmed_tracks(self) -> List[Track]:
        """Get tracks that have been confirmed (enough hits)"""
        return [t for t in self.tracks if t.hits >= self.min_hits]
    
    def reset(self) -> None:
        """Reset tracker state"""
        self.tracks = []
        self.next_id = 1
        self.frame_count = 0
