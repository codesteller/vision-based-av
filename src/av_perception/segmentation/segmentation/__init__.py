# Segmentation Package
# Semantic segmentation for drivable area detection

from .segmentation_model import SegmentationModel
from .drivable_area import DrivableAreaExtractor

__all__ = ['SegmentationModel', 'DrivableAreaExtractor']
__version__ = '0.1.0'
