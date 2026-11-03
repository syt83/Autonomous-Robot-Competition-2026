"""cube_detector 코어: ROS에 의존하지 않는 빨간 큐브 HSV 검출."""
from .hsv_detector import Candidate, HsvConfig, detect, load_config, red_mask

__all__ = ["Candidate", "HsvConfig", "detect", "load_config", "red_mask"]
