"""큐브 거리 추정. 바닥 기하와 큐브 폭 두 가지 방법을 둔다.

2026-10-24 데이터셋에서 바닥 기하는 1 m 이내에서 정확했고 2 m 이상에서 크게 틀어졌다.
먼 거리는 폭 기반이 더 나았지만, 큐브가 비스듬히 놓이면 폭이 넓어져 가까운 거리에서 틀린다.
"""
import math

CUBE_SIZE_MM = 50.0


def ground_distance_mm(v, height_mm, tilt_deg, fy, cy):
    """큐브 밑변 행 v로 렌즈에서 바닥 접점까지 수평 거리(mm)를 구한다.

    tilt_deg는 아래로 숙인 각도(도)다. 밑변이 수평선 위에 있으면 바닥 물체가 아니므로 None을 돌려준다.
    """
    angle = math.radians(tilt_deg) + math.atan((v - cy) / fy)
    if angle <= 0:
        return None
    return height_mm / math.tan(angle)


def width_distance_mm(width_px, fx, size_mm=CUBE_SIZE_MM):
    """큐브의 화면 폭(px)으로 거리(mm)를 구한다. 비스듬히 보이면 폭이 넓어져 거리가 짧게 나온다."""
    if width_px <= 0:
        return None
    return fx * size_mm / width_px


def tilt_from_sample_deg(v, distance_mm, height_mm, fy, cy):
    """거리를 아는 큐브의 밑변 행으로 카메라의 아래 기울기(도)를 역산한다."""
    return math.degrees(math.atan(height_mm / distance_mm)) - math.degrees(math.atan((v - cy) / fy))
