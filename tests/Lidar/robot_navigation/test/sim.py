"""시험용 2D 시뮬레이터: 선분 벽으로 된 코스에서 가상 라이다 스캔을 만들고 로봇을 움직인다.

라이다는 로봇 중심, 정면 기준(scan_yaw 0)으로 N개 광선을 쏜다. 로봇은 차동 구동(전진·회전)으로
dt마다 움직인다. 벽과의 거리가 ROBOT_HALF_WIDTH보다 작아지면 충돌로 기록한다.
"""
import math

N = 430
ANGLE_MIN = -math.pi
INC = 2 * math.pi / N
RANGE_MIN = 0.1
ROBOT_HALF_WIDTH = 0.09   # TB3 burger 반폭


def scan(world, pose, max_range=12.0):
    x0, y0, th = pose
    out = []
    for i in range(N):
        a = th + ANGLE_MIN + i * INC
        dx, dy = math.cos(a), math.sin(a)
        best = max_range
        for (x1, y1), (x2, y2) in world:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            px, py = x1 - x0, y1 - y0
            t = (px * ey - py * ex) / den
            u = (px * dy - py * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        out.append(best)
    return out


def wall_distance(world, x, y):
    best = math.inf
    for (x1, y1), (x2, y2) in world:
        ex, ey = x2 - x1, y2 - y1
        L2 = ex * ex + ey * ey
        u = max(0.0, min(1.0, ((x - x1) * ex + (y - y1) * ey) / L2)) if L2 else 0.0
        best = min(best, math.hypot(x - (x1 + u * ex), y - (y1 + u * ey)))
    return best


def move(pose, v, w, dt):
    x, y, th = pose
    return (x + v * math.cos(th) * dt, y + v * math.sin(th) * dt,
            math.atan2(math.sin(th + w * dt), math.cos(th + w * dt)))


def box(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


def ring(outer=2.0, width=0.4):
    """가운데가 막힌 정사각형 고리 통로 (폭 width). 원점이 바깥 사각형의 왼쪽 아래."""
    return box(0, 0, outer, outer) + box(width, width, outer - width, outer - width)
