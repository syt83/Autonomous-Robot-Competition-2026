"""출발 지점 정밀 도착: 출발할 때 찍은 라이다 스캔에 지금 스캔을 맞춰(ICP) 출발 지점 기준 위치를 직접 잰다.

오도메트리는 주행하는 동안 어긋나고, 지도 방식의 위치 보정은 지도 칸(5 cm)보다 정확할 수 없다.
출발 지점 주변의 벽은 출발할 때와 돌아올 때 같은 자리에 있으므로, 두 스캔의 벽 점을 겹치면 mm 단위로 맞는다.
오도메트리 오차와 무관하게 "출발 자세 기준 지금 자세"가 나온다.

- 출발할 때 로봇이 출발 위치 근처(ref_radius)에 있는 동안의 스캔 몇 장을 모아 기준 점 집합으로 둔다.
- 복귀하다가 출발 위치가 homing_radius 안으로 들어오면, 스캔마다 ICP로 자세를 구한다.
  기준 점과 잘 겹치지 않으면(벽이 바뀌었거나 보이는 벽이 부족하면) 쓰지 않고 오도메트리 값을 그대로 쓴다.
- 큐브를 든 그리퍼 등 기준 스캔에 없는 점은 짝이 없는 점으로 걸러진다 (ICP가 거리 문턱을 3 cm까지 줄여 가며 맞춘다).
- 한 방향으로 곧게 이어진 통로 한가운데처럼 통로 방향 위치가 안 보이는 곳에서는 그 방향 보정이 없다.

ROS에 의존하지 않는다. numpy를 쓴다.
"""
import math
from dataclasses import dataclass

import numpy as np

from robot_navigation.gap_follower import GapConfig, _wrap


@dataclass
class HomingConfig:
    homing_radius: float = 0.6        # 출발 위치가 이 거리 안이면 스캔 맞추기로 자세를 잰다 (m)
    homing_ref_scans: float = 3.0     # 출발할 때 모아 둘 기준 스캔 수
    homing_ref_radius: float = 0.05   # 기준 스캔은 출발 위치에서 이 거리 안에 있는 동안만 모은다 (m)
    homing_gate: float = 0.25         # 처음에 짝으로 인정하는 점 사이 최대 거리 (m). 반복하며 줄인다
    homing_inlier: float = 0.6        # 맞춘 뒤 이 비율 이상의 점이 기준과 3 cm 안에 겹쳐야 쓴다
    homing_rms: float = 0.015         # 겹친 점의 평균 제곱근 오차가 이보다 작아야 쓴다 (m)
    homing_near: float = 0.0          # 0보다 크면 정면 ±60도에서 이보다 가까운 점을 뺀다 (m). 0이면 안 뺀다: 출발 지점이 코너면 앞벽이 가까워서 빼면 위치가 안 보인다
    homing_tolerance: float = 0.004   # 스캔 맞추기로 잰 자세일 때 도착으로 보는 거리 (m)
    # 오도메트리를 믿지 않고 출발점 알아보기: 오도메트리가 크게 어긋나면(바퀴가 떠서 헛돎, 큐브를 끌며 미끄러짐) 출발점에 와도
    # "멀다"고 보고 위 맞추기를 하지 않았다 (2026-10-27 실기: 실제로는 출발점 6 cm, 오도메트리는 1.9 m).
    # 복귀 중에는 지금 스캔의 거리 분포가 출발 스캔과 비슷하면 여러 방향에서 ICP를 시도해, 확실히 맞으면 출발점으로 본다.
    homing_sig_max: float = 0.10      # 거리 분포(10~90% 분위수) 평균 차이가 이보다 작아야 후보 (m)
    homing_global_inlier: float = 0.9  # 후보를 출발점으로 인정할 겹침 비율
    homing_global_rms: float = 0.012   # 그때 오차 상한 (m)
    homing_global_hits: float = 2.0    # 연속으로 이만큼 맞아야 인정
    homing_global_period: float = 0.3  # 후보 검사 최소 간격 (초). Pi 계산량을 줄인다
    # 생김새가 같은 다른 곳을 출발점으로 오인하지 않도록, 방향이 오도메트리 방향(IMU)과 이 각도 안에서 맞을 때만 인정한다.
    # 경기장은 중앙 기준 점대칭이라 상대 출발 코너가 우리 출발점과 같아 보이지만 방향이 180도 다르다.
    # 시뮬레이션 고리 통로(네 변이 같음)에서 다른 변을 출발점으로 오인했다.
    homing_global_yaw_deg: float = 30.0
    # 오도메트리 위치와 이 거리(m) 넘게 다른 지점은 인정하지 않는다. 점대칭인 상대 출발 코너는 4 m 이상 떨어져 있다.
    homing_global_dist: float = 3.0


def scan_points(ranges, angle_min, inc, range_min, cfg: GapConfig, max_range=3.0):
    """스캔을 로봇 기준 (x 앞, y 왼쪽) 점으로. 유효한 광선만."""
    r = np.asarray(ranges, dtype=np.float64)
    i = np.arange(len(r))
    yaw = math.radians(cfg.scan_yaw_deg) + cfg.scan_direction * (angle_min + i * inc)
    ang = np.arctan2(np.sin(yaw), np.cos(yaw))
    ok = np.isfinite(r) & (r >= max(range_min, cfg.self_filter_range)) & (r <= max_range)
    return ang[ok], r[ok]


def icp(ref, cur, init, gate0=0.25, gate1=0.03, iters=30):
    """cur(로봇 기준 점)를 ref(출발 기준 좌표 점)에 맞추는 자세 (x, y, yaw)와 (겹친 비율, 오차). 못 맞추면 None."""
    x, y, th = init
    if len(cur) < 30 or len(ref) < 30:
        return None
    for k in range(iters):
        gate = max(gate1, gate0 * 0.8 ** k)
        c, s = math.cos(th), math.sin(th)
        pts = np.column_stack([c * cur[:, 0] - s * cur[:, 1] + x, s * cur[:, 0] + c * cur[:, 1] + y])
        d2 = ((pts[:, None, :] - ref[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(axis=1)
        dmin = np.sqrt(d2[np.arange(len(pts)), j])
        m = dmin < gate
        if m.sum() < 30:
            return None
        P, Q = pts[m], ref[j[m]]
        mp, mq = P.mean(0), Q.mean(0)
        H = (P - mp).T @ (Q - mq)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        cd, sd = math.cos(dth), math.sin(dth)
        t = mq - np.array([cd * mp[0] - sd * mp[1], sd * mp[0] + cd * mp[1]])
        x, y = cd * x - sd * y + t[0], sd * x + cd * y + t[1]
        th += dth
        if abs(t).max() < 1e-4 and abs(dth) < 1e-4 and gate <= gate1:
            break
    c, s = math.cos(th), math.sin(th)
    pts = np.column_stack([c * cur[:, 0] - s * cur[:, 1] + x, s * cur[:, 0] + c * cur[:, 1] + y])
    d = np.sqrt(((pts[:, None, :] - ref[None, :, :]) ** 2).sum(-1).min(axis=1))
    inl = d < 0.03
    if inl.sum() < 20:
        return None
    return (x, y, _wrap(th)), (float(inl.mean()), float(np.sqrt((d[inl] ** 2).mean())))


class HomeLocator:
    """출발 스캔을 모아 두고(collect), 복귀 중 출발 기준 자세를 잰다(locate). 좌표는 출발 자세가 원점·방향 0."""

    def __init__(self, cfg: GapConfig, hcfg: HomingConfig):
        self.cfg, self.hcfg = cfg, hcfg
        self.ref = np.zeros((0, 2))
        self.n_ref = 0
        self.last_quality = None
        self.ref_sig = None
        self.global_hits = 0
        self.last_global = -1e9

    def reset(self):
        self.ref = np.zeros((0, 2))
        self.n_ref = 0
        self.ref_sig = None
        self.global_hits = 0
        self.last_global = -1e9

    def _signature(self, ranges, angle_min, inc, range_min):
        """방향과 무관한 스캔 특징: 유효 거리의 10~90% 분위수."""
        _, r = scan_points(ranges, angle_min, inc, range_min, self.cfg)
        return np.percentile(r, np.arange(10, 100, 10)) if len(r) > 50 else None

    @property
    def ready(self):
        return self.n_ref >= 1 and len(self.ref) >= 60

    def _points(self, ranges, angle_min, inc, range_min):
        ang, r = scan_points(ranges, angle_min, inc, range_min, self.cfg)
        if self.hcfg.homing_near > 0.0:
            near = (np.abs(ang) < math.radians(60)) & (r < self.hcfg.homing_near)
            ang, r = ang[~near], r[~near]
        return np.column_stack([r * np.cos(ang), r * np.sin(ang)])

    def collect(self, ranges, angle_min, inc, range_min, rel):
        """출발 직후 스캔을 기준에 더한다. rel = 출발 자세 기준 로봇 자세 (x, y, yaw). 모았으면 False."""
        if self.n_ref >= self.hcfg.homing_ref_scans or math.hypot(rel[0], rel[1]) > self.hcfg.homing_ref_radius:
            return self.n_ref < self.hcfg.homing_ref_scans
        p = self._points(ranges, angle_min, inc, range_min)
        c, s = math.cos(rel[2]), math.sin(rel[2])
        world = np.column_stack([c * p[:, 0] - s * p[:, 1] + rel[0], s * p[:, 0] + c * p[:, 1] + rel[1]])
        self.ref = np.vstack([self.ref, world])
        self.n_ref += 1
        sig = self._signature(ranges, angle_min, inc, range_min)
        if sig is not None:
            self.ref_sig = sig if self.ref_sig is None else (self.ref_sig * (self.n_ref - 1) + sig) / self.n_ref
        return True

    def locate(self, ranges, angle_min, inc, range_min, guess_rel):
        """출발 기준 자세를 잰다. 믿을 수 있으면 (x, y, yaw), 아니면 None. guess_rel은 오도메트리·지도로 본 자세."""
        h = self.hcfg
        if not self.ready or math.hypot(guess_rel[0], guess_rel[1]) > h.homing_radius:
            return None
        cur = self._points(ranges, angle_min, inc, range_min)
        cur = cur[::2] if len(cur) > 220 else cur
        ref = self.ref[::max(1, len(self.ref) // 500)]
        out = icp(ref, cur, guess_rel, gate0=h.homing_gate)
        if out is None:
            return None
        pose, (inlier, rms) = out
        self.last_quality = (inlier, rms)
        if inlier < h.homing_inlier or rms > h.homing_rms:
            return None
        # 예측에서 너무 크게 벗어난 값은 잘못 맞은 것으로 본다
        if math.hypot(pose[0] - guess_rel[0], pose[1] - guess_rel[1]) > h.homing_gate:
            return None
        return pose

    def locate_global(self, ranges, angle_min, inc, range_min, t, guess_yaw):
        """오도메트리 없이 출발점인지 알아본다. 확실하면 출발 기준 자세 (x, y, yaw), 아니면 None.

        거리 분포가 출발 스캔과 비슷한 스캔만 오도메트리 방향(guess_yaw, 출발 기준) 근처에서 ICP를 시작해 보고,
        방향이 그 근처이고 겹침·오차 기준을 연속으로 넘으면 인정한다. 위치는 오도메트리를 믿지 않는다.
        """
        h = self.hcfg
        if not self.ready or self.ref_sig is None or t - self.last_global < h.homing_global_period:
            return None
        self.last_global = t
        sig = self._signature(ranges, angle_min, inc, range_min)
        if sig is None or float(np.mean(np.abs(sig - self.ref_sig))) > h.homing_sig_max:
            self.global_hits = 0
            return None
        cur = self._points(ranges, angle_min, inc, range_min)
        cur = cur[::3] if len(cur) > 200 else cur
        ref = self.ref[::max(1, len(self.ref) // 400)]
        best = None
        gate = math.radians(h.homing_global_yaw_deg)
        for dth in (0.0, -gate, gate):
            out = icp(ref, cur, (0.0, 0.0, guess_yaw + dth), gate0=0.3, iters=20)
            if out is not None and abs(_wrap(out[0][2] - guess_yaw)) > gate:
                continue
            if out is not None and (best is None or out[1][0] - 5 * out[1][1] > best[1][0] - 5 * best[1][1]):
                best = out
        if best is None or best[1][0] < h.homing_global_inlier or best[1][1] > h.homing_global_rms \
                or math.hypot(best[0][0], best[0][1]) > h.homing_radius:
            self.global_hits = 0
            return None
        self.global_hits += 1
        self.last_quality = best[1]
        return best[0] if self.global_hits >= h.homing_global_hits else None
