"""임무 1 가상 경기장: 격자 주행(grid_nav) + 큐브 접근(approach)을 실제 코드 그대로 돌려 본다.

  python3 src/mission1/mission1/sim/mission1_sim.py                 # 무작위 배치, 창을 띄워 실시간으로 본다
  python3 src/mission1/mission1/sim/mission1_sim.py --layout example  # 규정 그림 1 배치
  python3 src/mission1/mission1/sim/mission1_sim.py --seed 7 --speed 3  # 배치 고정, 3배속
  python3 src/mission1/mission1/sim/mission1_sim.py --runs 50 --speed 20  # 창으로 50판 차례로
  python3 src/mission1/mission1/sim/mission1_sim.py --runs 50 --headless  # 창 없이 50판 돌려 성공률만 본다

로봇에서 도는 것과 같은 코드:
  mission1/grid_nav.py (주행), cube_perception/approach.py (큐브 접근), 설정은 drive.yaml, grid_nav.yaml,
  approach.yaml을 그대로 읽는다. 라이다 스캔도 실제처럼 뒤로 돌아가고(scan_yaw 180) 좌우가 뒤집힌 순서로 만든다.

가상으로 만든 것 (실제와 다를 수 있음):
  라이다    YDLIDAR X4 Pro 흉내. 430점, 10 Hz, 거리 잡음 1 cm, 무효점 10%. 벽·장애물(높이 200 mm)만 보이고 큐브(50 mm)는 안 보인다
  오도메트리 test/sim.py DriftOdometry (level 1 = 2026-10-26 실측 70초에 약 10 cm)
  카메라    시야 69도, 큐브를 렌즈 앞 0.12~2.5 m에서 본다. 벽·장애물에 가리면 못 본다. 거리 잡음 1.5%
  그리퍼    큐브 중심이 그리퍼 안(끝에서 6.5 cm 깊이까지, 좌우 ±3.5 cm)에 있을 때 닫으면 잡힌다
  로봇      robot-status.md 실측: 가로 190 mm(넓은 바퀴, 2026-10-31), 세로 255 mm, 라이다 중심이 그리퍼 끝에서 뒤로 164 mm.
            회전 중심은 아직 재지 않아 라이다 중심으로 둔다. 몸체가 벽에 닿으면 그 자리에 멈추고 충돌로 센다
  상대 로봇은 없다.
"""
import argparse
import math
import random
import sys
import time
from dataclasses import fields
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
MISSION1 = HERE.parent
ROOT = MISSION1.parent                      # src/mission1
NAV = ROOT / 'robot_navigation'
CAM = ROOT / 'cube_perception'
sys.path[:0] = [str(HERE), str(MISSION1), str(NAV), str(NAV / 'test'), str(CAM)]

import arena  # noqa: E402
import sim as navsim  # noqa: E402  (src/mission1/robot_navigation/test/sim.py)
from cube_perception.approach import CUBE_TRACKING, Approach, ApproachConfig, scan_points  # noqa: E402
from robot_navigation.gap_follower import GapConfig, _wrap  # noqa: E402
from mission1.grid_nav import BLOCKED, FREE, GridNav, GridNavConfig  # noqa: E402

# ---- 로봇·센서 (robot-status.md, camera.yaml) ----
FRONT, REAR, HALF = 0.164, 0.091, 0.095       # 라이다 중심 기준 앞(그리퍼 끝)·뒤·반폭 (m)
JAW_DEPTH, JAW_HALF = 0.065, 0.035             # 큐브 중심이 들어갈 수 있는 그리퍼 안쪽 깊이·반폭
CAM_X, CAM_Y = 0.125, 0.061                    # 렌즈 위치 (lens_x는 아직 재지 않은 추정값)
CAM_HFOV = math.radians(69.0)
CAM_MIN, CAM_MAX = 0.12, 2.5
CUBE = 0.05
SCAN_HZ, CTRL_HZ, DT = 10.0, 20.0, 0.02
N_RAYS = 430



def body_hits(segs, pose):
    """몸체 직사각형(라이다 중심 기준 앞 FRONT, 뒤 REAR, 반폭 HALF)이 벽 선분과 겹치면 True.

    test/sim.py의 body_hits와 같은 계산이다. 그쪽은 몸체 크기가 모듈 상수라서, 바꾸면 B의 시험에도 영향이 가므로
    여기서는 크기를 인자로 받는 사본을 쓴다.
    """
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    for p, q in segs:
        a = ((p[0] - x) * c + (p[1] - y) * s, -(p[0] - x) * s + (p[1] - y) * c)
        b = ((q[0] - x) * c + (q[1] - y) * s, -(q[0] - x) * s + (q[1] - y) * c)
        t0, t1, dx, dy = 0.0, 1.0, b[0] - a[0], b[1] - a[1]
        hit = True
        for pp, qq in ((-dx, a[0] + REAR), (dx, FRONT - a[0]), (-dy, a[1] + HALF), (dy, HALF - a[1])):
            if pp == 0:
                if qq < 0:
                    hit = False
                    break
            else:
                r = qq / pp
                if pp < 0:
                    t0 = max(t0, r)
                else:
                    t1 = min(t1, r)
                if t0 > t1:
                    hit = False
                    break
        if hit:
            return True
    return False


def load(cls, path, node):
    with open(path) as f:
        p = yaml.safe_load(f)[node]['ros__parameters']
    names = {f.name for f in fields(cls)}
    return cls(**{k: float(v) for k, v in p.items() if k in names})


class CubeMsg:
    def __init__(self, state, x, y, confidence):
        self.state, self.x, self.y, self.confidence = state, x, y, confidence


def to_robot(pose, p):
    x, y, th = pose
    dx, dy = p[0] - x, p[1] - y
    return (math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy)


def to_world(pose, p):
    x, y, th = pose
    return (x + math.cos(th) * p[0] - math.sin(th) * p[1], y + math.sin(th) * p[0] + math.cos(th) * p[1])


def segments_cross(p, q, a, b):
    def orient(o, s, t):
        return (s[0] - o[0]) * (t[1] - o[1]) - (s[1] - o[1]) * (t[0] - o[0])
    d1, d2, d3, d4 = orient(a, b, p), orient(a, b, q), orient(p, q, a), orient(p, q, b)
    return d1 * d2 < 0 and d3 * d4 < 0


class World:
    """경기장 한 판."""

    def __init__(self, blocks, start, seed, odom_level=1.0, random_heading=False, max_return=10.0):
        self.rng = random.Random(seed)
        self.max_return = max_return
        self.blocks = blocks
        self.segs = arena.walls(blocks)
        self.start_cell = start
        cx, cy = arena.cell_center(start)
        # 규정 그림 1: (1,9)는 아래(남쪽), (9,1)은 위(북쪽)를 보고 놓인다. 사람이 놓는 오차 ±3 cm, ±10도
        base = -math.pi / 2 if start == arena.START_A else math.pi / 2
        if random_heading and self.rng.random() < 0.5:
            base = 0.0 if start == arena.START_A else math.pi
        # 사람은 몸체를 칸 가운데에 맞춰 놓는다. 라이다 중심은 몸체 중심보다 (FRONT - REAR) / 2만큼 뒤에 있다.
        th = _wrap(base + math.radians(self.rng.uniform(-10, 10)))
        back = (FRONT - REAR) / 2
        self.pose = (cx - back * math.cos(th) + self.rng.uniform(-0.03, 0.03),
                     cy - back * math.sin(th) + self.rng.uniform(-0.03, 0.03), th)
        self.p0 = self.pose
        self.odom = navsim.DriftOdometry((0.0, 0.0, 0.0), level=int(odom_level), seed=seed)
        self.cube = arena.cell_center(arena.GOAL)
        self.held = False
        self.collisions = 0
        self.in_contact = False
        # 라이다: 실제 스캔과 같은 순서 (scan_yaw 180, 각도가 시계 방향으로 는다)
        self.angle_min, self.inc = -math.pi, 2 * math.pi / N_RAYS
        self.scanner = navsim.FastScan(self.segs, N_RAYS)
        self.scanner.rel = np.array([_wrap(math.pi - (self.angle_min + i * self.inc)) for i in range(N_RAYS)])
        # 아레나 좌표(로봇 안) → 세계 좌표: 출발 모서리 원점, u·v 축 (grid_nav.fit_start와 같은 오른손 규칙)
        if start == arena.START_A:
            self.a_origin, self.eu, self.ev = (0.0, arena.SIDE), (0.0, -1.0), (1.0, 0.0)
        else:
            self.a_origin, self.eu, self.ev = (arena.SIDE, 0.0), (0.0, 1.0), (-1.0, 0.0)

    # ---- 좌표 변환 ----
    def arena_to_world(self, u, v):
        return (self.a_origin[0] + u * self.eu[0] + v * self.ev[0], self.a_origin[1] + u * self.eu[1] + v * self.ev[1])

    def arena_pose_to_world(self, pose):
        u, v, th = pose
        x, y = self.arena_to_world(u, v)
        d = (math.cos(th) * self.eu[0] + math.sin(th) * self.ev[0], math.cos(th) * self.eu[1] + math.sin(th) * self.ev[1])
        return (x, y, math.atan2(d[1], d[0]))

    def arena_cell_to_rule(self, i, j):
        x, y = self.arena_to_world((i + 0.5) * arena.CELL, (j + 0.5) * arena.CELL)
        return (int(x / arena.CELL) + 1, int(y / arena.CELL) + 1)

    # ---- 센서 ----
    def scan(self):
        r = np.array(self.scanner(self.pose, max_range=10.0))
        r = r + np.array([self.rng.gauss(0, 0.01) for _ in r])
        drop = np.array([self.rng.random() < 0.10 for _ in r])
        r[drop] = 0.0
        r[r > self.max_return] = 0.0     # 이보다 먼 점은 돌아오지 않음 (2026-11-04 대회장: 1.6 m 너머 반사 없음)
        return r.tolist()

    def camera(self):
        if self.held:
            return CubeMsg(3, 0.0, 0.0, 1.0)
        lens = to_world(self.pose, (CAM_X, CAM_Y))
        rel = to_robot(self.pose, self.cube)
        fwd = rel[0] - CAM_X                     # 렌즈 바로 아래 바닥 기준 전방 거리 (camera.yaml lens_x_mm 0과 같음)
        if fwd < CAM_MIN + CUBE / 2 or math.hypot(fwd, rel[1] - CAM_Y) > CAM_MAX:
            return CubeMsg(0, 0.0, 0.0, 0.0)
        if abs(math.atan2(rel[1] - CAM_Y, fwd)) > CAM_HFOV / 2:
            return CubeMsg(0, 0.0, 0.0, 0.0)
        if any(segments_cross(lens, self.cube, a, b) for a, b in self.segs):
            return CubeMsg(0, 0.0, 0.0, 0.0)
        return CubeMsg(CUBE_TRACKING, fwd * (1 + self.rng.gauss(0, 0.015)), rel[1] + self.rng.gauss(0, 0.01), 0.9)

    # ---- 움직임 ----
    def move(self, v, w, dt):
        new = navsim.move(self.pose, v, w, dt)
        if body_hits(self.segs, new):
            if not self.in_contact:
                self.collisions += 1
            self.in_contact = True
            new = (self.pose[0], self.pose[1], self.pose[2])   # 벽에 막혀 그 자리
            d, dth = 0.0, 0.0
        else:
            self.in_contact = False
            d, dth = v * dt, _wrap(new[2] - self.pose[2])
        self.pose = new
        self.odom.move(d, dth)
        self._cube_contact()

    def _cube_contact(self):
        """큐브가 그리퍼 안이면 그대로 두고, 몸체 앞면에 닿으면 앞으로 민다. 잡았으면 따라온다."""
        if self.held:
            self.cube = to_world(self.pose, (FRONT - JAW_DEPTH / 2, 0.0))
            return
        x, y = to_robot(self.pose, self.cube)
        h = CUBE / 2
        if not (-REAR - h < x < FRONT + h and abs(y) < HALF + h):
            return
        if abs(y) < JAW_HALF + 0.01:
            palm = FRONT - JAW_DEPTH
            if x < palm:
                x = palm                          # 그리퍼 안쪽 끝에 닿아 밀린다
        elif x > FRONT - 0.02:
            x = FRONT + h                         # 집게 바깥 면에 닿아 밀린다
        else:
            y = math.copysign(HALF + h, y)        # 옆면에 닿아 옆으로 밀린다
        self.cube = to_world(self.pose, (x, y))

    def try_grasp(self):
        x, y = to_robot(self.pose, self.cube)
        ok = FRONT - JAW_DEPTH - 0.005 <= x <= FRONT - 0.005 and abs(y) <= JAW_HALF
        self.held = ok
        return ok

    def at_start(self):
        """큐브가 출발 칸 안에 있는지 (규정: 큐브를 자기 시작 지점으로 운송)."""
        x0, y0, x1, y1 = arena.cell_box(self.start_cell)
        return x0 <= self.cube[0] <= x1 and y0 <= self.cube[1] <= y1


class Run:
    """한 판 진행: 센서 → 주행·접근 → 명령 선택(접근이 우선, twist_mux와 같음) → 움직임."""

    def __init__(self, world: World, gap: GapConfig, ncfg: GridNavConfig, acfg: ApproachConfig, time_limit=600.0):
        self.w, self.gap = world, gap
        self.nav = GridNav(gap, ncfg)
        self.captured_flag = False
        self.app = Approach(acfg, on_captured=self._on_captured)
        self.t, self.time_limit = 0.0, time_limit
        self.cmd_nav = (0.0, 0.0)
        self.cmd = (0.0, 0.0)
        self.next_scan = 0.0
        self.next_ctrl = 0.0
        self.last_scan = None
        self.points = []
        self.trail = [world.pose[:2]]
        self.result = None
        self.log = []
        self.nav.start()
        self.app.start()

    def _on_captured(self):
        self.captured_flag = True

    def odom_pose(self):
        return self.w.odom.pose

    def step(self):
        w = self.w
        if self.t >= self.next_scan:
            self.next_scan += 1.0 / SCAN_HZ
            r = w.scan()
            self.last_scan = r
            self.nav.observe(r, w.angle_min, w.inc, 0.1, self.odom_pose())
            self.points = scan_points(r, w.angle_min, w.inc, 0.1, self.gap.scan_yaw_deg, self.gap.scan_direction,
                                      self.gap.self_filter_range)
            if not self._approach_active():
                c = self.nav.step(r, w.angle_min, w.inc, 0.1, self.t)
                self.cmd_nav = (c.linear, c.angular)
        if self.t >= self.next_ctrl:
            self.next_ctrl += 1.0 / CTRL_HZ
            a = self.app.step(w.camera(), self.odom_pose(), self.points, self.t)
            if self.captured_flag:
                self.captured_flag = False
                if w.try_grasp():
                    self.log.append(f'{self.t:6.1f}s 큐브 잡음')
                    self.nav.start_return()
                    self.app.finish()
                else:
                    self.log.append(f'{self.t:6.1f}s 빈손, 다시 찾기')
                    self.app.missed(self.t)
                    self.nav.resume_search(self.t)
            self.cmd = (a.linear, a.angular) if a is not None else self.cmd_nav
        w.move(*self.cmd, DT)
        self.t += DT
        if len(self.trail) == 0 or math.hypot(w.pose[0] - self.trail[-1][0], w.pose[1] - self.trail[-1][1]) > 0.02:
            self.trail.append(w.pose[:2])
        if self.nav.phase == 'DONE':
            self.result = '성공' if w.held and w.at_start() else '도착했지만 큐브 없음'
        elif self.nav.phase == 'FAILED':
            self.result = f'실패: {self.nav.reason}'
        elif self.t >= self.time_limit:
            self.result = '시간 초과'
        return self.result

    def _approach_active(self):
        return self.app.phase in ('ALIGN', 'APPROACH', 'CREEP', 'CAPTURED')

    def pose_error(self):
        if self.nav.pose is None:
            return None
        est = self.w.arena_pose_to_world(self.nav.pose)
        p = self.w.pose
        return math.hypot(est[0] - p[0], est[1] - p[1]), abs(math.degrees(_wrap(est[2] - p[2])))


# ---- 화면 ----

class Viewer:
    def __init__(self, run: Run, title):
        import matplotlib
        import matplotlib.pyplot as plt
        from matplotlib.patches import Polygon, Rectangle, Wedge
        self.plt, self.Polygon, self.Rectangle, self.Wedge = plt, Polygon, Rectangle, Wedge
        self.run = run
        self.closed = False
        self.paused = False
        plt.rcParams['font.family'] = _korean_font(matplotlib)
        self.fig = plt.figure(figsize=(12.5, 8.6))
        self.fig.canvas.manager.set_window_title(title)
        self.ax = self.fig.add_axes([0.04, 0.05, 0.62, 0.9])
        self.info = self.fig.add_axes([0.68, 0.05, 0.3, 0.9])
        self.info.axis('off')
        self.fig.canvas.mpl_connect('close_event', lambda e: setattr(self, 'closed', True))
        self.fig.canvas.mpl_connect('key_press_event', self._key)
        self._static()
        self.dyn = []

    def _key(self, e):
        if e.key == ' ':
            self.paused = not self.paused
        elif e.key in ('q', 'escape'):
            self.closed = True

    def _static(self):
        ax, w, R = self.ax, self.run.w, self.Rectangle
        ax.set_xlim(-0.15, arena.SIDE + 0.15)
        ax.set_ylim(-0.15, arena.SIDE + 0.15)
        ax.set_aspect('equal')
        ax.set_facecolor('#c8c8c8')
        for k in range(arena.N + 1):
            ax.plot([k * arena.CELL] * 2, [0, arena.SIDE], color='#9a9a9a', lw=0.6, zorder=1)
            ax.plot([0, arena.SIDE], [k * arena.CELL] * 2, color='#9a9a9a', lw=0.6, zorder=1)
        ax.set_xticks([(k + 0.5) * arena.CELL for k in range(arena.N)], [str(k + 1) for k in range(arena.N)])
        ax.set_yticks([(k + 0.5) * arena.CELL for k in range(arena.N)], [str(k + 1) for k in range(arena.N)])
        ax.add_patch(R((0, 0), arena.SIDE, arena.SIDE, fill=False, lw=6, ec='#222222', zorder=5))
        for c, col in ((w.start_cell, '#3aa655'), (arena.START_A if w.start_cell != arena.START_A else arena.START_B, '#9ec9a8')):
            x0, y0, _, _ = arena.cell_box(c)
            ax.add_patch(R((x0, y0), arena.CELL, arena.CELL, color=col, alpha=0.55, zorder=1.5))
        for c in w.blocks:
            x0, y0, _, _ = arena.cell_box(c)
            ax.add_patch(R((x0, y0), arena.CELL, arena.CELL, fc='#7f7f7f', ec='#3c3c3c', lw=1, zorder=2))
        self.cells = {}
        for i in range(arena.N):
            for j in range(arena.N):
                col, row = w.arena_cell_to_rule(i, j)
                x0, y0, _, _ = arena.cell_box((col, row))
                p = R((x0 + 0.03, y0 + 0.03), arena.CELL - 0.06, arena.CELL - 0.06, fill=False, lw=0, zorder=3)
                ax.add_patch(p)
                self.cells[(i, j)] = p
        ax.set_title('임무 1 가상 경기장 (3.6 × 3.6 m, 9 × 9칸)', fontsize=12)

    def draw(self):
        run, w, ax = self.run, self.run.w, self.ax
        for a in self.dyn:
            a.remove()
        self.dyn = []
        add = lambda a: self.dyn.append(a) or a  # noqa: E731
        # 칸 판정
        for (i, j), p in self.cells.items():
            s = run.nav.cells.state[i, j]
            if s == BLOCKED:
                p.set(fill=False, lw=2.2, ec='#d62728', hatch='xx')
            elif s == FREE:
                p.set(fill=True, fc='#7fd18b', alpha=0.25, lw=0, hatch=None)
            else:
                p.set(fill=False, lw=0, hatch=None)
        # 지나온 길
        tr = np.array(run.trail)
        add(ax.plot(tr[:, 0], tr[:, 1], color='#1f77b4', lw=1.2, alpha=0.6, zorder=4)[0])
        # 계획 경로
        if run.nav.path and run.nav.phase in ('GO', 'RETURN'):
            pp = np.array([w.arena_to_world(*p) for p in run.nav.path])
            add(ax.plot(pp[:, 0], pp[:, 1], '--', color='#ff7f0e', lw=2, zorder=6)[0])
        # 라이다 점
        if run.points:
            pts = np.array([to_world(w.pose, p) for p in run.points])
            add(ax.scatter(pts[:, 0], pts[:, 1], s=4, c='#00a0b0', zorder=7))
        # 카메라 시야
        lens = to_world(w.pose, (CAM_X, CAM_Y))
        add(ax.add_patch(self.Wedge(lens, CAM_MAX, math.degrees(w.pose[2] - CAM_HFOV / 2),
                                    math.degrees(w.pose[2] + CAM_HFOV / 2), color='#ffd400', alpha=0.10, zorder=3.5)))
        # 큐브
        add(ax.add_patch(self.Rectangle((w.cube[0] - CUBE / 2, w.cube[1] - CUBE / 2), CUBE, CUBE, color='#e00000', zorder=9)))
        # 추정 자세 (점선)
        if run.nav.pose is not None:
            add(ax.add_patch(self._body(w.arena_pose_to_world(run.nav.pose), fill=False, ec='#ff7f0e', ls='--', lw=1.5, z=10)))
        # 로봇
        add(ax.add_patch(self._body(w.pose, fill=True, fc='#2b6cb0', ec='#0b2545', lw=1.5, z=11, alpha=0.85)))
        for side in (-1, 1):
            a = to_world(w.pose, (FRONT - JAW_DEPTH, side * (JAW_HALF + 0.01)))
            b = to_world(w.pose, (FRONT, side * (JAW_HALF + 0.01)))
            add(ax.plot([a[0], b[0]], [a[1], b[1]], color='#f0f0f0', lw=3, zorder=12)[0])
        add(ax.plot(*w.pose[:2], 'o', color='white', ms=4, zorder=12)[0])
        self._text()
        self.fig.canvas.draw_idle()
        self.plt.pause(0.001)

    def _body(self, pose, fill, z, **kw):
        corners = [(FRONT, HALF), (FRONT, -HALF), (-REAR, -HALF), (-REAR, HALF)]
        return self.Polygon([to_world(pose, c) for c in corners], closed=True, fill=fill, zorder=z, **kw)

    def _text(self):
        run, w = self.run, self.run.w
        err = run.pose_error()
        blocked = int((run.nav.cells.state == BLOCKED).sum())
        lines = [
            f'시각        {run.t:6.1f} s  / 600 s',
            f'주행 단계   {run.nav.phase}',
            f'접근 단계   {run.app.phase}',
            f'큐브        {"잡음" if w.held else "바닥"}',
            f'충돌        {w.collisions}회',
            '자세 오차   ' + (f'{err[0] * 100:4.1f} cm, {err[1]:4.1f}°' if err else '-'),
            f'오도메트리   {math.hypot(*_odom_err(w)) * 100:4.1f} cm 어긋남',
            f'막힌 칸     {blocked} (실제 {len(w.blocks)})',
            f'출발        {w.start_cell}',
            '',
        ]
        if run.result:
            lines.append(f'결과: {run.result}')
        lines += [''] + run.log[-8:] + ['', '[스페이스] 일시정지  [q] 종료',
                                         '', '파랑: 실제 로봇   주황 점선: 로봇이 추정한 위치',
                                         '주황 파선: 계획 경로   하늘색 점: 라이다',
                                         '빨간 빗금: 막힌 칸 판정   연두: 빈칸 판정', '노랑: 카메라 시야']
        self.dyn.append(self.info.text(0.0, 1.0, '\n'.join(lines), va='top', family=self.plt.rcParams['font.family'],
                                       fontsize=11, transform=self.info.transAxes))


def _odom_err(w):
    """오도메트리가 실제 이동과 얼마나 어긋났는지 (출발 자세 기준으로 비교)."""
    true = to_robot(w.p0, w.pose[:2])
    return (w.odom.pose[0] - true[0], w.odom.pose[1] - true[1])


def _korean_font(matplotlib):
    from matplotlib import font_manager
    names = {f.name for f in font_manager.fontManager.ttflist}
    for n in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans KR', 'UnDotum', 'Baekmuk Gulim'):
        if n in names:
            return n
    return 'DejaVu Sans'


def build(args, seed):
    gap = load(GapConfig, NAV / 'config' / 'drive.yaml', 'drive_node')
    ncfg = load(GridNavConfig, MISSION1 / 'config' / 'grid_nav.yaml', 'grid_nav')
    acfg = load(ApproachConfig, CAM / 'config' / 'approach.yaml', 'approach_node')
    blocks = arena.EXAMPLE if args.layout == 'example' else arena.random_layout(seed)
    start = random.Random(seed + 1).choice([arena.START_A, arena.START_B]) if args.start == 'random' else \
        (arena.START_A if args.start == '1,9' else arena.START_B)
    w = World(blocks, start, seed, odom_level=args.odom, random_heading=args.random_heading,
              max_return=getattr(args, 'max_return', 10.0))
    for kv in getattr(args, 'gap_set', []):
        k, v = kv.split('=')
        setattr(gap, k, type(getattr(gap, k))(v))
    return Run(w, gap, ncfg, acfg)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--layout', choices=('random', 'example'), default='random')
    ap.add_argument('--seed', type=int, default=None, help='배치·잡음 고정 (없으면 매번 다름)')
    ap.add_argument('--start', choices=('random', '1,9', '9,1'), default='random')
    ap.add_argument('--odom', type=float, default=1.0, help='오도메트리 오차 수준 (0 없음, 1 실측 수준, 2 두 배)')
    ap.add_argument('--random-heading', action='store_true', help='출발 방향을 벽 두 방향 중 무작위로')
    ap.add_argument('--speed', type=float, default=1.0, help='화면 재생 배속')
    ap.add_argument('--max-return', type=float, default=10.0,
                    help='라이다가 이 거리(m)보다 먼 점은 0으로 (반사 안 됨). 2026-11-04 대회장은 1.6')
    ap.add_argument('--gap-set', action='append', default=[], metavar='KEY=VAL',
                    help='drive.yaml 값을 이번 실행에서만 바꾼다. 예: min_front_valid_ratio=0.0')
    ap.add_argument('--headless', action='store_true', help='창 없이 결과만')
    ap.add_argument('--runs', type=int, default=1, help='여러 판. 창으로 차례로 보여 주고 끝에 요약한다 (--speed로 빠르게)')
    args = ap.parse_args()

    if args.headless:
        base = args.seed if args.seed is not None else 0
        results, times = {}, []
        for k in range(args.runs):
            seed = base + k
            run = build(args, seed)
            while run.step() is None:
                pass
            err = run.pose_error()
            results[run.result] = results.get(run.result, 0) + 1
            if run.result == '성공':
                times.append(run.t)
            print(f'seed {seed:3d} 출발 {run.w.start_cell}  {run.result:20s} {run.t:6.1f}s  충돌 {run.w.collisions}  '
                  f'자세 오차 {err[0] * 100 if err else float("nan"):4.1f} cm')
        print('\n'.join(f'{k}: {v}' for k, v in results.items()))
        if times:
            print(f'성공 시간 평균 {sum(times) / len(times):.1f}s, 최대 {max(times):.1f}s')
        return

    if args.runs > 1:
        base = args.seed if args.seed is not None else 0
        results, times, hits = {}, [], []
        for seed in range(base, base + args.runs):
            run = show(args, seed, hold=False)
            if run is None:
                break
            results[run.result] = results.get(run.result, 0) + 1
            if run.result == '성공':
                times.append(run.t)
            if run.w.collisions:
                hits.append(seed)
        print('\n'.join(f'{k}: {v}' for k, v in results.items()))
        if times:
            print(f'성공 시간 평균 {sum(times) / len(times):.1f}s, 최대 {max(times):.1f}s')
        print(f'충돌한 판: {hits}')
        return
    show(args, args.seed if args.seed is not None else random.randrange(10000), hold=True)


def show(args, seed, hold):
    """한 판을 창으로 보여 준다. hold면 끝난 뒤 창을 닫을 때까지 기다리고, 아니면 바로 닫는다. 도중에 창을 닫으면 None."""
    run = build(args, seed)
    view = Viewer(run, f'임무 1 시뮬레이션 (seed {seed})')
    print(f'seed {seed}, 출발 {run.w.start_cell}, 장애물 {len(run.w.blocks)}칸')
    wall0, sim0, frame = time.time(), 0.0, 0.0
    period = 0.1 * max(1.0, args.speed / 4)     # 빠르게 볼 때는 그림을 덜 그린다
    while not view.closed:
        if view.paused:
            view.plt.pause(0.05)
            wall0, sim0 = time.time(), run.t
            continue
        if run.result is None:
            run.step()
        if run.t >= frame or run.result is not None:
            frame = run.t + period
            view.draw()
            # 실시간 × speed로 맞춘다
            lag = (run.t - sim0) / args.speed - (time.time() - wall0)
            if lag > 0:
                time.sleep(lag)
        if run.result is not None:
            print(f'결과: {run.result} ({run.t:.1f}s, 충돌 {run.w.collisions}회)')
            view.draw()
            if not hold:
                view.plt.pause(0.3)
                view.plt.close(view.fig)
                return run
            while not view.closed:
                view.plt.pause(0.1)
    return None


if __name__ == '__main__':
    main()
