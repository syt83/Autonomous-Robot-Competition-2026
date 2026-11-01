"""Gazebo 경기장에서 임무 1을 돌리는 ROS 2 노드. 2D 시뮬레이터(mission1_sim.Run)와 같은 순서로 로봇 코드를 부른다.

  /scan (Gazebo 라이다)        ─▶ 실제 스캔 순서로 바꿈 ─▶ grid_nav.observe/step ─┐
  /camera/image (Gazebo 카메라) ─▶ 실제 HSV 검출·게이트·시간 필터 ─▶ approach.step ─┤ 접근이 우선 (twist_mux와 같음)
  /odom (Gazebo 바퀴 오도메트리) ─────────────────────────────────────────────────┘─▶ /cmd_vel

2D 시뮬레이터와 다른 점: 카메라는 가상 측정값이 아니라 Gazebo가 그린 영상을 실제 검출 코드
(cube_detector: hsv.yaml, gate.yaml, tracker)에 넣는다. 오도메트리는 Gazebo 바퀴 물리에서 나온다.

그리퍼: gripper_node와 같은 순서로 Gazebo의 도는 집게를 움직인다 (config/gripper.yaml 값을 그대로 읽음).
출발 칸에 도착하면 drive_node처럼(drive.yaml release_at_home) 멈춘 뒤 그리퍼를 열어 큐브를 내려놓고, 큐브가 출발 칸에 있으면 성공이다.
  출발할 때 open_position까지 열고, 접근이 '잡을 자리'라고 하면 close_position을 향해 speed(단계/초)로 닫는다.
  멈춘 위치가 close_position보다 grasp_margin 이상 덜 닫혔으면 잡은 것, 아니면 빈손으로 다시 연다.
  잡은 뒤에는 큐브를 몸체에 고정 관절로 붙인다(attach_on_grasp). 시뮬레이션의 마찰만으로는 복귀 중
  큐브가 빠지기 쉬워서다. 실제 쥐는 힘(torque_limit 150, hold_load_max 60)은 흉내 내지 않는다.

ROS 파라미터
  info       make_world.py가 남긴 배치 정보 json (출발 칸, 성공 판정에 씀)
  show_camera 카메라 영상과 검출 상자를 OpenCV 창으로 띄울지
"""
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Empty

HERE = Path(__file__).resolve().parent
SIM = HERE.parent
MISSION1 = SIM.parent
NAV = MISSION1.parent / 'Lidar' / 'robot_navigation'
CAM = MISSION1.parent / 'camera'
sys.path[:0] = [str(SIM), str(MISSION1), str(NAV), str(NAV / 'test'), str(CAM)]

import arena  # noqa: E402
from cube_detector import detect, load_config  # noqa: E402
from cube_detector.gate import check_all, load_gate  # noqa: E402
from cube_detector.geometry import load_camera  # noqa: E402
from cube_detector.tracker import CubeTracker  # noqa: E402
from cube_perception.approach import CUBE_IN_GRIPPER, Approach, ApproachConfig, scan_points  # noqa: E402
from mission1_sim import CubeMsg, load, to_robot  # noqa: E402
from robot_navigation.gap_follower import GapConfig  # noqa: E402
from mission1.grid_nav import BLOCKED, GridNav, GridNavConfig  # noqa: E402
import yaml  # noqa: E402
from make_world import AXLE_X, CAM_FX, CUBE, CAM_H, CAM_W, angle_to_servo, servo_to_angle  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64  # noqa: E402

CTRL_HZ = 20.0
TIME_LIMIT = 600.0
RELEASE_SETTLE_S = 0.5  # 큐브를 놓은 뒤 이만큼 기다렸다 출발 칸 안인지 본다
SETTLE_S = 1.0          # 첫 스캔 뒤 이만큼(모의 시간) 기다렸다 출발. 로봇이 바닥에 내려앉는 동안의 스캔을 버린다


def sim_camera_model():
    """camera.yaml의 장착 값(높이, 기울기, 렌즈 좌우)은 그대로 쓰고, 내부 파라미터는 Gazebo 카메라에 맞춘다.

    Gazebo 카메라는 왜곡이 없고 주점이 영상 가운데다. 좌우 틀어짐(yaw_deg)은 실기 마운트 보정값이라 0으로 둔다.
    """
    cam = load_camera()
    cam.fx = cam.fy = CAM_FX
    cam.cx, cam.cy = CAM_W / 2, CAM_H / 2
    cam.dist = [0.0] * 5
    cam.yaw_deg = 0.0
    return cam


class SimGripper:
    """gripper_node의 열기·닫기를 Gazebo 도는 집게로. 위치 단위는 서보 단계(gripper.yaml과 같음)."""

    def __init__(self, node):
        with open(CAM / 'config' / 'gripper.yaml') as f:
            p = yaml.safe_load(f)['gripper_node']['ros__parameters']
        self.open_pos, self.close_pos = p['open_position'], p['close_position']
        self.speed, self.margin = p['speed'], p['grasp_margin']
        self.timeout, self.squeeze = p['move_timeout_s'], p['grip_squeeze']
        self.node = node
        self.pub = node.create_publisher(Float64, '/gripper/cmd', 10)
        self.measured = None        # 지금 집게 위치 (단계)
        self.cmd = angle_to_servo(0.0)
        self.target = None
        self.what = None
        self.t_start = 0.0
        self.still_since = None
        self.last_meas = None
        self.on_done = None

    def on_joint(self, msg):
        if 'jaw_joint' in msg.name:
            self.measured = angle_to_servo(msg.position[msg.name.index('jaw_joint')])

    def move(self, target, what, t, on_done=None):
        self.target, self.what, self.t_start, self.on_done = target, what, t, on_done
        self.still_since, self.last_meas = None, None

    def open(self, t, on_done=None):
        self.move(self.open_pos, '열기', t, on_done)

    def close(self, t, on_done):
        self.move(self.close_pos, '닫기', t, on_done)

    def update(self, t, dt):
        if self.target is not None:
            step = self.speed * dt
            self.cmd += max(-step, min(step, self.target - self.cmd))
        self.pub.publish(Float64(data=servo_to_angle(self.cmd)))
        if self.target is None or self.measured is None:
            return
        # 서보가 멈췄는지: 명령이 목표에 닿은 뒤 0.3초 동안 위치가 3단계 안에서 그대로면 멈춘 것
        moving = self.last_meas is None or abs(self.measured - self.last_meas) > 3
        self.last_meas = self.measured
        if moving or self.cmd != self.target and abs(self.measured - self.cmd) < 20:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = t
        if (self.still_since is not None and t - self.still_since >= 0.3) or t - self.t_start >= self.timeout:
            final = round(self.measured)
            what, cb = self.what, self.on_done
            self.target = None
            self.node.get_logger().info(f'그리퍼 {what} → 멈춘 위치 {final}')
            if what == '닫기':
                short = final - self.close_pos          # 닫을수록 숫자가 준다 (gripper_node direction -1)
                grasped = short >= self.margin
                if grasped:
                    self.cmd = final - self.squeeze      # gripper_node: 멈춘 위치에서 grip_squeeze만큼 더 누른다
                self.node.get_logger().info(f'닫기 결과: {"잡음" if grasped else "빈손"} ({short}단계 덜 닫힘)')
                if cb:
                    cb(grasped)
            elif cb:
                cb(True)


class Mission1Gz(Node):
    def __init__(self):
        super().__init__('mission1_gz')
        self.declare_parameter('info', '')
        self.declare_parameter('show_camera', True)
        self.declare_parameter('attach_on_grasp', True)
        self.declare_parameter('trace', '')
        self.declare_parameter('exit_on_result', False)
        self.declare_parameter('record', '')
        self.declare_parameter('miss_pull', '')     # "횟수,거리" 시험용: 그리퍼를 닫기 직전에 큐브를 로봇 앞쪽으로 거리(m)만큼 뺀다. 실제 빈손을 만든다
        self.declare_parameter('force_miss', 0)     # 시험용: 처음 이 횟수만큼은 잡았어도 빈손으로 처리한다
        self.declare_parameter('miss_jump', '')     # "x,y" 시험용: 첫 빈손 때 큐브를 이 세계 좌표로 옮긴다 (안 보이는 곳으로 밀린 상황)
        info = json.loads(Path(self.get_parameter('info').value).read_text())
        arena.configure(info.get('n', arena.N))
        self.start_cell = tuple(info['start'])
        self.show = bool(self.get_parameter('show_camera').value)
        self.attach = bool(self.get_parameter('attach_on_grasp').value)
        trace = self.get_parameter('trace').value
        self.trace = open(trace, 'w') if trace else None

        self.gap = load(GapConfig, NAV / 'config' / 'drive.yaml', 'drive_node')
        ncfg = load(GridNavConfig, MISSION1 / 'config' / 'grid_nav.yaml', 'grid_nav')
        if arena.N != int(ncfg.grid_size):     # 미니맵: 크기·큐브 칸만 바꾸고, 배치가 점대칭이 아니라 대칭 채우기를 끈다
            ncfg.grid_size, ncfg.goal_cell, ncfg.symmetric = float(arena.N), float(arena.GOAL[0] - 1), 0.0
        acfg = load(ApproachConfig, CAM / 'config' / 'approach.yaml', 'approach_node')
        self.nav = GridNav(self.gap, ncfg)
        self.app = Approach(acfg, on_captured=self._on_captured)
        self.hsv = load_config()
        self.cam = sim_camera_model()
        self.gate = load_gate()
        self.tracker = CubeTracker(self.gate)
        self.gripper = SimGripper(self)
        self.closing = False

        self.odom = None
        self.points = []
        self.cube = None            # 마지막 카메라 판정 (CubeMsg)
        self.cube_t = -1.0
        self.true = {}              # Gazebo 실제 자세: 이름 → (x, y, yaw)
        self.captured = False
        with open(NAV / 'config' / 'drive.yaml') as f:     # drive_node: 출발 위치에 도착하면 그리퍼를 열어 큐브를 놓는다
            self.release_at_home = bool(yaml.safe_load(f)['drive_node']['ros__parameters'].get('release_at_home', False))
        self.releasing = False
        self.jumped = False
        self.force_miss = self.get_parameter('force_miss').value
        pull = self.get_parameter('miss_pull').value
        self.pull_left, self.pull_m = (int(pull.split(',')[0]), float(pull.split(',')[1])) if pull else (0, 0.0)
        self.released_t = None
        self.held = False
        self.started = False
        self.first_scan_t = None
        self.t0 = None
        self.cmd_nav = (0.0, 0.0)
        self.result = None
        self.last_phase = None
        self.frame = None
        # 녹화 (record 폴더): 머리 위 카메라 프레임마다 위 영상, 로봇 카메라 영상, 상태를 남긴다. make_gif.py가 GIF로 묶는다
        rec = self.get_parameter('record').value
        self.rec_dir = Path(rec) if rec else None
        self.rec_n = 0
        self.event = ''
        self.exit_at = None
        if self.rec_dir:
            self.rec_dir.mkdir(parents=True, exist_ok=True)
            self.rec_meta = open(self.rec_dir / 'frames.jsonl', 'w')
            (self.rec_dir / 'arena.json').write_text(json.dumps(info))     # make_gif.py가 장애물 칸을 칠할 때 쓴다
            self.create_subscription(Image, '/overview/image', self.on_overview, qos_profile_sensor_data)

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_attach = self.create_publisher(Empty, '/cube/attach', 10)
        self.pub_detach = self.create_publisher(Empty, '/cube/detach', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(Image, '/camera/image', self.on_image, qos_profile_sensor_data)
        for name in ('robot', 'cube'):     # Gazebo 실제 자세. 잡기 기록과 성공 판정에만 쓴다
            self.create_subscription(Odometry, f'/truth/{name}', lambda m, n=name: self.on_truth(n, m), 10)
        self.create_subscription(JointState, '/gripper/joint_state', self.gripper.on_joint, 10)
        self.create_timer(1.0 / CTRL_HZ, self.control)
        self.get_logger().info(f'{arena.N}×{arena.N}칸, 출발 칸 {self.start_cell}, 장애물 {len(info["blocks"])}칸, 조명 {info["light"]}')

    # ---- 시각 ----
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self):
        return 0.0 if self.t0 is None else self.now() - self.t0

    # ---- 센서 ----
    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_truth(self, name, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.true[name] = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_scan(self, msg):
        """Gazebo 스캔(정면 기준, 반시계)을 실제 라이다와 같은 순서로 바꾼다.

        실제: 장착이 뒤로 돌아가(scan_yaw 180) 각도가 시계 방향으로 는다(scan_direction -1).
        i번째 값의 로봇 기준 각도 = π - (angle_min + i·inc) = -i·inc (angle_min = -π). Gazebo k번째 각도는 -π + k·inc.
        무효점은 실제 드라이버처럼 0으로 바꾼다.
        """
        if self.odom is None:
            return
        n = len(msg.ranges)
        g = np.asarray(msg.ranges, dtype=float)
        g[~np.isfinite(g)] = 0.0
        ranges = g[(n // 2 - np.arange(n)) % n].tolist()
        angle_min, inc = -math.pi, 2 * math.pi / n
        if not self.started:
            # Gazebo가 막 시작한 첫 스캔들은 로봇이 바닥에 내려앉는 중이라 기울어 있다. 1초 기다린 뒤 출발한다
            # (미니맵에서 첫 5장으로 벽 맞추기가 0.2초 만에 실패했다)
            if self.first_scan_t is None:
                self.first_scan_t = self.now()
            if self.now() - self.first_scan_t < SETTLE_S:
                return
            self.started = True
            self.t0 = self.now()
            for _ in range(3):
                self.pub_detach.publish(Empty())
            self.nav.start()
            self.app.start()
            self.gripper.open(0.0)
            self.get_logger().info('출발, 그리퍼 열기')
        if self.result:
            return
        t = self.elapsed()
        self.nav.observe(ranges, angle_min, inc, 0.1, self.odom)
        self.points = scan_points(ranges, angle_min, inc, 0.1, self.gap.scan_yaw_deg, self.gap.scan_direction,
                                  self.gap.self_filter_range)
        if not self._approach_active():
            c = self.nav.step(ranges, angle_min, inc, 0.1, t)
            self.cmd_nav = (c.linear, c.angular)
        if self.trace:
            self.trace.write(json.dumps({'t': round(t, 2), 'odom': self.odom, 'nav': self.nav.phase, 'app': self.app.phase,
                                         'pose': self.nav.pose, 'true': self.true.get('robot'), 'cmd': self.cmd_nav,
                                         'blocked': [list(map(int, c)) for c in zip(*(self.nav.cells.state == BLOCKED).nonzero())],
                                         'ranges': ranges}) + '\n')

    def on_image(self, msg):
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        found = detect(bgr, self.hsv)
        checked = check_all(found, self.cam, self.gate, (msg.width, msg.height))
        s = self.tracker.update(stamp, checked)
        self.cube = CubeMsg(CUBE_IN_GRIPPER if self.held else s.state, s.x, s.y, s.confidence)
        self.cube_t = self.now()
        if self.show or self.rec_dir:
            for c in checked:
                col = (0, 255, 0) if c.accepted else (0, 160, 255)
                b = c.candidate
                cv2.rectangle(bgr, (b.x, b.y), (b.x + b.w, b.y + b.h), col, 2)
            txt = f'{s.state_name}  x {s.x:.2f} m  y {s.y:+.2f} m' if s.state else s.state_name
            cv2.putText(bgr, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            self.frame = bgr

    def on_overview(self, msg):
        if not self.started or self.frame is None:
            return
        top = cv2.cvtColor(np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2BGR)
        n = self.rec_n
        cv2.imwrite(str(self.rec_dir / f'{n:05d}_top.jpg'), top, [cv2.IMWRITE_JPEG_QUALITY, 90])
        cv2.imwrite(str(self.rec_dir / f'{n:05d}_cam.jpg'), self.frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        self.rec_meta.write(json.dumps({'n': n, 't': round(self.elapsed(), 2), 'nav': self.nav.phase, 'app': self.app.phase,
                                        'held': self.held, 'event': self.event, 'result': self.result},
                                       ensure_ascii=False) + '\n')
        self.rec_meta.flush()
        self.rec_n += 1

    def note(self, text):
        """로그를 남기고 녹화에 쓸 최근 사건으로 둔다."""
        self.event = text
        self.get_logger().info(text)

    # ---- 제어 ----
    def _approach_active(self):
        return self.app.phase in ('ALIGN', 'APPROACH', 'CREEP', 'CAPTURED')

    def _on_captured(self):
        self.captured = True

    def _cube_rel(self):
        """실제 큐브 위치를 라이다 중심 기준 (앞, 왼쪽)으로. Gazebo 모델 원점은 바퀴 축이다."""
        if 'robot' not in self.true or 'cube' not in self.true:
            return None
        x, y = to_robot(self.true['robot'], self.true['cube'][:2])
        return (round(x + AXLE_X, 3), round(y, 3))

    def _lift_cube(self):
        """붙이기 전에 큐브를 4 mm 띄운다. 바닥에 닿은 채 몸체에 고정하면 큐브가 로봇 무게를 받아 브레이크처럼
        걸려 제자리 회전이 멈추고 바퀴만 헛돈다(seed 2). 실제 그리퍼는 큐브를 쥐고 끌 뿐이라 이 현상은 시뮬레이션에서만 생긴다."""
        if 'cube' not in self.true:
            return
        x, y, yaw = self.true['cube']
        req = (f'name: "cube", position: {{x: {x}, y: {y}, z: {CUBE / 2 + 0.004}}}, '
               f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        subprocess.run(['gz', 'service', '-s', '/world/arena/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '1000', '--req', req],
                       capture_output=True, timeout=3)

    def _jump_cube(self):
        jump = self.get_parameter('miss_jump').value
        if not jump or self.jumped:
            return
        self.jumped = True
        x, y = (float(v) for v in jump.split(','))
        req = f'name: "cube", position: {{x: {x}, y: {y}, z: {CUBE / 2}}}, orientation: {{w: 1.0}}'
        subprocess.run(['gz', 'service', '-s', '/world/arena/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '1000', '--req', req],
                       capture_output=True, timeout=3)
        self.note(f'시험: 큐브를 ({x}, {y})로 옮김')

    def _pull_cube(self):
        """시험: 잡으려는 순간 큐브를 로봇 앞쪽으로 뺀다."""
        if self.pull_left <= 0 or 'cube' not in self.true or 'robot' not in self.true:
            return
        self.pull_left -= 1
        x, y, _ = self.true['cube']
        th = self.true['robot'][2]
        x, y = x + self.pull_m * math.cos(th), y + self.pull_m * math.sin(th)
        req = f'name: "cube", position: {{x: {x}, y: {y}, z: {CUBE / 2}}}, orientation: {{w: 1.0}}'
        subprocess.run(['gz', 'service', '-s', '/world/arena/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '1000', '--req', req],
                       capture_output=True, timeout=3)
        self.note(f'시험: 큐브를 앞으로 {self.pull_m} m 뺌 (남은 횟수 {self.pull_left})')

    def _closed(self, grasped):
        t = self.elapsed()
        self.closing = False
        if grasped and self.force_miss > 0:     # 시험: 잡았어도 빈손으로 처리한다
            self.force_miss -= 1
            grasped = False
        if grasped:
            if self.attach:
                self._lift_cube()
                self.pub_attach.publish(Empty())
            self.held = True
            self.note(f'{t:6.1f}s 큐브 잡음 (큐브 위치 {self._cube_rel()}), 복귀')
            self.nav.start_return()
            self.app.finish()
        else:
            self.note(f'{t:6.1f}s 빈손 (큐브 위치 {self._cube_rel()}), 다시 열고 찾기')
            self.gripper.open(t)
            self._jump_cube()
            self.app.missed(t)
            self.nav.resume_search(t)

    def control(self):
        if self.show and self.frame is not None:
            cv2.imshow('robot camera (Gazebo)', self.frame)
            cv2.waitKey(1)
        if not self.started or self.odom is None:
            return
        if self.result:
            self.pub_cmd.publish(Twist())
            if self.exit_at is not None and self.now() >= self.exit_at:
                raise SystemExit(0)
            return
        t = self.elapsed()
        self.gripper.update(t, 1.0 / CTRL_HZ)
        cube = self.cube if self.now() - self.cube_t < 0.5 else None
        a = self.app.step(cube, self.odom, self.points, t)
        if self.captured:
            self.captured = False
            self.closing = True
            self.note(f'{t:6.1f}s 잡을 자리 (큐브 위치 {self._cube_rel()}), 그리퍼 닫기')
            self._pull_cube()
            self.gripper.close(t, self._closed)
        cmd = (a.linear, a.angular) if a is not None else self.cmd_nav
        tw = Twist()
        tw.linear.x, tw.angular.z = float(cmd[0]), float(cmd[1])
        self.pub_cmd.publish(tw)

        phase = (self.nav.phase, self.app.phase)
        if phase != self.last_phase:
            self.note(f'{t:6.1f}s 주행 {phase[0]:7s} 접근 {phase[1]}')
            self.last_phase = phase
        if self.nav.phase == 'DONE':
            self._at_home(t)
        elif self.nav.phase == 'FAILED':
            self.finish(f'실패: {self.nav.reason}')
        elif t >= TIME_LIMIT:
            self.finish('시간 초과')

    def _at_home(self, t):
        """출발 칸 도착. drive_node.release_cube처럼 멈춘 뒤 그리퍼를 열어 큐브를 놓고, 내려앉으면 판정한다."""
        if not (self.held and self.release_at_home):
            self.finish('성공' if self.held and self._cube_at_start() else '도착했지만 큐브 없음')
            return
        if not self.releasing:
            self.releasing = True
            self.note(f'{t:6.1f}s 출발 위치 도착, 그리퍼 열어 큐브 놓기')
            for _ in range(3):
                self.pub_detach.publish(Empty())
            self.gripper.open(t, self._released)
        elif self.released_t is not None and t - self.released_t >= RELEASE_SETTLE_S:
            self.held = False
            self.finish('성공' if self._cube_at_start() else '큐브를 놓았지만 출발 칸 밖')

    def _released(self, _ok):
        self.released_t = self.elapsed()
        self.note(f'{self.released_t:6.1f}s 큐브 놓음 (큐브 위치 {self._cube_rel()})')

    def _cube_at_start(self):
        if 'cube' not in self.true:
            return False
        x0, y0, x1, y1 = arena.cell_box(self.start_cell)
        x, y = self.true['cube'][:2]
        return x0 <= x <= x1 and y0 <= y <= y1

    def finish(self, result):
        self.result = result
        self.pub_cmd.publish(Twist())
        self.note(f'결과: {result} ({self.elapsed():.1f}s, 모의 시간)')
        if self.trace:
            self.trace.close()
            self.trace = None
        if self.get_parameter('exit_on_result').value:
            if not self.rec_dir:
                raise SystemExit(0)
            self.exit_at = self.now() + 2.0      # 녹화는 끝난 장면을 2초 더 남긴다


def main():
    rclpy.init()
    node = Mission1Gz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:        # Ctrl+C면 rclpy.ok()를 본 뒤에도 신호 처리기가 먼저 context를 닫을 수 있다
            if rclpy.ok():
                node.pub_cmd.publish(Twist())
                time.sleep(0.1)
        except Exception:   # noqa: BLE001 (RCLError: publisher's context is invalid)
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
