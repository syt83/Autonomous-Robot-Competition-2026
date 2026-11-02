"""임무 1 경기장을 Gazebo(gz sim Harmonic) world 파일로 만든다.

  python3 src/mission1/mission1/sim/gazebo/make_world.py --seed 7 -o /tmp/arena.sdf
  python3 src/mission1/mission1/sim/gazebo/make_world.py --layout example --light yellow -o /tmp/arena.sdf

경기장·장애물 배치·출발 자세는 2D 시뮬레이터(src/mission1/mission1/sim/arena.py, mission1_sim.World)와 같은 규칙으로 만든다.
같은 seed면 2D와 같은 배치가 나온다. 출발 자세의 오차(±3 cm, ±10도)는 이 파일의 난수로 따로 뽑는다.

경기장 (규정 정리 3장)
  바닥·외벽·장애물 모두 회색 RGB(127,127,127). 큐브는 무광 빨강 RGB(255,0,0), 50 mm, 약 100 g
  임무 2 탈락 영역 경계(바깥 한 칸 링 안쪽 테두리)가 임무 1 바닥에도 노란 선으로 표시된다. 선 폭은 규정에 없어 20 mm로 둔다

로봇 모델 (robot-status.md 실측과 사진 3장, 구동부는 터틀봇3 Burger와 같다)
  몸체      가로 190 mm(넓은 바퀴 바깥끝까지, 2026-10-31), 세로 255 mm. 라이다 중심이 그리퍼 끝에서 뒤로 164 mm, 뒤 끝에서 앞으로 91 mm
  바퀴      터틀봇3 Burger: 반지름 33 mm, 바퀴 간격 160 mm. 폭 30 mm(넓은 바퀴). 바퀴 축이 라이다 중심보다 앞 32 mm
            (Burger의 base_scan 위치. 측면 사진에서도 약 29 mm). 뒤에 볼 캐스터 하나
  그리퍼    SO-ARM 팔로워 집게 구성: 왼쪽 집게는 고정, 오른쪽 집게가 서보(STS3215)로 돈다.
            서보 위치 1756(맞닿음)~2637(활짝)을 관절 각도로 그대로 옮긴다 (4096단계 = 한 바퀴).
            도는 집게의 축 위치는 "50 mm 큐브를 잡으면 2105" 실측과 맞게 정했다 (사진상 집게 길이 약 93 mm)
  라이다    바닥에서 150 mm, 430점, 10 Hz, 거리 잡음 1 cm. 큐브(50 mm)는 보이지 않는다
  카메라    640×480, camera.yaml의 fx 605.2로 맞춘 화각(55.7도), 높이 110 mm, 아래로 21.75도,
            라이다 중심 앞 125 mm(측면 사진에서 약 126 mm), 왼쪽 61 mm. 왜곡과 자동 노출은 없다
"""
import argparse
import json
import math
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import arena  # noqa: E402

# ---- 로봇. x는 라이다 중심 기준 앞(m) (mission1_sim.py와 같은 기준) ----
FRONT, REAR, HALF = 0.164, 0.091, 0.095
AXLE_X = 0.033                       # 바퀴 축(회전 중심, 오도메트리 원점)의 라이다 중심 기준 위치. 2026-10-31 실측
WHEEL_R, WHEEL_SEP, WHEEL_W = 0.033, 0.160, 0.030   # 폭은 옆면 190 mm - 바퀴 간격 160 mm (간격은 그대로라고 가정)
CASTER_X = AXLE_X - 0.081            # Burger 볼 캐스터 위치 (바퀴 축 뒤 81 mm)
BODY_TOP = 0.130
PALM_X = 0.099                       # 그리퍼 안쪽 끝(몸체 앞면). 큐브가 이보다 깊이 들어오지 못한다
LIDAR_Z = 0.150
CAM_X, CAM_Y, CAM_Z, CAM_TILT_DEG = 0.125, 0.061, 0.110, 21.75
CAM_FX = 605.2
CAM_W, CAM_H = 640, 480
CAM_HFOV = 2 * math.atan(CAM_W / 2 / CAM_FX)
N_RAYS = 430
CUBE, CUBE_MASS = 0.05, 0.10
WALL_H, WALL_T = 0.20, 0.05
GRAY = (0.498, 0.498, 0.498)         # 규정 RGB(127,127,127)
LINE_W = 0.02

# 그리퍼 (config/gripper.yaml과 같은 서보 단계)
FIXED_JAW_Y = 0.040                  # 고정 집게 안쪽 면 (왼쪽)
JAW_PIVOT = (0.071, FIXED_JAW_Y)     # 도는 집게의 축. 닫히면 안쪽 면이 고정 집게 안쪽 면과 맞닿는다
JAW_LEN, JAW_T = 0.093, 0.012
JAW_Z0, JAW_Z1 = 0.004, 0.045
SERVO_TOUCH = 1756                   # 집게가 맞닿는 서보 위치. 여기서 관절 각도 0
SERVO_FULL_OPEN = 2637


def servo_to_angle(steps):
    """서보 위치(단계) → 도는 집게 관절 각도(rad). 열수록 오른쪽(시계 방향, 음수)으로 돈다."""
    return -(steps - SERVO_TOUCH) * 2 * math.pi / 4096


def angle_to_servo(q):
    return SERVO_TOUCH - q * 4096 / (2 * math.pi)


# 조명: (태양 diffuse RGB, 세기 배수, 주변광 RGB). 기본은 흰빛 형광등 정도
LIGHTS = {
    'normal': ((1.0, 1.0, 1.0), 1.0, (0.45, 0.45, 0.45)),
    'bright': ((1.0, 1.0, 1.0), 2.2, (0.8, 0.8, 0.8)),
    'yellow': ((1.0, 0.92, 0.72), 1.0, (0.45, 0.42, 0.33)),
    'bright_yellow': ((1.0, 0.92, 0.72), 2.2, (0.8, 0.75, 0.6)),
    'dim': ((1.0, 1.0, 1.0), 0.35, (0.15, 0.15, 0.15)),
}


def start_pose(start, rng, random_heading=False, exact=False):
    """mission1_sim.World와 같은 규칙: 몸체를 칸 가운데에 ±3 cm, 방향은 규정 그림 1 화살표 ±10도.
    exact면 오차 없이 몸체 중심을 칸 정중앙에, 방향을 화살표 그대로 둔다."""
    cx, cy = arena.cell_center(start)
    base = -math.pi / 2 if start == arena.START_A else math.pi / 2
    if random_heading and rng.random() < 0.5:
        base = 0.0 if start == arena.START_A else math.pi
    th = base + (0.0 if exact else math.radians(rng.uniform(-10, 10)))
    th = math.atan2(math.sin(th), math.cos(th))
    back = (FRONT - REAR) / 2
    jx, jy = (0.0, 0.0) if exact else (rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03))
    return (cx - back * math.cos(th) + jx, cy - back * math.sin(th) + jy, th)    # 라이다 중심 자세


def _material(rgb):
    return (f'<material><ambient>{rgb[0]} {rgb[1]} {rgb[2]} 1</ambient><diffuse>{rgb[0]} {rgb[1]} {rgb[2]} 1</diffuse>'
            f'<specular>0.02 0.02 0.02 1</specular></material>')


def _box_geom(size):
    return f'<geometry><box><size>{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}</size></box></geometry>'


def _box(name, center, size, rgb, collide=True, mu=None):
    """center·size로 상자 하나 (충돌 + 보이기). 링크 안에 넣는 조각이다."""
    pose = f'<pose>{center[0]:.4f} {center[1]:.4f} {center[2]:.4f} 0 0 0</pose>'
    surf = f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>' if mu is not None else ''
    col = f'<collision name="{name}_c">{pose}{_box_geom(size)}{surf}</collision>' if collide else ''
    return col + f'<visual name="{name}_v">{pose}{_box_geom(size)}{_material(rgb)}</visual>'


def wall_box(extra=0.0, start=None):
    """바깥 벽 안쪽 사각형 (x0, y0, x1, y1). extra > 0이면 출발 모서리 반대쪽 두 벽만 그만큼 바깥으로 옮긴다
    (실물 경기장이 규격보다 넓을 때를 흉내 낸다. 칸·장애물·큐브 위치는 출발 모서리 기준 그대로)."""
    s = arena.SIDE
    if start == arena.START_B:        # 오른쪽 아래 출발: 왼쪽·위 벽을 민다
        return (-extra, 0.0, s, s + extra)
    return (0.0, -extra, s + extra, s)   # 왼쪽 위 출발: 오른쪽·아래 벽을 민다


def arena_model(blocks, extra=0.0, start=None):
    s, h, t = arena.SIDE, WALL_H, WALL_T
    x0, y0, x1, y1 = wall_box(extra, start)
    w, d = x1 - x0, y1 - y0
    parts = [
        _box('wall_s', ((x0 + x1) / 2, y0 - t / 2, h / 2), (w + 2 * t, t, h), GRAY),
        _box('wall_n', ((x0 + x1) / 2, y1 + t / 2, h / 2), (w + 2 * t, t, h), GRAY),
        _box('wall_w', (x0 - t / 2, (y0 + y1) / 2, h / 2), (t, d, h), GRAY),
        _box('wall_e', (x1 + t / 2, (y0 + y1) / 2, h / 2), (t, d, h), GRAY),
    ]
    for c in blocks:
        cx, cy = arena.cell_center(c)
        parts.append(_box(f'block_{c[0]}_{c[1]}', (cx, cy, h / 2), (arena.CELL, arena.CELL, h), GRAY))
    # 노란 경계선: 바깥 한 칸 링의 안쪽 테두리 (0.4 m ~ 3.2 m 사각형). 충돌 없음
    a, b, yel = arena.CELL, s - arena.CELL, (0.95, 0.80, 0.05)
    for name, c, size in (('line_s', ((a + b) / 2, a, 0.0006), (b - a + LINE_W, LINE_W, 0.001)),
                          ('line_n', ((a + b) / 2, b, 0.0006), (b - a + LINE_W, LINE_W, 0.001)),
                          ('line_w', (a, (a + b) / 2, 0.0006), (LINE_W, b - a, 0.001)),
                          ('line_e', (b, (a + b) / 2, 0.0006), (LINE_W, b - a, 0.001))):
        parts.append(_box(name, c, size, yel, collide=False))
    return f'<model name="arena"><static>true</static><link name="link">{"".join(parts)}</link></model>'


def cube_model(offset=(0.0, 0.0)):
    x, y = arena.cell_center(arena.GOAL)
    x, y = x + offset[0], y + offset[1]
    c, m = CUBE, CUBE_MASS
    i = m * c * c / 6
    return f'''<model name="cube"><pose>{x} {y} {c / 2} 0 0 0</pose>
  <link name="link">
    <inertial><mass>{m}</mass><inertia><ixx>{i}</ixx><iyy>{i}</iyy><izz>{i}</izz></inertia></inertial>
    <collision name="c"><geometry><box><size>{c} {c} {c}</size></box></geometry>
      <surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface></collision>
    <visual name="v"><geometry><box><size>{c} {c} {c}</size></box></geometry>
      <material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse><specular>0 0 0 1</specular></material></visual>
  </link>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_topic>/truth/cube</odom_topic><odom_frame>world</odom_frame><robot_base_frame>cube</robot_base_frame>
      <odom_publish_frequency>20</odom_publish_frequency><dimensions>3</dimensions></plugin></model>'''


def model_pose(lidar_pose):
    """라이다 중심 자세 → 모델 원점(바퀴 축 가운데) 자세."""
    x, y, th = lidar_pose
    return (x + AXLE_X * math.cos(th), y + AXLE_X * math.sin(th), th)


def robot_model(lidar_pose):
    """모델 원점은 바퀴 축 가운데 바닥(오도메트리 원점). 아래 치수는 라이다 기준 x에서 AXLE_X를 빼서 넣는다."""
    x, y, th = model_pose(lidar_pose)
    zc = WHEEL_R                     # base_link 높이: 바퀴 축

    def X(xl):
        return xl - AXLE_X

    def zb(z0w, z1w):
        return (z0w + z1w) / 2 - zc, z1w - z0w

    blue, black, white = (0.15, 0.15, 0.17), (0.05, 0.05, 0.05), (0.75, 0.75, 0.78)
    bz, bh = zb(0.010, BODY_TOP)
    jz, jh = zb(JAW_Z0, JAW_Z1)
    fixed_w = 0.020
    base = ''.join([
        _box('body', (X((PALM_X - REAR) / 2), 0, bz), (PALM_X + REAR, 2 * HALF, bh), blue, mu=0.3),
        _box('jaw_fixed', (X((PALM_X + FRONT) / 2), FIXED_JAW_Y + fixed_w / 2, jz), (FRONT - PALM_X, fixed_w, jh),
             black, mu=0.8),
        _box('servo', (X(0.085), 0.0, zb(JAW_Z0, 0.060)[0]), (0.03, 0.05, 0.056), black, collide=False),
    ])
    caster = (f'<collision name="caster"><pose>{X(CASTER_X)} 0 {-(WHEEL_R - 0.01)} 0 0 0</pose><geometry><sphere>'
              f'<radius>0.01</radius></sphere></geometry><surface><friction><ode><mu>0</mu><mu2>0</mu2></ode>'
              f'</friction></surface></collision>')
    lidar_vis = (f'<visual name="lidar_v"><pose>{X(0)} 0 {LIDAR_Z - zc} 0 0 0</pose><geometry><cylinder><radius>0.048'
                 f'</radius><length>0.04</length></cylinder></geometry>{_material(black)}</visual>')
    cam_vis = (f'<visual name="cam_v"><pose>{X(CAM_X - 0.013)} {CAM_Y - 0.03} {CAM_Z - zc} 0 0 0</pose>'
               f'{_box_geom((0.025, 0.09, 0.025))}{_material(white)}</visual>')
    lidar = f'''<sensor name="lidar" type="gpu_lidar"><pose>{X(0)} 0 {LIDAR_Z - zc} 0 0 0</pose>
      <topic>scan</topic><update_rate>10</update_rate><always_on>true</always_on><visualize>false</visualize>
      <lidar><scan><horizontal><samples>{N_RAYS}</samples><resolution>1</resolution>
        <min_angle>{-math.pi}</min_angle><max_angle>{math.pi - 2 * math.pi / N_RAYS}</max_angle></horizontal>
        <vertical><samples>1</samples><min_angle>0</min_angle><max_angle>0</max_angle></vertical></scan>
        <range><min>0.12</min><max>12.0</max><resolution>0.01</resolution></range>
        <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar></sensor>'''
    camera = f'''<sensor name="camera" type="camera">
      <pose>{X(CAM_X)} {CAM_Y} {CAM_Z - zc} 0 {math.radians(CAM_TILT_DEG)} 0</pose>
      <topic>camera/image</topic><update_rate>15</update_rate><always_on>true</always_on>
      <camera><horizontal_fov>{CAM_HFOV}</horizontal_fov>
        <image><width>{CAM_W}</width><height>{CAM_H}</height><format>R8G8B8</format></image>
        <clip><near>0.03</near><far>8</far></clip>
        <noise><type>gaussian</type><mean>0</mean><stddev>0.007</stddev></noise></camera></sensor>'''

    def wheel(name, side):
        return f'''<link name="{name}"><pose>0 {side * WHEEL_SEP / 2} {zc} {-math.pi / 2} 0 0</pose>
      <inertial><mass>0.03</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1.6e-5</izz></inertia></inertial>
      <collision name="c"><geometry><cylinder><radius>{WHEEL_R}</radius><length>{WHEEL_W}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      <visual name="v"><geometry><cylinder><radius>{WHEEL_R}</radius><length>{WHEEL_W}</length></cylinder></geometry>
        {_material(black)}</visual></link>
    <joint name="{name}_joint" type="revolute"><parent>base_link</parent><child>{name}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>'''

    # 도는 집게: 링크 원점이 축. 안쪽 면이 링크 y=0, 몸통은 y<0 쪽. 관절 각도 0이면 고정 집게와 맞닿는다
    jl, jt = JAW_LEN, JAW_T
    jaw_i = 0.03 * jl * jl / 3
    q_open = servo_to_angle(SERVO_FULL_OPEN)
    jaw = f'''<link name="jaw"><pose>{X(JAW_PIVOT[0])} {JAW_PIVOT[1]} {zc + jz} 0 0 0</pose>
      <inertial><pose>{jl / 2} {-jt / 2} 0 0 0 0</pose><mass>0.03</mass>
        <inertia><ixx>1e-6</ixx><iyy>{jaw_i}</iyy><izz>{jaw_i}</izz></inertia></inertial>
      {_box('jaw_moving', (jl / 2, -jt / 2, 0), (jl, jt, jh), black, mu=0.8)}</link>
    <joint name="jaw_joint" type="revolute"><parent>base_link</parent><child>jaw</child>
      <axis><xyz>0 0 1</xyz><limit><lower>{q_open - 0.02}</lower><upper>0.0</upper><effort>0.5</effort></limit>
        <dynamics><damping>0.002</damping></dynamics></axis></joint>'''

    return f'''<model name="robot"><pose>{x:.4f} {y:.4f} 0 0 0 {th:.4f}</pose>
    <link name="base_link"><pose>0 0 {zc} 0 0 0</pose>
      <inertial><pose>-0.01 0 0.03 0 0 0</pose><mass>1.4</mass>
        <inertia><ixx>0.006</ixx><iyy>0.008</iyy><izz>0.008</izz></inertia></inertial>
      {base}{caster}{lidar_vis}{cam_vis}{lidar}{camera}</link>
    {wheel('wheel_l', 1)}{wheel('wheel_r', -1)}{jaw}
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>wheel_l_joint</left_joint><right_joint>wheel_r_joint</right_joint>
      <wheel_separation>{WHEEL_SEP}</wheel_separation><wheel_radius>{WHEEL_R}</wheel_radius>
      <topic>cmd_vel</topic><odom_topic>odom</odom_topic><odom_publish_frequency>30</odom_publish_frequency>
      <frame_id>odom</frame_id><child_frame_id>base_link</child_frame_id>
      <max_linear_acceleration>1.0</max_linear_acceleration><max_angular_acceleration>4.0</max_angular_acceleration>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jaw_joint</joint_name><topic>/gripper/cmd</topic><initial_position>0</initial_position>
      <p_gain>2.0</p_gain><i_gain>0</i_gain><d_gain>0.02</d_gain><cmd_max>0.45</cmd_max><cmd_min>-0.45</cmd_min>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <joint_name>jaw_joint</joint_name><topic>/gripper/joint_state</topic>
    </plugin>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>base_link</parent_link><child_model>cube</child_model><child_link>link</child_link>
      <detach_topic>/cube/detach</detach_topic><attach_topic>/cube/attach</attach_topic>
      <output_topic>/cube/state</output_topic>
    </plugin>
    <!-- 채점·디버그용 실제 자세 (로봇 코드는 쓰지 않는다) -->
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_topic>/truth/robot</odom_topic><odom_frame>world</odom_frame><robot_base_frame>robot</robot_base_frame>
      <odom_publish_frequency>20</odom_publish_frequency><dimensions>3</dimensions></plugin>
  </model>'''


def overview_model(size=480, extra=0.0):
    """녹화용 머리 위 카메라. 경기장 가운데 위 4.6 m에서 아래를 본다. 로봇 코드는 이 영상을 쓰지 않는다."""
    s = arena.SIDE
    hfov = 2 * math.atan((s / 2 + 0.12 + extra) / 4.6)
    return f'''<model name="overview"><static>true</static><pose>{s / 2} {s / 2} 4.6 0 {math.pi / 2} 0</pose>
    <link name="link"><sensor name="overview" type="camera"><topic>overview/image</topic><update_rate>4</update_rate>
      <always_on>true</always_on><camera><horizontal_fov>{hfov}</horizontal_fov>
      <image><width>{size}</width><height>{size}</height><format>R8G8B8</format></image>
      <clip><near>0.5</near><far>10</far></clip></camera></sensor></link></model>'''


def world_sdf(blocks, pose, light='normal', extra=0.0, start=None, cube_offset=(0.0, 0.0)):
    rgb, gain, amb = LIGHTS[light]
    d = tuple(min(1.0, c * gain) for c in rgb)
    s = arena.SIDE
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
<world name="arena">
  <physics name="1ms" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <scene><ambient>{amb[0]} {amb[1]} {amb[2]} 1</ambient><background>0.75 0.8 0.85 1</background><grid>false</grid></scene>
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>{s / 2} {s / 2} 6 0 0 0</pose>
    <diffuse>{d[0]} {d[1]} {d[2]} 1</diffuse><specular>0.2 0.2 0.2 1</specular>
    <direction>-0.3 0.2 -1</direction></light>
  <model name="ground"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry>
      {_material(GRAY)}</visual>
  </link></model>
  {arena_model(blocks, extra, start)}
  {cube_model(cube_offset)}
  {robot_model(pose)}
  {overview_model(extra=extra)}
</world>
</sdf>
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--layout', choices=('random', 'example', 'mini'), default='random',
                    help='mini: 5×5칸 미니맵, 장애물 3개 (arena.MINI, 규정 아님)')
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--start', default='random', help='random, 또는 출발 모서리 칸 "col,row" (9×9: 1,9·9,1, 미니맵: 1,5·5,1)')
    ap.add_argument('--random-heading', action='store_true')
    ap.add_argument('--exact-start', action='store_true', help='출발 자세 오차 없이 칸 정중앙, 규정 화살표 방향')
    ap.add_argument('--blocks', default='',
                    help='장애물 칸을 직접 지정 "col,row col,row ..." (layout의 장애물 대신). 예: 미니맵 "2,5 2,4 2,3"')
    ap.add_argument('--cube-offset', default='0,0', help='큐브를 칸 중앙에서 옮길 거리 "dx,dy"(m). 규정 아님, 큐브가 밀린 상황 시험용')
    ap.add_argument('--extra', type=float, default=0.0,
                    help='바깥 벽을 출발 모서리 반대쪽으로 넓힐 거리(m). 예: 미니맵 2.0 m를 실물 2.2 m로 → 0.2')
    ap.add_argument('--light', choices=sorted(LIGHTS), default='normal')
    ap.add_argument('-o', '--out', required=True, help='world 파일 경로. 옆에 같은 이름 .json으로 배치 정보를 남긴다')
    args = ap.parse_args()

    seed = args.seed if args.seed is not None else random.randrange(10000)
    if args.layout == 'mini':
        arena.configure(arena.MINI_N)
    if args.blocks:
        blocks = [tuple(int(v) for v in b.split(',')) for b in args.blocks.split()]
        # 큐브를 옮겨 놓은 시험(cube_offset)에서는 큐브 자리에 블록을 놓아도 된다
        keep = (arena.START_A, arena.START_B) + (() if args.cube_offset != '0,0' else (arena.GOAL,))
        bad = [b for b in blocks if not (1 <= b[0] <= arena.N and 1 <= b[1] <= arena.N) or b in keep]
        if bad:
            ap.error(f'경기장 밖이거나 출발·큐브 칸인 장애물: {bad}')
    else:
        blocks = {'example': arena.EXAMPLE, 'mini': arena.MINI}.get(args.layout) or arena.random_layout(seed)
    if args.start == 'random':
        start = random.Random(seed + 1).choice([arena.START_A, arena.START_B])
    else:
        start = tuple(int(v) for v in args.start.split(','))
        if start not in (arena.START_A, arena.START_B):
            ap.error(f'출발 칸은 {arena.START_A} 또는 {arena.START_B}')
    pose = start_pose(start, random.Random(seed), args.random_heading, args.exact_start)
    out = Path(args.out)
    out.write_text(world_sdf(blocks, pose, args.light, args.extra, start, tuple(float(v) for v in args.cube_offset.split(','))), encoding='utf-8')
    info = {'seed': seed, 'layout': args.layout, 'n': arena.N, 'start': list(start), 'blocks': [list(b) for b in blocks],
            'light': args.light, 'pose': list(pose), 'extra': args.extra}
    out.with_suffix('.json').write_text(json.dumps(info), encoding='utf-8')
    inner = arena.SIDE + args.extra
    print(f'seed {seed}, {arena.N}×{arena.N}칸, 벽 안쪽 {inner:.2f} m, 출발 {start}, 장애물 {len(blocks)}칸, 조명 {args.light} → {out}')


if __name__ == '__main__':
    main()
