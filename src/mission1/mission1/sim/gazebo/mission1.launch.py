"""Gazebo 경기장 + 임무 1 노드를 한 번에 띄운다.

  ros2 launch src/mission1/mission1/sim/gazebo/mission1.launch.py                     # 무작위 배치
  ros2 launch src/mission1/mission1/sim/gazebo/mission1.launch.py layout:=example     # 규정 그림 1 배치
  ros2 launch src/mission1/mission1/sim/gazebo/mission1.launch.py seed:=7 light:=yellow start:=9,1

인자: layout(random|example|mini), seed(-1이면 무작위), start(random|1,9|9,1), light(normal|bright|yellow|bright_yellow|dim),
      show_camera(true|false), gui(true|false)
"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

HERE = Path(__file__).resolve().parent

BRIDGE = [
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
    '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
    '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
    '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
    '/cube/attach@std_msgs/msg/Empty]gz.msgs.Empty',
    '/cube/detach@std_msgs/msg/Empty]gz.msgs.Empty',
    '/gripper/cmd@std_msgs/msg/Float64]gz.msgs.Double',
    '/gripper/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
    '/truth/robot@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    '/truth/cube@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    '/overview/image@sensor_msgs/msg/Image[gz.msgs.Image',
]


# VS Code가 snap으로 설치돼 있으면 그 터미널에 snap 안쪽 라이브러리 경로가 들어 있어 Gazebo 창과 OpenCV 창이
# "symbol lookup error ... /snap/core20/..."로 죽는다. 그 변수들을 빼고 띄운다.
SNAP_VARS = ('GTK_PATH', 'GTK_EXE_PREFIX', 'GTK_IM_MODULE_FILE', 'GDK_PIXBUF_MODULE_FILE', 'GDK_PIXBUF_MODULEDIR',
             'GIO_MODULE_DIR', 'GSETTINGS_SCHEMA_DIR', 'LOCPATH')


def clean_env():
    env = {k: v for k, v in os.environ.items() if k not in SNAP_VARS}
    for k in ('XDG_DATA_DIRS', 'XDG_CONFIG_DIRS'):
        if k + '_VSCODE_SNAP_ORIG' in env:
            env[k] = env[k + '_VSCODE_SNAP_ORIG']
    env['QT_QPA_PLATFORM'] = 'xcb'   # Wayland 세션에서 Gazebo 창(Qt)이 뜨지 않는 경우가 있어 X11 호환 모드로
    return env


def setup(context):
    get = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    out = Path(tempfile.gettempdir()) / 'mission1_arena.sdf'
    cmd = [sys.executable, str(HERE / 'make_world.py'), '--layout', get('layout'), '--start', get('start'),
           '--light', get('light'), '-o', str(out)]
    if get('cube_offset'):
        cmd += ['--cube-offset', get('cube_offset')]
    if get('blocks'):
        cmd += ['--blocks', get('blocks')]
    if float(get('extra')) != 0.0:
        cmd += ['--extra', get('extra')]
    if get('exact_start') == 'true':
        cmd.append('--exact-start')
    if int(get('seed')) >= 0:
        cmd += ['--seed', get('seed')]
    print(subprocess.run(cmd, check=True, capture_output=True, text=True).stdout.strip())
    gui = get('gui') == 'true'
    env = clean_env()
    params = ['use_sim_time:=true', f'info:={out.with_suffix(".json")}', f'show_camera:={get("show_camera")}',
              f'exit_on_result:={not gui}']
    params += [f'{k}:={get(k)}' for k in ('trace', 'record', 'miss_jump', 'force_miss', 'miss_pull') if get(k)]     # 빈 값(-p trace:=)은 ROS가 받지 못한다
    node = ExecuteProcess(cmd=[sys.executable, str(HERE / 'mission1_node.py'), '--ros-args',
                               *[x for p in params for x in ('-p', p)]], output='screen', env=env)
    actions = [
        ExecuteProcess(cmd=['gz', 'sim', '-r', str(out)] if gui else
                       ['gz', 'sim', '-r', '-s', str(out)], output='screen', env=env),
        ExecuteProcess(cmd=['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', *BRIDGE,
                            '--ros-args', '-p', 'use_sim_time:=true'], output='screen', env=env),
        node,
    ]
    if not gui:     # 창 없이 돌릴 때는 판이 끝나면(노드 종료) 모두 내린다
        actions.append(RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[EmitEvent(event=Shutdown())])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('layout', default_value='random'),
        DeclareLaunchArgument('seed', default_value='-1'),
        DeclareLaunchArgument('start', default_value='random'),
        DeclareLaunchArgument('light', default_value='normal'),
        DeclareLaunchArgument('show_camera', default_value='true'),
        DeclareLaunchArgument('trace', default_value='', description='주행 기록 json lines 경로 (디버그)'),
        DeclareLaunchArgument('record', default_value='', description='녹화 프레임 폴더. make_gif.py로 GIF를 만든다'),
        DeclareLaunchArgument('exact_start', default_value='false', description='출발 자세 오차 없이 칸 정중앙'),
        DeclareLaunchArgument('miss_pull', default_value='', description='시험용: "횟수,거리" 그리퍼를 닫기 직전에 큐브를 앞으로 뺀다'),
        DeclareLaunchArgument('force_miss', default_value='', description='시험용: 처음 이 횟수만큼은 잡았어도 빈손으로 처리한다'),
        DeclareLaunchArgument('miss_jump', default_value='', description='시험용: 첫 빈손 때 큐브를 이 세계 좌표 x,y로 옮긴다'),
        DeclareLaunchArgument('cube_offset', default_value='', description='큐브를 칸 중앙에서 옮길 거리 dx,dy (m). 밀린 상황 시험용'),
        DeclareLaunchArgument('blocks', default_value='',
                              description='장애물 칸 직접 지정 "col,row col,row ..." (layout 장애물 대신)'),
        DeclareLaunchArgument('extra', default_value='0.0',
                              description='바깥 벽을 출발 모서리 반대쪽으로 넓힐 거리(m). 실물이 규격보다 넓을 때'),
        DeclareLaunchArgument('gui', default_value='true', description='false면 Gazebo 창 없이 서버만'),
        OpaqueFunction(function=setup),
    ])
