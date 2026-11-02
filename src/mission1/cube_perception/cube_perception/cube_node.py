"""cube_node: D435i 컬러 영상에서 빨간 큐브를 찾아 /perception/cube로 발행한다 (Pi에서 실행).

  /camera/camera/color/image_raw ─▶ HSV 검출 ─▶ 검증 게이트 ─▶ 시간 필터 ─▶ /perception/cube

- 카메라 프레임마다 한 번 발행한다. 큐브가 없어도 state=NONE으로 발행한다.
  발행이 끊기면 구독 측은 카메라나 이 노드가 멈춘 것으로 본다.
- header.stamp는 처리 시각이 아니라 카메라 캡처 시각이다.
- 시작할 때 카메라 드라이버의 적외선 프로젝터를 끄고 자동 노출·화이트밸런스 설정을 넣는다.
  드라이버 launch의 config_file로는 이 값이 적용되지 않아서다 (day1/camera/README.md).
- 5초마다 처리 시간, 지연(캡처~처리 끝), 수신 fps를 로그로 남긴다.

설정 파일(hsv.yaml, camera.yaml, gate.yaml)은 config_dir 파라미터 폴더에서 읽는다.
경기장 공개 후에는 이 파일들도 수정할 수 없다.
"""
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import Cube
from sensor_msgs.msg import Image

from cube_detector import detect, load_config
from cube_detector.gate import check_all, load_gate
from cube_detector.geometry import load_camera
from cube_detector.tracker import CubeTracker
from cube_detector.yellow_boundary import detect_boundary, load_boundary_config


class CubeNode(Node):
    def __init__(self):
        super().__init__('cube_node')
        share = get_package_share_directory('cube_perception')
        self.declare_parameter('config_dir', str(Path(share) / 'config'))
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('camera_node', '/camera/camera')
        self.declare_parameter('set_camera_params', True)
        self.declare_parameter('auto_exposure', True)
        self.declare_parameter('auto_white_balance', True)
        self.declare_parameter('boundary_config', str(Path(share) / 'config' / 'boundary.yaml'))

        cfg_dir = Path(self.get_parameter('config_dir').value)
        self.hsv = load_config(cfg_dir / 'hsv.yaml')
        self.cam = load_camera(cfg_dir / 'camera.yaml')
        self.gate = load_gate(cfg_dir / 'gate.yaml')
        self.boundary_cfg = load_boundary_config(self.get_parameter('boundary_config').value)
        self.tracker = CubeTracker(self.gate)
        self.frame_id = self.get_parameter('frame_id').value
        self.get_logger().info(f'설정 폴더: {cfg_dir}')

        self.pub = self.create_publisher(Cube, '/perception/cube', 10)
        self.boundary_pub = self.create_publisher(PointStamped, '/perception/boundary', 10)
        # 최신 프레임만 처리한다. 밀린 프레임을 처리하면 과거 위치로 판단하게 된다.
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image,
                                 qos_profile_sensor_data)

        self.stats = {'n': 0, 'work': 0.0, 'lag': 0.0, 't0': time.monotonic()}
        self.create_timer(5.0, self.report)

        self.param_client = None
        if self.get_parameter('set_camera_params').value:
            self.param_client = AsyncParameterClient(self, self.get_parameter('camera_node').value)
            self.camera_params_done = False
            self.create_timer(1.0, self.apply_camera_params)

    def apply_camera_params(self):
        """드라이버가 뜰 때까지 1초마다 시도하고, 한 번 성공하면 멈춘다."""
        if self.camera_params_done or not self.param_client.services_are_ready():
            return
        params = [
            Parameter('depth_module.emitter_enabled', value=0),
            Parameter('rgb_camera.enable_auto_exposure', value=bool(self.get_parameter('auto_exposure').value)),
            Parameter('rgb_camera.enable_auto_white_balance',
                      value=bool(self.get_parameter('auto_white_balance').value)),
        ]
        self.param_client.set_parameters(params)
        self.camera_params_done = True
        self.get_logger().info('카메라 설정 요청: 프로젝터 끔, 자동 노출·화이트밸런스 '
                               f'{self.get_parameter("auto_exposure").value}/'
                               f'{self.get_parameter("auto_white_balance").value}')

    def on_image(self, msg):
        t0 = time.monotonic()
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)  # 드라이버는 RGB, 검출 코어는 BGR
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        checked = check_all(detect(bgr, self.hsv), self.cam, self.gate, (msg.width, msg.height))
        state = self.tracker.update(stamp, checked)

        boundary = detect_boundary(bgr, self.cam, self.boundary_cfg)
        if boundary is not None:
            boundary_msg = PointStamped()
            boundary_msg.header.stamp = msg.header.stamp
            boundary_msg.header.frame_id = self.frame_id
            boundary_msg.point.x, boundary_msg.point.y = boundary
            boundary_msg.point.z = 0.0
            self.boundary_pub.publish(boundary_msg)

        out = Cube()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.state = state.state
        out.x, out.y = float(state.x), float(state.y)
        out.distance, out.bearing = float(state.distance), float(state.bearing)
        out.confidence = float(state.confidence)
        out.source = Cube.SOURCE_HSV
        out.frames_tracked = min(state.frames_tracked, 255)
        self.pub.publish(out)

        s = self.stats
        s['n'] += 1
        s['work'] += (time.monotonic() - t0) * 1000
        s['lag'] += (self.get_clock().now().nanoseconds * 1e-9 - stamp) * 1000

    def report(self):
        s = self.stats
        span = time.monotonic() - s['t0']
        if s['n']:
            self.get_logger().info(f'{s["n"] / span:.1f} fps, 처리 {s["work"] / s["n"]:.1f} ms, '
                                   f'캡처~발행 {s["lag"] / s["n"]:.0f} ms')
        else:
            self.get_logger().warn('카메라 영상이 들어오지 않는다')
        self.stats = {'n': 0, 'work': 0.0, 'lag': 0.0, 't0': time.monotonic()}


def main():
    rclpy.init()
    node = CubeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
