"""주행 녹화 노드: 주행이 켜지면 rosbag 녹화를 시작하고, 꺼지면 멈춘다 (Pi에서 실행).

입력: enable_topic (std_msgs/Bool, 마지막 값 유지, 기본 /drive_node/enabled). drive_node가 ~/enable 서비스를 받을 때마다 낸다.
출력: bag_dir/rec_<날짜_시각>/ (mcap). 노트북에서 scripts/fetch_bags.sh로 가져와 tools/analyze_bag.py로 본다.
record_on_start: true면 켜자마자 녹화하고 노드가 꺼질 때 멈춘다 (임무 2: 출발 신호 전부터 남겨 출발 순간을 놓치지 않는다).

와이파이로 노트북에서 녹화하면 스캔이 빠지므로(2026-10-26: 최대 4초) Pi에서 녹화한다.
카메라 영상은 크기가 커서 넣지 않는다. 큐브 인지 결과(/perception/cube)만 남긴다.
"""
import os
import signal
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

TOPICS = [
    '/scan', '/odom', '/cmd_vel', '/cmd_vel_nav', '/cmd_vel_approach',
    '/perception/cube', '/drive_node/enabled', '/drive_node/status', '/rosout',
    '/tf', '/tf_static',
]


class MissionRecorder(Node):
    def __init__(self):
        super().__init__('mission_recorder')
        self.declare_parameter('bag_dir', os.path.expanduser('~/bags'))
        self.declare_parameter('topics', TOPICS)
        self.declare_parameter('enable_topic', '/drive_node/enabled')
        self.declare_parameter('record_on_start', False)
        self.bag_dir = os.path.expanduser(self.get_parameter('bag_dir').value)
        self.topics = list(self.get_parameter('topics').value)
        self.proc = None
        self.path = None
        if self.get_parameter('record_on_start').value:
            self.start()
            return
        self.create_subscription(
            Bool, self.get_parameter('enable_topic').value, self.on_enabled,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.get_logger().info(f'주행 시작 시 {self.bag_dir}에 녹화')

    def on_enabled(self, msg):
        if msg.data and self.proc is None:
            self.start()
        elif not msg.data and self.proc is not None:
            self.stop()

    def start(self):
        os.makedirs(self.bag_dir, exist_ok=True)
        self.path = os.path.join(self.bag_dir, time.strftime('rec_%Y%m%d_%H%M%S'))
        # 새 세션으로 띄워 Ctrl+C가 녹화 프로세스에 바로 가지 않게 한다. 멈추는 것은 stop()이 한다.
        # 브링업을 `nohup ... &`로 띄우면 SIGINT 무시가 물려 내려와 stop()의 SIGINT가 안 먹고 강제 종료돼
        # metadata.yaml 없는 녹화가 남았다 (2026-10-28). 녹화 프로세스에서는 SIGINT를 기본 동작으로 되돌린다.
        self.proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-s', 'mcap', '-o', self.path, '--topics', *self.topics],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        self.get_logger().info(f'녹화 시작: {self.path}')

    def stop(self):
        # SIGINT로 멈춰야 메타데이터가 써진다.
        self.proc.send_signal(signal.SIGINT)
        try:
            self.proc.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.get_logger().warn('녹화가 10초 안에 끝나지 않아 강제 종료 (파일이 깨졌을 수 있음)')
        self.get_logger().info(f'녹화 정지: {self.path}')
        self.proc = None


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MissionRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # launch를 끄면 녹화도 정리해서 파일을 닫는다.
        if node.proc is not None:
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
