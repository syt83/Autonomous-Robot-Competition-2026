"""출발 대기 노드 mission2_starter (Pi에서 launch가 띄운다). go 신호를 받자마자 mission2_node를 켠다.

go를 빨리 하려고 따로 둔다. 임무 1처럼 go 때 새 python 프로세스로 ROS를 켜면 노드를 찾는 데만 1초 넘게 걸린다.
이 노드는 미리 /mission2_node/enable을 찾아 두고, go 파일(FIFO)에 한 줄이 들어오면 바로 부른다.
노트북의 mission2.sh go는 ssh로 이 파일에 'go'를 쓰기만 한다 (ROS를 불러오지 않는다).

  go 파일    fifo_path (기본 ~/.mission2/go). 'go' → 출발, 'stop' → 정지
  ready 파일 ready_path (기본 ~/.mission2/ready). 서비스를 찾았고 /mission2_node/ready가 true면 만든다.
             mission2.sh ready가 이 파일이 생기기를 기다린다. 준비가 풀리면 지운다
경기 중에는 아무것도 받지 않는다. go 뒤 통신은 규정 위반이다 (go와 stop은 경기 전·연습용).
"""
import os
import stat
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class Starter(Node):
    def __init__(self):
        super().__init__('mission2_starter')
        self.declare_parameter('fifo_path', '~/.mission2/go')
        self.declare_parameter('ready_path', '~/.mission2/ready')
        self.declare_parameter('enable_service', '/mission2_node/enable')
        self.declare_parameter('ready_topic', '/mission2_node/ready')
        self.fifo = os.path.expanduser(self.get_parameter('fifo_path').value)
        self.ready_file = os.path.expanduser(self.get_parameter('ready_path').value)
        os.makedirs(os.path.dirname(self.fifo), exist_ok=True)
        os.makedirs(os.path.dirname(self.ready_file), exist_ok=True)
        self._remove(self.ready_file)
        if os.path.exists(self.fifo) and not stat.S_ISFIFO(os.stat(self.fifo).st_mode):
            os.remove(self.fifo)
        if not os.path.exists(self.fifo):
            os.mkfifo(self.fifo, 0o600)
        self.client = self.create_client(SetBool, self.get_parameter('enable_service').value)
        self.node_ready = False
        self.announced = None
        self.create_subscription(Bool, self.get_parameter('ready_topic').value, self.on_ready,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.2, self.update_ready_file)
        threading.Thread(target=self.read_fifo, daemon=True).start()
        self.get_logger().info(f'출발 대기: {self.fifo}에 go를 쓰면 출발')

    def on_ready(self, msg):
        self.node_ready = bool(msg.data)

    def update_ready_file(self):
        ready = self.node_ready and self.client.service_is_ready()
        if ready == self.announced:
            return
        self.announced = ready
        if ready:
            with open(self.ready_file, 'w', encoding='utf-8') as f:
                f.write(time.strftime('%Y-%m-%d %H:%M:%S') + '\n')
            self.get_logger().info('준비 완료: go를 기다림')
        else:
            self._remove(self.ready_file)
            self.get_logger().warn('준비 안 됨 (mission2_node 서비스, 센서, 그리퍼 열림을 기다림)')

    def read_fifo(self):
        while rclpy.ok():
            # 쓰는 쪽이 열 때까지 막힌다. 쓰고 닫으면 EOF라 다시 연다
            with open(self.fifo, encoding='utf-8') as f:
                for line in f:
                    word = line.strip()
                    if word in ('go', 'stop'):
                        self.send(word == 'go')
                    elif word:
                        self.get_logger().warn(f'모르는 신호: {word!r}')

    def send(self, on):
        name = '출발' if on else '정지'
        if not self.client.service_is_ready():
            self.get_logger().error(f'{name} 실패: mission2_node 서비스가 없음')
            return
        sent = time.monotonic()
        future = self.client.call_async(SetBool.Request(data=on))
        self.get_logger().info(f'{name} 신호 보냄')
        future.add_done_callback(lambda f: self.get_logger().info(
            f'{name} 응답 {(time.monotonic() - sent) * 1000:.0f} ms: '
            f'{f.result().message if f.result() else f.exception()}'))

    def destroy_node(self):
        self._remove(self.ready_file)
        super().destroy_node()

    @staticmethod
    def _remove(path):
        try:
            os.remove(path)
        except FileNotFoundError:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = Starter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
