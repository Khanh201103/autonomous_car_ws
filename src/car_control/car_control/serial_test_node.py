import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class SerialTestNode(Node):
    def __init__(self):
        super().__init__('serial_test_node')

        self.declare_parameter('period', 2.0)
        self.declare_parameter('timeout', 1.0)

        self.period = max(0.2, float(self.get_parameter('period').value))
        self.timeout = max(0.1, float(self.get_parameter('timeout').value))

        self.connected = False
        self.sequence = 0
        self.pending_token = None
        self.sent_at = None
        self.connection_warning_printed = False

        self.ping_pub = self.create_publisher(String, '/serial/ping', 10)
        self.create_subscription(
            Bool,
            '/serial/connected',
            self.connection_callback,
            10
        )
        self.create_subscription(String, '/serial/tx', self.tx_callback, 10)
        self.create_subscription(String, '/serial/rx', self.rx_callback, 10)

        self.test_timer = self.create_timer(self.period, self.run_test)
        self.timeout_timer = self.create_timer(0.1, self.check_timeout)

        self.get_logger().info(
            'Waiting for serial_control_node and Arduino...'
        )

    def connection_callback(self, msg):
        was_connected = self.connected
        self.connected = bool(msg.data)

        if self.connected and not was_connected:
            self.connection_warning_printed = False
            self.get_logger().info('[OK] Serial port is connected')
        elif not self.connected and was_connected:
            self.get_logger().error('[FAIL] Serial port was disconnected')

    def tx_callback(self, msg):
        if self.pending_token and msg.data == f'PING:{self.pending_token}':
            self.get_logger().info(
                f'[TX] ROS wrote "{msg.data}" to the serial port'
            )

    def rx_callback(self, msg):
        self.get_logger().info(f'[RX] Arduino sent "{msg.data}"')

        if not self.pending_token:
            return

        expected = f'ACK:PING:{self.pending_token}'
        if msg.data != expected:
            return

        round_trip_ms = (time.monotonic() - self.sent_at) * 1000.0
        self.get_logger().info(
            '[OK] ROS sent the signal and Arduino received it '
            f'(ACK in {round_trip_ms:.1f} ms)'
        )
        self.pending_token = None
        self.sent_at = None

    def run_test(self):
        if not self.connected:
            if not self.connection_warning_printed:
                self.get_logger().warn(
                    '[WAIT] No real serial connection. Start '
                    'serial_control_node and check the Arduino USB port.'
                )
                self.connection_warning_printed = True
            return

        if self.pending_token:
            return

        self.sequence += 1
        token = f'TEST_{self.sequence}'

        msg = String()
        msg.data = token
        self.ping_pub.publish(msg)

        self.pending_token = token
        self.sent_at = time.monotonic()
        self.get_logger().info(f'[ROS] Published ping "{token}"')

    def check_timeout(self):
        if not self.pending_token:
            return

        elapsed = time.monotonic() - self.sent_at
        if elapsed < self.timeout:
            return

        self.get_logger().error(
            f'[FAIL] Arduino did not ACK "{self.pending_token}" '
            f'within {self.timeout:.1f} s'
        )
        self.pending_token = None
        self.sent_at = None


def main(args=None):
    rclpy.init(args=args)
    node = SerialTestNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
