import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool, Float32, String, UInt8

import serial
import time


class SerialControlNode(Node):
    def __init__(self):
        super().__init__('serial_control_node')

        self.declare_parameter('fake_serial', False)
        self.declare_parameter('protocol', 'nucleo')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 19200)
        self.declare_parameter('startup_timeout', 5.0)
        self.declare_parameter('wait_for_ready', False)
        self.declare_parameter('send_steering', True)
        self.declare_parameter('motor_run_value', 10)
        self.declare_parameter('use_direct_motor_value', False)

        self.fake_serial = bool(self.get_parameter('fake_serial').value)
        self.protocol = str(
            self.get_parameter('protocol').value
        ).strip().lower()
        self.port = self.get_parameter('port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.startup_timeout = float(
            self.get_parameter('startup_timeout').value
        )
        self.wait_for_ready = bool(
            self.get_parameter('wait_for_ready').value
        )
        self.send_steering = bool(
            self.get_parameter('send_steering').value
        )
        self.motor_run_value = int(
            self.get_parameter('motor_run_value').value
        )
        self.use_direct_motor_value = bool(
            self.get_parameter('use_direct_motor_value').value
        )

        if self.protocol not in ('arduino', 'nucleo'):
            raise ValueError(
                f'Unsupported serial protocol: {self.protocol}'
            )

        self.ser = None

        self.last_pwm = None
        self.last_steering = None

        self.tx_pub = self.create_publisher(String, '/serial/tx', 10)
        self.rx_pub = self.create_publisher(String, '/serial/rx', 10)
        self.connected_pub = self.create_publisher(
            Bool,
            '/serial/connected',
            10
        )

        if self.fake_serial:
            self.get_logger().info('serial_control_node started in FAKE mode')
        else:
            try:
                self.ser = serial.Serial()
                self.ser.port = self.port
                self.ser.baudrate = self.baudrate
                self.ser.timeout = 0.01
                self.ser.dtr = False
                self.ser.rts = False
                self.ser.open()

                if self.wait_for_ready:
                    if not self.wait_for_controller_ready():
                        self.get_logger().warn(
                            'Controller did not send READY before timeout'
                        )
                else:
                    time.sleep(0.2)

                self.get_logger().info(
                    'serial_control_node started REAL mode on '
                    f'{self.port}, baud={self.baudrate}, '
                    f'protocol={self.protocol}'
                )

            except Exception as e:
                self.get_logger().error(
                    f'Cannot open serial port {self.port}: {e}'
                )
                self.get_logger().error('Switching to FAKE mode')
                self.fake_serial = True

        self.motor_sub = self.create_subscription(
            UInt8,
            '/motor_pwm',
            self.motor_callback,
            10
        )

        self.steering_sub = self.create_subscription(
            Float32,
            '/steering_angle',
            self.steering_callback,
            10
        )

        self.ping_sub = self.create_subscription(
            String,
            '/serial/ping',
            self.ping_callback,
            10
        )

        # Đọc phản hồi ACK và phát trạng thái kết nối định kỳ.
        self.feedback_timer = self.create_timer(
            0.05,
            self.read_serial_feedback
        )
        self.status_timer = self.create_timer(
            1.0,
            self.publish_connection_status
        )

    def wait_for_controller_ready(self):
        self.get_logger().info('Waiting for controller READY...')
        deadline = time.monotonic() + max(0.1, self.startup_timeout)

        while time.monotonic() < deadline:
            line = self.ser.readline().decode(
                'utf-8',
                errors='ignore'
            ).strip()

            if line:
                self.get_logger().info(f'Controller startup: {line}')
                if line == 'READY':
                    return True

            time.sleep(0.02)

        return False

    def send_command(self, command, terminator='\n'):
        full_command = command + terminator

        if self.fake_serial:
            self.get_logger().info(f'Fake Serial Send: {command}')
            self.publish_text(self.tx_pub, command)
            return

        if self.ser is None or not self.ser.is_open:
            self.get_logger().error('Serial port is not open')
            return

        try:
            self.ser.write(full_command.encode('utf-8'))
            self.ser.flush()
            self.publish_text(self.tx_pub, command)
            self.get_logger().info(f'Serial Send: {command}')
        except Exception as e:
            self.get_logger().error(f'Serial write error: {e}')

    def motor_callback(self, msg):
        pwm = int(msg.data)
        pwm = max(0, min(255, pwm))

        # Tránh gửi lặp liên tục nếu giá trị không đổi
        if self.last_pwm == pwm:
            return

        self.last_pwm = pwm

        if self.protocol == 'nucleo':
            if self.use_direct_motor_value:
                value = pwm
            else:
                value = 0 if pwm == 0 else self.motor_run_value
            self.send_command(f'#1:{value};;', '\r\n')
        else:
            self.send_command(str(pwm))

    def steering_callback(self, msg):
        if not self.send_steering:
            return

        angle = float(msg.data)

        # Nucleo code gốc giới hạn góc lái từ -25 đến 22 độ.
        max_angle = 22.0 if self.protocol == 'nucleo' else 25.0
        angle = max(-25.0, min(max_angle, angle))

        # Tránh gửi lặp nếu thay đổi quá nhỏ
        if self.last_steering is not None:
            if abs(self.last_steering - angle) < 0.5:
                return

        self.last_steering = angle

        if self.protocol == 'nucleo':
            self.send_command(f'#2:{int(round(angle))};;', '\r\n')
        else:
            self.send_command(f'S:{angle:.2f}')

    def ping_callback(self, msg):
        token = msg.data.replace('\r', '').replace('\n', '').strip()
        if not token:
            self.get_logger().warn('Ignored empty serial ping')
            return

        if self.protocol == 'nucleo':
            self.get_logger().warn(
                'PING is not supported by the Nucleo protocol'
            )
            return

        self.send_command(f'PING:{token}')

    @staticmethod
    def publish_text(publisher, text):
        msg = String()
        msg.data = text
        publisher.publish(msg)

    def publish_connection_status(self):
        msg = Bool()
        msg.data = (
            not self.fake_serial
            and self.ser is not None
            and self.ser.is_open
        )
        self.connected_pub.publish(msg)

    def read_serial_feedback(self):
        if self.fake_serial:
            return

        if self.ser is None or not self.ser.is_open:
            return

        try:
            while self.ser.in_waiting > 0:
                line = self.ser.readline().decode(
                    'utf-8',
                    errors='ignore'
                ).strip()
                if line:
                    self.publish_text(self.rx_pub, line)
                    self.get_logger().info(f'Controller: {line}')
        except Exception as e:
            self.get_logger().warn(f'Serial read error: {e}')

    def destroy_node(self):
        if self.ser is not None and self.ser.is_open:
            try:
                if self.protocol == 'nucleo':
                    self.ser.write(b'#1:0;;\r\n')
                else:
                    self.ser.write(b'0\n')
                self.ser.flush()
            except Exception as e:
                self.get_logger().warn(f'Cannot send motor stop command: {e}')
            self.ser.close()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = SerialControlNode()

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
