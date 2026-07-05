import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32, String, UInt8


class DecisionNode(Node):
    def __init__(self):
        super().__init__('decision_node')

        self.declare_parameter('motor_enabled', True)
        self.declare_parameter('normal_speed', 30)
        self.declare_parameter('slow_speed', 15)
        self.declare_parameter('max_steering_angle', 25.0)
        self.declare_parameter('steering_gain', 1.0)
        self.declare_parameter('steering_offset', 0.0)
        self.declare_parameter('invert_steering', False)
        self.declare_parameter('sign_labels', ['stop', 'red'])
        self.declare_parameter(
            'slow_sign_labels',
            ['parking-sign', 'yellow', '9']
        )
        self.declare_parameter('sign_slow_distance', 50.0)
        self.declare_parameter('sign_stop_distance', 10.0)
        self.declare_parameter('obstacle_stop_distance', 15.0)
        self.declare_parameter('stop_hold_seconds', 1.0)

        self.motor_enabled = bool(
            self.get_parameter('motor_enabled').value
        )
        self.normal_speed = self.clamp_motor_value(
            self.get_parameter('normal_speed').value
        )
        self.slow_speed = self.clamp_motor_value(
            self.get_parameter('slow_speed').value
        )
        self.max_steering_angle = float(
            self.get_parameter('max_steering_angle').value
        )
        self.steering_gain = float(
            self.get_parameter('steering_gain').value
        )
        self.steering_offset = float(
            self.get_parameter('steering_offset').value
        )
        self.invert_steering = bool(
            self.get_parameter('invert_steering').value
        )
        self.sign_labels = {
            str(label).strip().lower()
            for label in self.get_parameter('sign_labels').value
        }
        self.slow_sign_labels = {
            str(label).strip().lower()
            for label in self.get_parameter('slow_sign_labels').value
        }
        self.sign_slow_distance = max(
            0.0,
            float(self.get_parameter('sign_slow_distance').value)
        )
        self.sign_stop_distance = max(
            0.0,
            float(self.get_parameter('sign_stop_distance').value)
        )
        self.obstacle_stop_distance = max(
            0.0,
            float(self.get_parameter('obstacle_stop_distance').value)
        )
        self.stop_hold_seconds = max(
            0.0,
            float(self.get_parameter('stop_hold_seconds').value)
        )

        self.lane_angle = 0.0
        self.object_name = 'none'
        self.object_distance = -1.0
        self.object_distance_received = False
        self.obstacle_name = 'none'
        self.obstacle_distance = -1.0
        self.obstacle_distance_received = False
        self.stop_until_ns = 0
        self.stop_reason = 'none'

        self.lane_sub = self.create_subscription(
            Float32,
            '/lane/steering_angle',
            self.lane_callback,
            10
        )

        self.object_sub = self.create_subscription(
            String,
            '/object/name',
            self.object_callback,
            10
        )

        self.distance_sub = self.create_subscription(
            Float32,
            '/object/distance',
            self.distance_callback,
            10
        )

        self.obstacle_sub = self.create_subscription(
            String,
            '/obstacle/name',
            self.obstacle_callback,
            10
        )

        self.obstacle_distance_sub = self.create_subscription(
            Float32,
            '/obstacle/distance',
            self.obstacle_distance_callback,
            10
        )

        self.motor_pub = self.create_publisher(
            UInt8,
            '/motor_pwm',
            10
        )

        self.steering_pub = self.create_publisher(
            Float32,
            '/steering_angle',
            10
        )

        self.timer = self.create_timer(0.1, self.publish_command)

        self.get_logger().info('decision_node started')

    def lane_callback(self, msg):
        self.lane_angle = float(msg.data)

    def object_callback(self, msg):
        self.object_name = msg.data.strip().lower()
        self.object_distance_received = False

    def distance_callback(self, msg):
        self.object_distance = float(msg.data)
        self.object_distance_received = True

    def obstacle_callback(self, msg):
        self.obstacle_name = msg.data.strip().lower()
        self.obstacle_distance_received = False

    def obstacle_distance_callback(self, msg):
        self.obstacle_distance = float(msg.data)
        self.obstacle_distance_received = True

    def publish_command(self):
        steering = self.lane_angle * self.steering_gain
        if self.invert_steering:
            steering = -steering
        steering += self.steering_offset

        # Giới hạn góc đánh lái trước khi gửi sang Nucleo.
        steering = max(
            -self.max_steering_angle,
            min(self.max_steering_angle, steering)
        )

        stop_sign_detected = (
            self.object_name in self.sign_labels
            and self.object_distance_received
            and self.object_distance >= 0.0
        )
        slow_sign_detected = (
            self.object_name in self.slow_sign_labels
            and self.object_distance_received
            and self.object_distance >= 0.0
        )
        obstacle_detected = (
            self.obstacle_name != 'none'
            and self.obstacle_distance_received
            and self.obstacle_distance >= 0.0
        )
        should_stop_for_sign = (
            stop_sign_detected
            and self.object_distance <= self.sign_stop_distance
        )
        should_slow_for_sign = (
            (stop_sign_detected or slow_sign_detected)
            and self.object_distance <= self.sign_slow_distance
        )
        should_stop_for_obstacle = (
            obstacle_detected
            and self.obstacle_distance <= self.obstacle_stop_distance
        )

        now_ns = self.get_clock().now().nanoseconds
        if should_stop_for_obstacle or should_stop_for_sign:
            hold_ns = int(self.stop_hold_seconds * 1_000_000_000)
            self.stop_until_ns = max(
                self.stop_until_ns,
                now_ns + hold_ns
            )
            if should_stop_for_obstacle:
                self.stop_reason = 'obstacle'
            else:
                self.stop_reason = 'sign'

        if not self.motor_enabled:
            speed = 0
            state = 'DISABLED'
        elif now_ns < self.stop_until_ns:
            speed = 0
            state = f'STOP_{self.stop_reason.upper()}'
        elif should_slow_for_sign:
            speed = self.slow_speed
            state = 'SLOW_SIGN'
        else:
            speed = self.normal_speed
            state = 'NORMAL'
            self.stop_reason = 'none'

        motor_msg = UInt8()
        motor_msg.data = speed

        steering_msg = Float32()
        steering_msg.data = steering

        self.motor_pub.publish(motor_msg)
        self.steering_pub.publish(steering_msg)

        self.get_logger().info(
            f'State={state}, Speed={speed}, '
            f'Steering={steering:.2f}, '
            f'Sign={self.object_name}@{self.object_distance:.2f}cm, '
            f'Obstacle={self.obstacle_name}'
            f'@{self.obstacle_distance:.2f}cm',
            throttle_duration_sec=1.0
        )

    @staticmethod
    def clamp_motor_value(value):
        return max(0, min(255, int(value)))


def main(args=None):
    rclpy.init(args=args)

    node = DecisionNode()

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
