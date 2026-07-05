import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class VideoCameraNode(Node):
    def __init__(self):
        super().__init__('video_camera_node')

        self.declare_parameter('video_path', '')
        self.declare_parameter('camera_id', 0)
        self.declare_parameter('use_camera', False)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)

        self.video_path = self.get_parameter('video_path').value
        self.camera_id = int(self.get_parameter('camera_id').value)
        self.use_camera = bool(self.get_parameter('use_camera').value)
        self.fps = float(self.get_parameter('fps').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)

        self.bridge = CvBridge()

        self.publisher = self.create_publisher(
            Image,
            '/camera/image_raw',
            10
        )

        if self.use_camera:
            # Dùng V4L2 backend cho Linux camera
            self.cap = cv2.VideoCapture(self.camera_id, cv2.CAP_V4L2)

            # Ép camera dùng luồng MJPG màu nếu camera hỗ trợ
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.cap.set(cv2.CAP_PROP_FPS, self.fps)

            self.get_logger().info(
                f'Using camera id: {self.camera_id}, '
                f'{self.width}x{self.height}@{self.fps}fps'
            )

        else:
            self.cap = cv2.VideoCapture(self.video_path)
            self.get_logger().info(f'Using video file: {self.video_path}')

        if not self.cap.isOpened():
            self.get_logger().error('Cannot open video/camera source')
            return

        real_width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        real_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        real_fps = self.cap.get(cv2.CAP_PROP_FPS)

        self.get_logger().info(
            f'Opened source: {real_width}x{real_height}, fps={real_fps}'
        )

        timer_period = 1.0 / self.fps
        self.timer = self.create_timer(timer_period, self.publish_frame)

        self.get_logger().info('video_camera_node started. Publishing /camera/image_raw')

    def publish_frame(self):
        ret, frame = self.cap.read()

        if not ret or frame is None:
            self.get_logger().warn('End of video or failed to read frame. Restarting...')
            if not self.use_camera:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            return

        # Nếu camera trả ảnh xám 1 kênh: H x W
        if len(frame.shape) == 2:
            frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

        # Nếu camera trả ảnh xám dạng H x W x 1
        elif len(frame.shape) == 3 and frame.shape[2] == 1:
            frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

        # Nếu camera trả ảnh 4 kênh BGRA
        elif len(frame.shape) == 3 and frame.shape[2] == 4:
            frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_frame'

        self.publisher.publish(msg)

    def destroy_node(self):
        if hasattr(self, 'cap'):
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VideoCameraNode()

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
