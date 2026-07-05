import cv2
import math
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge


class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')

        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.steering_pub = self.create_publisher(
            Float32,
            '/lane/steering_angle',
            10
        )

        self.debug_image_pub = self.create_publisher(
            Image,
            '/lane/debug_image',
            10
        )

        self.old_lane_lines = None

        self.get_logger().info('lane_detection_node started')

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        try:
            steering_angle, debug_image = self.process_lane(frame)

            angle_msg = Float32()
            angle_msg.data = float(steering_angle)
            self.steering_pub.publish(angle_msg)
            self.get_logger().info(
                f'Lane steering angle: {steering_angle:.2f} deg',
                throttle_duration_sec=0.5
            )

            debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_image_pub.publish(debug_msg)

        except Exception as e:
            self.get_logger().error(f'lane processing error: {e}')

    def process_lane(self, frame):
        height, width, _ = frame.shape

        # Resize để xử lý nhẹ hơn, nếu muốn giữ nguyên thì comment dòng này
        frame = cv2.resize(frame, (640, 480))
        height, width, _ = frame.shape

        edges = self.detect_edges(frame)
        cropped_edges = self.region_of_interest(edges)

        line_segments = self.detect_line_segments(cropped_edges)
        lane_lines = self.average_slope_intercept(frame, line_segments)

        if len(lane_lines) > 0:
            self.old_lane_lines = lane_lines
        elif self.old_lane_lines is not None:
            lane_lines = self.old_lane_lines

        steering_angle = self.get_steering_angle(frame, lane_lines)

        lane_image = self.display_lines(frame, lane_lines)
        heading_image = self.display_heading_line(lane_image, steering_angle)

        debug_image = cv2.addWeighted(frame, 0.8, heading_image, 1.0, 1.0)

        # Đưa về góc thật: trái âm, phải dương
        steering_output = steering_angle - 90

        cv2.putText(
            debug_image,
            f'Steering: {steering_output:.2f} deg',
            (30, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.0,
            (0, 255, 0),
            2
        )

        return steering_output, debug_image

    def detect_edges(self, img):
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (7, 7), 0)
        edges = cv2.Canny(blur, 100, 200)
        return edges

    def region_of_interest(self, canny):
        height, width = canny.shape
        mask = np.zeros_like(canny)

        # Vùng quan tâm: nửa dưới ảnh
        polygon = np.array([[
            (50, height),
            (width - 50, height),
            (width - 50, int(height * 0.45)),
            (50, int(height * 0.45))
        ]], np.int32)

        cv2.fillPoly(mask, polygon, 255)
        masked_image = cv2.bitwise_and(canny, mask)
        return masked_image

    def detect_line_segments(self, cropped_edges):
        rho = 1
        theta = np.pi / 180
        min_threshold = 20

        line_segments = cv2.HoughLinesP(
            cropped_edges,
            rho,
            theta,
            min_threshold,
            np.array([]),
            minLineLength=60,
            maxLineGap=200
        )

        return line_segments

    def average_slope_intercept(self, frame, line_segments):
        lane_lines = []

        if line_segments is None:
            return lane_lines

        height, width, _ = frame.shape

        left_fit = []
        right_fit = []

        left_region_boundary = width * 0.5
        right_region_boundary = width * 0.5

        for line_segment in line_segments:
            for x1, y1, x2, y2 in line_segment:
                if x1 == x2:
                    continue

                fit = np.polyfit((x1, x2), (y1, y2), 1)
                slope = fit[0]
                intercept = fit[1]

                # Bỏ các line gần ngang để tránh nhiễu
                if abs(slope) < 0.3:
                    continue

                if slope < 0:
                    if (
                        x1 < left_region_boundary
                        and x2 < left_region_boundary
                    ):
                        left_fit.append((slope, intercept))
                else:
                    if (
                        x1 > right_region_boundary
                        and x2 > right_region_boundary
                    ):
                        right_fit.append((slope, intercept))

        if len(left_fit) > 0:
            left_fit_average = np.average(left_fit, axis=0)
            lane_lines.append(self.make_points(frame, left_fit_average))

        if len(right_fit) > 0:
            right_fit_average = np.average(right_fit, axis=0)
            lane_lines.append(self.make_points(frame, right_fit_average))

        return lane_lines

    def make_points(self, frame, line):
        height, width, _ = frame.shape
        slope, intercept = line

        y1 = height
        y2 = int(y1 * 0.5)

        if abs(slope) < 0.001:
            slope = 0.001

        x1 = int((y1 - intercept) / slope)
        x2 = int((y2 - intercept) / slope)

        x1 = max(-width, min(2 * width, x1))
        x2 = max(-width, min(2 * width, x2))

        return [[x1, y1, x2, y2]]

    def get_steering_angle(self, frame, lane_lines):
        height, width, _ = frame.shape

        if len(lane_lines) == 2:
            left_x1, left_y1, left_x2, left_y2 = lane_lines[0][0]
            right_x1, right_y1, right_x2, right_y2 = lane_lines[1][0]

            mid = width / 2
            lane_center = (left_x2 + right_x2) / 2
            x_offset = lane_center - mid
            y_offset = height / 2

        elif len(lane_lines) == 1:
            x1, y1, x2, y2 = lane_lines[0][0]
            x_offset = x2 - x1
            y_offset = height / 2

        else:
            x_offset = 0
            y_offset = height / 2

        # Giảm độ nhạy góc lái
        alpha = 0.6
        angle_to_mid_radian = (1 - alpha) * math.atan(x_offset / y_offset)
        angle_to_mid_deg = int(angle_to_mid_radian * 180.0 / math.pi)

        steering_angle = angle_to_mid_deg + 90

        # Giới hạn góc để tránh vẽ lỗi
        steering_angle = max(45, min(135, steering_angle))

        return steering_angle

    def display_lines(self, image, lines):
        line_image = np.zeros_like(image)

        if lines is not None:
            for line in lines:
                if len(line) == 1:
                    x1, y1, x2, y2 = line[0]
                    cv2.line(
                        line_image,
                        (x1, y1),
                        (x2, y2),
                        (255, 0, 0),
                        8
                    )

        return line_image

    def display_heading_line(self, frame, steering_angle):
        heading_image = np.zeros_like(frame)
        height, width, _ = frame.shape

        steering_angle_radian = steering_angle / 180.0 * math.pi

        x1 = int(width / 2)
        y1 = height

        if abs(math.tan(steering_angle_radian)) < 0.001:
            x2 = x1
        else:
            x2 = int(x1 - height / 2 / math.tan(steering_angle_radian))

        y2 = int(height * 0.6)

        cv2.line(
            heading_image,
            (x1, y1),
            (x2, y2),
            (0, 255, 0),
            5
        )

        return heading_image


def main(args=None):
    rclpy.init(args=args)

    node = LaneDetectionNode()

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
