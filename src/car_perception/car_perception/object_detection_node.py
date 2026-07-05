import os
import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import String, Float32, Int32
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory


try:
    from tflite_runtime.interpreter import Interpreter
except ImportError:
    from tensorflow.lite.python.interpreter import Interpreter


class ObjectDetectionNode(Node):
    def __init__(self):
        super().__init__('object_detection_node')

        model_directory = os.path.join(
            get_package_share_directory('car_perception'),
            'model'
        )
        self.declare_parameter(
            'model_path',
            os.path.join(model_directory, 'detect.tflite')
        )
        self.declare_parameter(
            'label_path',
            os.path.join(model_directory, 'labelmap.txt')
        )
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('process_every_n_frames', 2)
        self.declare_parameter('debug_width', 640)
        self.declare_parameter(
            'obstacle_labels',
            ['obstacles', 'car2', 'person']
        )

        self.model_path = self.get_parameter('model_path').value
        self.label_path = self.get_parameter('label_path').value
        self.min_confidence = float(self.get_parameter('min_confidence').value)
        self.process_every_n_frames = int(self.get_parameter('process_every_n_frames').value)
        self.debug_width = max(
            0,
            int(self.get_parameter('debug_width').value)
        )
        self.obstacle_labels = {
            str(label).strip().lower()
            for label in self.get_parameter('obstacle_labels').value
        }

        self.bridge = CvBridge()
        self.frame_count = 0

        if not os.path.exists(self.model_path):
            self.get_logger().error(f'Model file not found: {self.model_path}')
            return

        if not os.path.exists(self.label_path):
            self.get_logger().error(f'Label file not found: {self.label_path}')
            return

        with open(self.label_path, 'r') as f:
            self.labels = [line.strip() for line in f.readlines()]

        self.interpreter = Interpreter(model_path=self.model_path)
        self.interpreter.allocate_tensors()

        self.input_details = self.interpreter.get_input_details()
        self.output_details = self.interpreter.get_output_details()

        self.input_height = self.input_details[0]['shape'][1]
        self.input_width = self.input_details[0]['shape'][2]
        self.float_input = self.input_details[0]['dtype'] == np.float32

        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.name_pub = self.create_publisher(
            String,
            '/object/name',
            10
        )

        self.distance_pub = self.create_publisher(
            Float32,
            '/object/distance',
            10
        )

        self.class_id_pub = self.create_publisher(
            Int32,
            '/object/class_id',
            10
        )

        self.obstacle_name_pub = self.create_publisher(
            String,
            '/obstacle/name',
            10
        )

        self.obstacle_distance_pub = self.create_publisher(
            Float32,
            '/obstacle/distance',
            10
        )

        self.debug_image_pub = self.create_publisher(
            Image,
            '/object/debug_image',
            10
        )

        self.get_logger().info('object_detection_node started')
        self.get_logger().info(f'Model: {self.model_path}')
        self.get_logger().info(f'Labels: {self.labels}')

    def image_callback(self, msg):
        self.frame_count += 1

        if self.process_every_n_frames > 1:
            if self.frame_count % self.process_every_n_frames != 0:
                return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        try:
            detection = self.detect_objects(frame)
            (
                object_name,
                class_id,
                distance,
                confidence,
                obstacle_name,
                obstacle_distance,
                obstacle_confidence,
                debug_image
            ) = detection

            name_msg = String()
            name_msg.data = object_name

            class_msg = Int32()
            class_msg.data = int(class_id)

            distance_msg = Float32()
            distance_msg.data = float(distance)

            self.name_pub.publish(name_msg)
            self.class_id_pub.publish(class_msg)
            self.distance_pub.publish(distance_msg)

            obstacle_name_msg = String()
            obstacle_name_msg.data = obstacle_name

            obstacle_distance_msg = Float32()
            obstacle_distance_msg.data = float(obstacle_distance)

            self.obstacle_name_pub.publish(obstacle_name_msg)
            self.obstacle_distance_pub.publish(obstacle_distance_msg)

            if self.debug_width > 0:
                image_height, image_width = debug_image.shape[:2]
                if image_width != self.debug_width:
                    debug_height = max(
                        1,
                        int(image_height * self.debug_width / image_width)
                    )
                    debug_image = cv2.resize(
                        debug_image,
                        (self.debug_width, debug_height),
                        interpolation=cv2.INTER_AREA
                    )

            debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_image_pub.publish(debug_msg)

            self.get_logger().info(
                f'Object={object_name}, class_id={class_id}, '
                f'distance={distance:.2f}, conf={confidence:.2f}, '
                f'obstacle={obstacle_name}, '
                f'obstacle_distance={obstacle_distance:.2f}, '
                f'obstacle_conf={obstacle_confidence:.2f}',
                throttle_duration_sec=1.0
            )

        except Exception as e:
            self.get_logger().error(f'object detection error: {e}')

    def detect_objects(self, frame):
        debug_image = frame.copy()

        image_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        im_h, im_w, _ = frame.shape

        image_resized = cv2.resize(image_rgb, (self.input_width, self.input_height))
        input_data = np.expand_dims(image_resized, axis=0)

        if self.float_input:
            input_data = (np.float32(input_data) - 127.5) / 127.5

        self.interpreter.set_tensor(self.input_details[0]['index'], input_data)
        self.interpreter.invoke()

        # Theo code cũ của bạn:
        # scores  = output_details[0]
        # boxes   = output_details[1]
        # classes = output_details[3]
        scores = self.interpreter.get_tensor(self.output_details[0]['index'])[0]
        boxes = self.interpreter.get_tensor(self.output_details[1]['index'])[0]
        classes = self.interpreter.get_tensor(self.output_details[3]['index'])[0]

        best_score = 0.0
        best_name = 'none'
        best_class_id = -1
        best_distance = -1.0
        best_box = None
        best_obstacle_name = 'none'
        best_obstacle_distance = -1.0
        best_obstacle_score = 0.0
        best_obstacle_box = None

        for i in range(len(scores)):
            score = float(scores[i])

            if score < self.min_confidence or score > 1.0:
                continue

            class_id = int(classes[i])

            if class_id < 0 or class_id >= len(self.labels):
                object_name = f'class_{class_id}'
            else:
                object_name = self.labels[class_id]

            ymin = int(max(1, boxes[i][0] * im_h))
            xmin = int(max(1, boxes[i][1] * im_w))
            ymax = int(min(im_h, boxes[i][2] * im_h))
            xmax = int(min(im_w, boxes[i][3] * im_w))

            box_width = xmax - xmin

            # Công thức khoảng cách lấy từ code cũ của bạn
            distance = max(
                0.0,
                float((-0.4412) * int(box_width) + 63.9706)
            )

            is_obstacle = object_name.strip().lower() in self.obstacle_labels
            obstacle_is_closer = (
                best_obstacle_distance < 0.0
                or distance < best_obstacle_distance
            )
            if is_obstacle and obstacle_is_closer:
                best_obstacle_name = object_name
                best_obstacle_distance = distance
                best_obstacle_score = score
                best_obstacle_box = (xmin, ymin, xmax, ymax)
            elif not is_obstacle and score > best_score:
                best_score = score
                best_name = object_name
                best_class_id = class_id
                best_distance = distance
                best_box = (xmin, ymin, xmax, ymax)

        if best_box is not None:
            xmin, ymin, xmax, ymax = best_box

            cv2.rectangle(debug_image, (xmin, ymin), (xmax, ymax), (0, 0, 255), 2)

            label = f'{best_name}: {int(best_score * 100)}%, Dist: {best_distance:.1f}'
            cv2.putText(
                debug_image,
                label,
                (xmin, max(30, ymin - 10)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2
            )
        if best_obstacle_box is not None:
            xmin, ymin, xmax, ymax = best_obstacle_box
            cv2.rectangle(
                debug_image,
                (xmin, ymin),
                (xmax, ymax),
                (0, 0, 255),
                3
            )
            obstacle_label = (
                f'OBSTACLE {best_obstacle_name}: '
                f'{int(best_obstacle_score * 100)}%, '
                f'Dist: {best_obstacle_distance:.1f}'
            )
            cv2.putText(
                debug_image,
                obstacle_label,
                (xmin, min(im_h - 10, ymax + 25)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2
            )

        if best_box is None and best_obstacle_box is None:
            cv2.putText(
                debug_image,
                'Object: none',
                (30, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 255, 255),
                2
            )

        return (
            best_name,
            best_class_id,
            best_distance,
            best_score,
            best_obstacle_name,
            best_obstacle_distance,
            best_obstacle_score,
            debug_image
        )


def main(args=None):
    rclpy.init(args=args)

    node = ObjectDetectionNode()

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
