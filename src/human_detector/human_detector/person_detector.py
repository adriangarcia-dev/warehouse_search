#!/usr/bin/env python3
import rclpy
import cv2

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from vision_msgs.msg import (Detection2DArray, Detection2D, ObjectHypothesisWithPose)
from cv_bridge import CvBridge
from ultralytics import YOLO


class PersonDetector(Node):
    def __init__(self):
        super().__init__('person_detector')

        self.declare_parameter('image_topic', '/rgbd_camera/image')
        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('conf_threshold', 0.5)
        self.declare_parameter('max_fps', 3.0)
        self.declare_parameter('publish_debug_image', True)

        image_topic         = self.get_parameter('image_topic').value
        model_path          = self.get_parameter('model_path').value
        self.conf_threshold = self.get_parameter('conf_threshold').value
        self.min_period     = 1.0 / self.get_parameter('max_fps').value
        self.publish_debug  = self.get_parameter('publish_debug_image').value

        self.bridge = CvBridge()
        self.model  = YOLO(model_path)        # weights auto-download on first run
        self.last_t = self.get_clock().now()

        self.sub = self.create_subscription(
            Image, image_topic, self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(Detection2DArray, 'detections', 10)
        if self.publish_debug:
            self.debug_pub = self.create_publisher(Image, 'detections_image', 10)

        self.get_logger().info(f'Detector running, subscribed to {image_topic}')

    def on_image(self, msg: Image):
        now = self.get_clock().now()
        if (now - self.last_t).nanoseconds * 1e-9 < self.min_period:
            return
        self.last_t = now

        frame   = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        results = self.model(frame, classes=[0], conf=self.conf_threshold, verbose=False)[0]

        out = Detection2DArray()
        out.header = msg.header

        for box in results.boxes:
            conf = float(box.conf[0])
            x1, y1, x2, y2 = box.xyxy[0].tolist()

            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x = (x1 + x2) / 2.0
            det.bbox.center.position.y = (y1 + y2) / 2.0
            det.bbox.size_x = float(x2 - x1)
            det.bbox.size_y = float(y2 - y1)

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = 'person'
            hyp.hypothesis.score    = conf
            det.results.append(hyp)
            out.detections.append(det)

        if self.publish_debug:
            annotated = frame.copy()
            img_h = frame.shape[0]
            for det in out.detections:
                cx, cy = det.bbox.center.position.x, det.bbox.center.position.y
                bw, bh = det.bbox.size_x, det.bbox.size_y
                x1, y1 = int(cx - bw / 2), int(cy - bh / 2)
                x2, y2 = int(cx + bw / 2), int(cy + bh / 2)
                conf = det.results[0].hypothesis.score
                nh = bh / img_h          # normalized height
                label = f'person |h: {nh:.2f} |c: {conf:.2f}'
                cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(annotated, label, (x1, y1 - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            dbg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            dbg.header = msg.header
            self.debug_pub.publish(dbg)

        self.pub.publish(out)


def main():
    rclpy.init()
    node = PersonDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()