#!/usr/bin/env python3
import rclpy
import cv2
import numpy as np
import torch

torch.set_num_threads(2)   # leave the remaining cores for Gazebo and Nav2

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
        self.declare_parameter('depth_topic', '/rgbd_camera/depth_image')
        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('conf_threshold', 0.5)
        self.declare_parameter('max_fps', 3.0)
        self.declare_parameter('publish_debug_image', True)

        image_topic         = self.get_parameter('image_topic').value
        depth_topic         = self.get_parameter('depth_topic').value
        model_path          = self.get_parameter('model_path').value
        self.conf_threshold = self.get_parameter('conf_threshold').value
        self.min_period     = 1.0 / self.get_parameter('max_fps').value
        self.publish_debug  = self.get_parameter('publish_debug_image').value

        self.bridge = CvBridge()
        self.model  = YOLO(model_path)        # weights auto-download on first run
        self.last_t = self.get_clock().now()
        self.latest_depth = None              # most recent depth frame (meters or mm)
        self.latest_depth_encoding = None

        self.sub = self.create_subscription(
            Image, image_topic, self.on_image, qos_profile_sensor_data)
        # Subscribe to depth frames using sensor QoS to match RGB camera stream
        self.depth_sub = self.create_subscription(
            Image, depth_topic, self.on_depth, qos_profile_sensor_data)
        self.pub = self.create_publisher(Detection2DArray, 'detections', 10)
        if self.publish_debug:
            self.debug_pub = self.create_publisher(Image, 'detections_image', 10)

        self.get_logger().info(
            f'Detector running, subscribed to {image_topic} and {depth_topic}')
        self.get_logger().info(f'torch threads: {torch.get_num_threads()}')

    def on_depth(self, msg: Image):
        """Cache the latest depth image without altering its native encoding."""
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        self.latest_depth_encoding = msg.encoding

    def _median_bbox_depth(self, x1: float, y1: float, x2: float, y2: float,
                           rgb_w: int, rgb_h: int) -> float | None:
        """Return median valid depth (meters) from the central 50% of an RGB bbox."""
        if self.latest_depth is None:
            return None

        # Scale RGB bbox coordinates in case depth and RGB resolutions differ
        depth_h, depth_w = self.latest_depth.shape[:2]
        sx = depth_w / float(rgb_w)
        sy = depth_h / float(rgb_h)

        # Central 50% of the bounding box to avoid background bleed at edges
        cx = (x1 + x2) * 0.5 * sx
        cy = (y1 + y2) * 0.5 * sy
        half_w = max(1.0, (x2 - x1) * 0.25 * sx)
        half_h = max(1.0, (y2 - y1) * 0.25 * sy)

        u1 = max(0, int(cx - half_w))
        u2 = min(depth_w, int(cx + half_w))
        v1 = max(0, int(cy - half_h))
        v2 = min(depth_h, int(cy + half_h))
        if u2 <= u1 or v2 <= v1:
            return None

        patch = self.latest_depth[v1:v2, u1:u2].astype(np.float32)
        if self.latest_depth_encoding == '16UC1':
            patch = patch / 1000.0  # mm -> m

        # Ignore NaN, Inf, and zero/invalid depth readings before taking the median
        valid = patch[np.isfinite(patch) & (patch > 0.0)]
        if valid.size == 0:
            return None
        return float(np.median(valid))

    def on_image(self, msg: Image):
        now = self.get_clock().now()
        if (now - self.last_t).nanoseconds * 1e-9 < self.min_period:
            return
        self.last_t = now

        frame   = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        rgb_h, rgb_w = frame.shape[:2]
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
            # Attach median distance (m) in pose.position.z for downstream 3D projection
            median_depth = self._median_bbox_depth(x1, y1, x2, y2, rgb_w, rgb_h)
            if median_depth is not None:
                hyp.pose.pose.position.z = median_depth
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
                depth_z = det.results[0].pose.pose.position.z
                nh = bh / img_h          # normalized height
                label = f'person h:{nh:.2f} c:{conf:.2f}'
                if depth_z > 0.0:
                    label += f' d:{depth_z:.2f}m'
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
