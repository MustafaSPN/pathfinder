import json
import os
import time

import cv2
import numpy as np
import rclpy
import rclpy.executors
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from rover_bringup.perception_core import GroundProjector, RoadModel, RoadScanner, quat_to_matrix


class RoadPerception(Node):
    def __init__(self):
        super().__init__('road_perception')
        p = self.declare_parameter
        model_path = p('model', os.path.join(get_package_share_directory('rover_bringup'), 'models',
                                             'lraspp_s_rover.onnx')).value
        self.base_frame = p('base_frame', 'base_link').value
        self.ground_z = p('ground_z', -0.131).value
        self.rate_hz = p('rate_hz', 5.0).value
        self.range_max = p('range_max', 4.0).value
        self.obstacle_threshold = p('obstacle_threshold', 0.35).value
        threads = int(p('threads', 2).value)
        self.nav2 = bool(p('nav2', False).value)
        try:
            self.model = RoadModel(model_path, threads)
        except Exception as e:
            self.model = None
            self.get_logger().error(f'road model failed to load ({model_path}): {e}')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_info = None
        self.projector = None
        self.scanner = None
        self.last_frame = 0.0
        self.last_overlay = 0.0
        self.timings = []
        self.blocked_ratio = 0.0
        self.frames = 0
        topic = '/road_perception/scan' if self.nav2 else '/road_perception/scan_preview'
        self.scan_pub = self.create_publisher(LaserScan, topic, qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/road_perception/status', 10)
        self.overlay_pub = self.create_publisher(CompressedImage, '/road_perception/overlay', 1)
        self.create_subscription(CameraInfo, '/oak/rgb/camera_info', self.on_camera_info, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, '/oak/rgb/image_raw/compressed', self.on_image,
                                 qos_profile_sensor_data)
        self.create_timer(1.0, self.publish_status)
        if self.model:
            self.get_logger().info(f'road model {model_path} ({self.model.net.engine}), {self.rate_hz} Hz, '
                                   f'output {topic}')

    def on_camera_info(self, m):
        if self.camera_info is None:
            self.camera_info = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height, m.header.frame_id)

    def setup_projection(self, width, height):
        fx, fy, cx, cy, info_w, _, frame = self.camera_info
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, frame, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f'no TF {self.base_frame} <- {frame}: {e}', throttle_duration_sec=5.0)
            return False
        s = width / float(info_w) if info_w else 1.0
        tr = t.transform.translation
        self.projector = GroundProjector((fx * s, fy * s, cx * s, cy * s), quat_to_matrix(t.transform.rotation),
                                         [tr.x, tr.y, tr.z], width, height, self.ground_z)
        self.scanner = RoadScanner(self.projector, range_max=self.range_max,
                                   obstacle_threshold=self.obstacle_threshold)
        self.get_logger().info(f'ground projection ready: camera z={tr.z:.3f} m, image {width}x{height}, '
                               f'visible ground {np.nanmin(self.scanner.visible_range):.2f}-'
                               f'{np.nanmax(self.scanner.visible_range):.2f} m')
        return True

    def on_image(self, msg):
        now = time.monotonic()
        if self.model is None or self.camera_info is None or now - self.last_frame < 1.0 / self.rate_hz:
            return
        self.last_frame = now
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return
        h, w = image.shape[:2]
        if self.scanner is None or self.projector.width != w or self.projector.height != h:
            if not self.setup_projection(w, h):
                return
        t0 = time.monotonic()
        prob = self.model(image)
        ranges, blocked = self.scanner(prob)
        self.timings = (self.timings + [1000 * (time.monotonic() - t0)])[-20:]
        self.blocked_ratio = float(blocked.sum()) / max(1, int(self.scanner.valid.sum()))
        self.frames += 1
        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        scan.header.frame_id = self.base_frame
        scan.angle_min = float(self.scanner.angle_min)
        scan.angle_increment = float(self.scanner.angle_step)
        scan.angle_max = float(self.scanner.angle_min + self.scanner.angle_step * (self.scanner.count - 1))
        scan.range_min = float(self.scanner.range_min)
        scan.range_max = float(self.range_max)
        scan.scan_time = 1.0 / self.rate_hz
        scan.ranges = [float(v) for v in ranges]
        self.scan_pub.publish(scan)
        if self.overlay_pub.get_subscription_count() and now - self.last_overlay > 0.5:
            self.last_overlay = now
            self.publish_overlay(image, prob, blocked, msg.header)

    def publish_overlay(self, image, prob, blocked, header):
        h, w = image.shape[:2]
        road = cv2.resize((prob > 0.5).astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
        obstacle = cv2.resize(blocked.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
        out = image.copy()
        out[road] = (0.55 * out[road] + 0.45 * np.array([153, 211, 52])).astype(np.uint8)
        out[obstacle] = (0.45 * out[obstacle] + 0.55 * np.array([88, 99, 255])).astype(np.uint8)
        ok, buf = cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            m = CompressedImage()
            m.header = header
            m.format = 'jpeg'
            m.data = buf.tobytes()
            self.overlay_pub.publish(m)

    def publish_status(self):
        status = {'model': self.model is not None, 'nav2': self.nav2,
                  'engine': self.model.net.engine if self.model else None,
                  'ready': self.scanner is not None, 'frames': self.frames,
                  'ms': round(float(np.median(self.timings)), 1) if self.timings else None,
                  'blocked_ratio': round(self.blocked_ratio, 3)}
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    rclpy.init()
    node = RoadPerception()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
