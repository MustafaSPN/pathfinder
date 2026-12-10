import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
import rclpy.executors
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from rover_bringup.perception_core import (GroundProjector, PersonDetector, person_position, quat_to_matrix,
                                           refine_with_scan, yaw_of)

IDLE, SEARCHING, FOLLOWING, LOST = 'IDLE', 'SEARCHING', 'FOLLOWING', 'LOST'


class PersonFollower(Node):
    def __init__(self):
        super().__init__('person_follower')
        p = self.declare_parameter
        share = get_package_share_directory('rover_bringup')
        model_path = p('model', os.path.join(share, 'models', 'yolo11n.onnx')).value
        self.bt_xml = p('bt_xml', os.path.join(share, 'config', 'person_follow_bt.xml')).value
        self.base_frame = p('base_frame', 'base_link').value
        self.map_frame = p('global_frame', 'map').value
        self.ground_z = p('ground_z', -0.131).value
        self.follow_distance = p('follow_distance', 1.5).value
        self.select_range = p('select_range', 6.0).value
        self.lost_timeout = p('lost_timeout', 2.0).value
        self.search_timeout = p('search_timeout', 15.0).value
        self.follow_hz = p('follow_hz', 6.0).value
        self.idle_hz = p('idle_hz', 1.0).value
        try:
            self.detector = PersonDetector(model_path, int(p('threads', 3).value), p('threshold', 0.45).value)
        except Exception as e:
            self.detector = None
            self.get_logger().error(f'person detector failed to load ({model_path}): {e}')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_info = None
        self.projector = None
        self.scan = None
        self.state = IDLE
        self.target = None
        self.target_seen = 0.0
        self.lost_since = 0.0
        self.last_frame = 0.0
        self.timings = []
        self.visible = 0
        self.measurement = None
        self.goal_handle = None
        self.sending = False
        self.last_send = 0.0
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_update_pub = self.create_publisher(PoseStamped, '/goal_update', 10)
        self.target_pub = self.create_publisher(PointStamped, '/person_follower/target', 10)
        self.status_pub = self.create_publisher(String, '/person_follower/status', 10)
        self.create_subscription(String, '/person_follower/command', self.on_command, 10)
        self.create_subscription(CameraInfo, '/oak/rgb/camera_info', self.on_camera_info, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/oak/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, '/oak/rgb/image_raw/compressed', self.on_image,
                                 qos_profile_sensor_data)
        self.create_timer(0.5, self.publish_status)
        self.create_timer(0.5, self.supervise)
        if self.detector:
            self.get_logger().info(f'person follower ready: {model_path} ({self.detector.net.engine}), '
                                   f'distance {self.follow_distance} m')

    def on_camera_info(self, m):
        if self.camera_info is None:
            self.camera_info = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height, m.header.frame_id)

    def on_scan(self, m):
        self.scan = m

    def on_command(self, m):
        command = m.data.strip().lower()
        if command == 'start':
            if self.detector is None:
                self.get_logger().error('start ignored: no detector')
                return
            self.cancel_goal()
            self.target = None
            self.state = SEARCHING
            self.lost_since = time.monotonic()
            self.get_logger().info('person follower: SEARCHING')
        elif command == 'stop':
            self.cancel_goal()
            self.target = None
            self.state = IDLE
            self.get_logger().info('person follower: IDLE')

    def setup_projection(self, width, height):
        fx, fy, cx, cy, info_w, _, frame = self.camera_info
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, frame, rclpy.time.Time())
        except Exception:
            return False
        s = width / float(info_w) if info_w else 1.0
        tr = t.transform.translation
        self.projector = GroundProjector((fx * s, fy * s, cx * s, cy * s), quat_to_matrix(t.transform.rotation),
                                         [tr.x, tr.y, tr.z], width, height, self.ground_z)
        return True

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return None
        tr = t.transform.translation
        return tr.x, tr.y, yaw_of(t.transform.rotation)

    def on_image(self, msg):
        now = time.monotonic()
        hz = self.idle_hz if self.state == IDLE else self.follow_hz
        if self.detector is None or self.camera_info is None or now - self.last_frame < 1.0 / hz:
            return
        self.last_frame = now
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return
        h, w = image.shape[:2]
        if self.projector is None or self.projector.width != w or self.projector.height != h:
            if not self.setup_projection(w, h):
                return
        t0 = time.monotonic()
        boxes = self.detector(image)
        self.timings = (self.timings + [1000 * (time.monotonic() - t0)])[-20:]
        self.visible = len(boxes)
        if self.state == IDLE:
            return
        pose = self.robot_pose()
        if pose is None:
            self.get_logger().warn(f'no TF {self.map_frame} <- {self.base_frame}', throttle_duration_sec=5.0)
            return
        rx, ry, ryaw = pose
        c, s = math.cos(ryaw), math.sin(ryaw)
        scan = self.scan
        candidates = []
        for box in boxes:
            pos = person_position(box, self.projector)
            if pos is None:
                continue
            if scan is not None:
                pos = refine_with_scan(pos, scan.ranges, scan.angle_min, scan.angle_increment)
            bx, by = pos[0], pos[1]
            candidates.append(dict(mx=rx + c * bx - s * by, my=ry + s * bx + c * by,
                                   dist=math.hypot(bx, by), bearing=math.atan2(by, bx), score=box[0]))
        chosen = self.select(candidates, now)
        if chosen is None:
            return
        alpha = 0.5 if self.target is not None else 1.0
        if self.target is None:
            self.target = (chosen['mx'], chosen['my'])
        else:
            self.target = (self.target[0] + alpha * (chosen['mx'] - self.target[0]),
                           self.target[1] + alpha * (chosen['my'] - self.target[1]))
        self.target_seen = now
        self.measurement = {'distance': round(chosen['dist'], 2), 'bearing': round(math.degrees(chosen['bearing']), 1)}
        point = PointStamped()
        point.header.frame_id = self.map_frame
        point.header.stamp = self.get_clock().now().to_msg()
        point.point.x, point.point.y = self.target
        self.target_pub.publish(point)
        if self.state in (SEARCHING, LOST):
            self.state = FOLLOWING
            self.get_logger().info(f'person follower: FOLLOWING ({chosen["dist"]:.1f} m, '
                                   f'{math.degrees(chosen["bearing"]):.0f} deg)')
        self.update_goal(rx, ry)

    def select(self, candidates, now):
        if not candidates:
            return None
        if self.target is None:
            near = [c for c in candidates if c['dist'] <= self.select_range]
            return min(near, key=lambda c: c['dist'] + 2.0 * abs(c['bearing'])) if near else None
        gate = 1.2 + 1.5 * min(now - self.target_seen, self.search_timeout)
        best = min(candidates, key=lambda c: math.hypot(c['mx'] - self.target[0], c['my'] - self.target[1]))
        return best if math.hypot(best['mx'] - self.target[0], best['my'] - self.target[1]) <= gate else None

    def goal_pose(self, rx, ry):
        tx, ty = self.target
        dx, dy = tx - rx, ty - ry
        d = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx)
        if d <= self.follow_distance + 0.3:
            gx, gy = rx, ry
        else:
            gx, gy = tx - self.follow_distance * dx / d, ty - self.follow_distance * dy / d
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = gx, gy
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return pose

    def update_goal(self, rx, ry):
        pose = self.goal_pose(rx, ry)
        if self.goal_handle is None:
            self.send_goal(pose)
        else:
            self.goal_update_pub.publish(pose)

    def send_goal(self, pose):
        now = time.monotonic()
        if self.sending or now - self.last_send < 1.0:
            return
        if not self.nav.server_is_ready():
            self.get_logger().warn('navigate_to_pose not ready', throttle_duration_sec=5.0)
            return
        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal.behavior_tree = self.bt_xml
        self.sending = True
        self.last_send = now
        self.nav.send_goal_async(goal).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        self.sending = False
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Nav2 rejected follow goal')
            return
        if self.state != FOLLOWING:
            handle.cancel_goal_async()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, h=handle: self.on_goal_result(f, h))

    def on_goal_result(self, future, handle):
        if handle is not self.goal_handle:
            return
        self.goal_handle = None
        status = future.result().status
        if status != GoalStatus.STATUS_CANCELED and self.state == FOLLOWING:
            self.get_logger().info(f'follow goal ended (status {status}), resending while person is visible')

    def cancel_goal(self):
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.goal_handle = None

    def supervise(self):
        now = time.monotonic()
        if self.state == FOLLOWING and now - self.target_seen > self.lost_timeout:
            self.cancel_goal()
            self.state = LOST
            self.lost_since = now
            self.get_logger().warn('person follower: LOST, robot holds position')
        elif self.state in (LOST, SEARCHING) and now - self.lost_since > self.search_timeout:
            self.cancel_goal()
            self.target = None
            self.state = IDLE
            self.get_logger().warn('person follower: nobody found, IDLE')

    def publish_status(self):
        status = {'state': self.state, 'detector': self.detector is not None,
                  'engine': self.detector.net.engine if self.detector else None,
                  'visible': self.visible, 'nav2_goal': self.goal_handle is not None,
                  'ms': round(float(np.median(self.timings)), 0) if self.timings else None,
                  'measurement': self.measurement if self.state == FOLLOWING else None}
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    rclpy.init()
    node = PersonFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.cancel_goal()
        node.destroy_node()
        rclpy.try_shutdown()
