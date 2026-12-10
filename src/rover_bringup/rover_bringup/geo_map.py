import array
import json
import math

import numpy as np
import rclpy
from geographic_msgs.msg import GeoPoint
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_localization.srv import FromLL
from std_msgs.msg import String

from rover_bringup.site_map import load_site_map


class GeoMap(Node):
    def __init__(self):
        super().__init__('geo_map')
        p = self.declare_parameter
        self.map_dir = p('map_dir', '~/ros2_ws/maps/active').value
        self.size_m = float(p('size_m', 1000.0).value)
        self.resolution = float(p('resolution', 0.5).value)
        self.off_road_cost = int(p('off_road_cost', 70).value)
        self.obstacle_cost = int(p('obstacle_cost', 90).value)
        self.reanchor_m = float(p('reanchor_m', 0.25).value)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', latched)
        self.status_pub = self.create_publisher(String, '/site_map/status', latched)
        self.fromll = self.create_client(FromLL, '/fromLL')
        self.anchor = None
        self.pending = None
        self.site = None
        try:
            self.site = load_site_map(self.map_dir)
        except Exception as e:
            self.get_logger().error(f'site map could not be loaded from {self.map_dir}: {e}')
        if self.site is not None:
            self.site_grid = self.site.cost_grid(self.resolution, self.off_road_cost, self.obstacle_cost)
            self.get_logger().info(f'site map {self.site.name}: {self.site.width}x{self.site.height} px, waiting for GPS anchor')
        else:
            self.get_logger().info('no site map, publishing empty map')
        self.publish_map(None)
        self.timer = self.create_timer(2.0, self.tick)

    def cells(self):
        return int(round(self.size_m / self.resolution))

    def publish_map(self, offset):
        n = self.cells()
        half = n * self.resolution / 2.0
        if offset is None or self.site is None:
            grid = np.zeros((n, n), np.int8)
        else:
            grid = np.full((n, n), self.off_road_cost, np.int8)
            site, west, south, res = self.site_grid
            col0 = int(round((offset[0] + west + half) / self.resolution))
            row0 = int(round((offset[1] + south + half) / self.resolution))
            h, w = site.shape
            r0, r1 = max(row0, 0), min(row0 + h, n)
            c0, c1 = max(col0, 0), min(col0 + w, n)
            if r0 < r1 and c0 < c1:
                grid[r0:r1, c0:c1] = site[r0 - row0:r1 - row0, c0 - col0:c1 - col0]
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.resolution
        msg.info.width = n
        msg.info.height = n
        msg.info.origin.position.x = -half
        msg.info.origin.position.y = -half
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', grid.tobytes())
        self.map_pub.publish(msg)
        status = {'name': self.site.name if self.site else None, 'available': self.site is not None,
                  'anchored': offset is not None and self.site is not None,
                  'offset': [round(offset[0], 2), round(offset[1], 2)] if offset else None}
        self.status_pub.publish(String(data=json.dumps(status)))

    def tick(self):
        if self.site is None or self.pending is not None or not self.fromll.service_is_ready():
            return
        req = FromLL.Request()
        req.ll_point = GeoPoint(latitude=self.site.lat0, longitude=self.site.lon0, altitude=0.0)
        self.pending = self.fromll.call_async(req)
        self.pending.add_done_callback(self.on_anchor)

    def on_anchor(self, future):
        self.pending = None
        try:
            point = future.result().map_point
        except Exception as e:
            self.get_logger().warn(f'fromLL failed: {e}')
            return
        offset = (float(point.x), float(point.y))
        if not all(math.isfinite(v) for v in offset):
            return
        if self.anchor is not None and math.hypot(offset[0] - self.anchor[0], offset[1] - self.anchor[1]) < self.reanchor_m:
            return
        self.anchor = offset
        self.publish_map(offset)
        if self.timer.timer_period_ns < int(15e9):
            self.timer.cancel()
            self.timer = self.create_timer(15.0, self.tick)
        self.get_logger().info(f'site map anchored at map ({offset[0]:.2f}, {offset[1]:.2f})')


def main(args=None):
    rclpy.init(args=args)
    node = GeoMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
