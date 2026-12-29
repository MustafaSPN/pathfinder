import asyncio
import ipaddress
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

import re

import numpy as np
import rclpy
from fastapi import FastAPI, WebSocket
from fastapi.responses import FileResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateThroughPoses
from nav2_msgs.msg import BehaviorTreeLog
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as NavPath
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from robot_localization.srv import FromLL, ToLL
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage, Image, Imu, LaserScan, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, String, UInt8
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray

import arayuz_ek
import neden_durdu

try:
    from rover_bringup.site_map import load_site_map
except Exception:
    load_site_map = None
from rover_bringup import bolgeler

FRONTEND_DIR = (Path(__file__).parent.parent / "frontend").resolve()
SITE_MAP_DIR = os.environ.get('SITE_MAP', '~/ros2_ws/maps/active')
MISSION_DIR = Path(os.path.expanduser('~/ros2_ws/missions'))
RECORDING_ROOT = os.path.expanduser('~/ros2_ws/kayitlar')
RECORDING_EXCLUDE = (r'^/oak/(left|right)/.*$'
                     r'|^/oak/rgb/image_raw$'
                     r'|^/oak/(rgb|stereo)/image_raw/(compressedDepth|theora|zstd|ffmpeg).*$'
                     r'|^/oak/stereo/image_raw/compressed$'
                     r'|^/global_costmap/costmap.*$|^/map$'
                     r'|^/reg/.*$|^/rtabmap/(cloud_|grid_|octomap|mapData|map$|elevation).*$')
RESULT_NAMES = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
FOLLOWER_ACTIVE = ("SEARCHING", "FOLLOWING", "LOST")

app = FastAPI()


class LanOnlyMiddleware:
    def __init__(self, inner):
        self.inner = inner

    @staticmethod
    def _allowed(scope) -> bool:
        client = scope.get("client")
        if not client:
            return False
        try:
            ip = ipaddress.ip_address(client[0])
        except ValueError:
            return False
        if getattr(ip, "ipv4_mapped", None):
            ip = ip.ipv4_mapped
        return ip.is_private or ip.is_loopback

    async def __call__(self, scope, receive, send):
        if scope["type"] in ("http", "websocket") and not self._allowed(scope):
            if scope["type"] == "http":
                await send({"type": "http.response.start", "status": 403,
                            "headers": [(b"content-type", b"text/plain")]})
                await send({"type": "http.response.body", "body": b"forbidden"})
            else:
                await send({"type": "websocket.close", "code": 1008})
            return
        await self.inner(scope, receive, send)


app.add_middleware(LanOnlyMiddleware)
app.mount("/static", StaticFiles(directory=str(FRONTEND_DIR)), name="static")


@app.get("/")
def root():
    return FileResponse(str(FRONTEND_DIR / "index.html"), headers={"Cache-Control": "no-cache"})


@app.get("/eski")
def eski():
    # 2026-12-21 oncesi arayuz (yedek)
    return FileResponse(str(FRONTEND_DIR / "eski.html"), headers={"Cache-Control": "no-cache"})


@app.get("/harita")
def harita():
    # eski (main dali) Leaflet gorev konsolu; ana arayuzde "Harita" sekmesinde gosterilir
    return FileResponse(str(FRONTEND_DIR / "harita.html"), headers={"Cache-Control": "no-cache"})


def quat_to_heading(x, y, z, w):
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return (90.0 - math.degrees(yaw)) % 360.0


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


async def wait_future(future, poll=0.02):
    while not future.done():
        await asyncio.sleep(poll)
    return future.result()


class ObstacleMemory:
    """Kamera engel taramasinin (/oak/scan) harita (map) cercevesinde hafizasi; web haritasinda gosterilir.

    Hucre 0.2 m (global costmap ile ayni). Bir hucre en az 'confirm' taramada engel goruldukten sonra
    gosterilir (tek seferlik gurultu cikmaz). Kamera o hucreyi bos gorurse (tarama isini hucrenin
    otesine gidiyorsa) hucre silinir; kor bolge (base_link'ten 1.3 m) costmap'teki gibi temizlenmez.
    Nav2 costmap'ine baglanmaz: yalniz gosterim. (2026-12-17)
    """

    def __init__(self, res=0.2, mark_max=5.0, clear_max=6.0, clear_min=1.3, confirm=2, max_cells=6000):
        self.res, self.mark_max, self.clear_max, self.clear_min = res, mark_max, clear_max, clear_min
        self.confirm, self.max_cells = confirm, max_cells
        self.cells: Dict[tuple, list] = {}   # (ix, iy) -> [vurus, son_gorulme]
        self.version = 0
        self._shown = 0

    def clear(self):
        self.cells.clear()
        self._shown = 0
        self.version += 1

    def update(self, scan: LaserScan, pose):
        """scan: base_link'te LaserScan, pose: (x, y, yaw) map'te."""
        r = np.asarray(scan.ranges, dtype=np.float32)
        n = r.size
        if n == 0:
            return
        ang = scan.angle_min + np.arange(n, dtype=np.float32) * scan.angle_increment
        px, py, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        now = time.time()
        changed = False

        # 1) Temizleme: hafizadaki yakin hucreler, kameranin o yonde daha uzagi bos gordugu yerdeyse sil
        if self.cells:
            keys = np.array(list(self.cells.keys()), dtype=np.float32)
            wx = (keys[:, 0] + 0.5) * self.res - px
            wy = (keys[:, 1] + 0.5) * self.res - py
            lx, ly = c * wx + s * wy, -s * wx + c * wy          # base_link'e
            d = np.hypot(lx, ly)
            near = (d > self.clear_min) & (d < self.clear_max)
            if near.any():
                bi = ((np.arctan2(ly, lx) - scan.angle_min) / scan.angle_increment).round().astype(np.int64) % n
                rr = r[bi]
                rr = np.where(np.isinf(rr), self.clear_max, rr)   # inf = goruldu, bos
                free = near & np.isfinite(rr) & (rr > d + 1.5 * self.res)
                for k in keys[free].astype(np.int64):
                    self.cells.pop((int(k[0]), int(k[1])), None)
                    changed = True

        # 2) Isaretleme
        ok = np.isfinite(r) & (r <= self.mark_max)
        if ok.any():
            lx, ly = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
            mx, my = px + c * lx - s * ly, py + s * lx + c * ly
            ij = np.unique(np.stack([np.floor(mx / self.res), np.floor(my / self.res)], 1).astype(np.int64), axis=0)
            for i, j in ij:
                cell = self.cells.get((int(i), int(j)))
                if cell is None:
                    self.cells[(int(i), int(j))] = [1, now]
                else:
                    cell[0] += 1
                    cell[1] = now
                    if cell[0] == self.confirm:
                        changed = True

        stale = [k for k, v in self.cells.items() if v[0] < self.confirm and now - v[1] > 3.0]
        for k in stale:                                          # dogrulanmamis tekil gurultu
            del self.cells[k]
        if len(self.cells) > self.max_cells:                     # en eskiler gider
            old = sorted(self.cells.items(), key=lambda kv: kv[1][1])[:len(self.cells) - self.max_cells]
            for k, _ in old:
                self.cells.pop(k, None)
            changed = True
        shown = sum(1 for v in self.cells.values() if v[0] >= self.confirm)
        if changed or shown != self._shown:
            self._shown = shown
            self.version += 1

    def confirmed(self):
        """[(x, y, son_gorulme)] map'te hucre merkezleri."""
        h = self.res * 0.5
        return [((i * self.res) + h, (j * self.res) + h, v[1])
                for (i, j), v in self.cells.items() if v[0] >= self.confirm]


class WebBridgeNode(Node):
    def __init__(self):
        super().__init__("pathfinder_web_bridge")
        p = self.declare_parameter
        self.gps_topic = p("gps_topic", "/fix").value
        self.odom_topic = p("odom_topic", "/odometry/local").value
        self.cmd_vel_topic = p("cmd_vel_topic", "/cmd_vel_stop").value
        self.heading_topic = p("heading_topic", "/gps/heading").value
        self.use_planner_mission = p("use_planner_mission", False).value
        self.fallback_route = p("fallback_route", True).value
        self.joy_accel = p("joy_accel", 0.8).value
        self.joy_decel = p("joy_decel", 1.5).value
        self.joy_ang_accel = p("joy_ang_accel", 3.0).value
        self.joy_max_linear = p("joy_max_linear", 2.0).value

        self.fromll_client = self.create_client(FromLL, '/fromLL')
        self.toll_client = self.create_client(ToLL, '/toLL')
        self.marker_pub = self.create_publisher(MarkerArray, '/waypoint_markers', 10)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.cmd_vel_joy_pub = self.create_publisher(Twist, '/cmd_vel_joy', 10)
        self.plan_pub = self.create_publisher(NavPath, '/plan', 10)
        self.follower_pub = self.create_publisher(String, '/person_follower/command', 10)
        self._nav_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self._follow_client = ActionClient(self, FollowPath, 'follow_path')
        self._plan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

        self._lat: Optional[float] = None
        self._lon: Optional[float] = None
        self._heading_deg = 0.0
        self._vx = 0.0
        self._vyaw = 0.0
        self._map_pose = None
        self._gps_status_code: Optional[int] = None
        self._gps_status_service: Optional[int] = None
        self._gps_status_label: Optional[str] = None
        self._gps_ts: Optional[float] = None
        self._trace: List[Dict[str, float]] = []
        self._trace_max = 20000
        self._trace_min_dist_sq = 0.25
        self._current_path_ll: List[Dict[str, float]] = []

        self._mission_state = "IDLE"
        self._mission_fb: Dict[str, Any] = {}
        self._mission_n = 0
        self._mission_points: List[Dict[str, float]] = []
        self._fallback_active = False
        self._current_goal_handle = None
        self._stopped = False
        # 2026-12-21: duraklat/devam + gorev hazirlanirken STOP/iptal (sira degisirse hedef gonderilmez)
        self._seq = 0
        self._pending = False
        self._paused: Optional[Dict[str, Any]] = None
        self._mission_xy: List[Dict[str, float]] = []
        self._olaylar: List[Dict[str, str]] = []
        self._olay_v = 0
        self._rec_auto_t: Optional[float] = None
        self._rec_kare = None
        self._rec_ad = ""

        self._follower: Dict[str, Any] = {}
        self._follower_ts = 0.0
        self._road: Dict[str, Any] = {}
        self._road_ts = 0.0

        self._cam: Dict[str, Any] = {}
        self._cam_count = {'rgb': 0, 'depth': 0, 'scan': 0}
        self._cam_hz = {'rgb': 0.0, 'depth': 0.0, 'scan': 0.0}
        self._cam_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                   history=HistoryPolicy.KEEP_LAST)
        self._oak_k = None
        self._stream_subs: Dict[str, Any] = {}
        self._stream_lock = threading.Lock()
        self._nabiz = time.monotonic()          # ROS dongusu yasiyor mu (0,2 s'de bir)
        self._stream_viewers: Dict[str, int] = {}
        self._oak_scan_msg = None
        self._oak_scan_ts = 0.0
        self._oak_status: Dict[str, Any] = {}
        self._obs_pts_cache = (None, [])          # (tarama mesaji, radar noktalari)
        # Haritada engel hafizasi (2026-12-17)
        self._obs_mem = ObstacleMemory()
        self._obs_ll: List[List[float]] = []      # [[lat, lon, taze(0/1)], ...]
        self._obs_v = 0
        self._obs_built = (-1, 0.0)               # (surum, zaman)
        self._obs_last_scan = None
        self._ll_affine = None                    # map xy -> lat/lon (toLL ile 3 noktadan)

        self._mux_inputs = [("STOP", "/cmd_vel_stop", 100, 1.0), ("JOYSTICK", "/cmd_vel_joy", 20, 0.5),
                            ("PERCEPTION_LOSS", "/cmd_vel_algi", 12, 0.5), ("NAV2", "/cmd_vel", 10, 0.5)]
        self._mux_ts: Dict[str, float] = {}
        self._cm_in = (0.0, 0.0)
        self._cm_out = (0.0, 0.0)
        self._health: Dict[str, Any] = {}
        self._throttle_path = '/sys/devices/platform/soc/soc:firmware/get_throttled'
        self._last_collision = None
        self._last_source = None

        self._rec_proc: Optional[subprocess.Popen] = None
        self._rec_dir: Optional[str] = None
        self._rec_t0: Optional[float] = None

        self._joy_target = (0.0, 0.0)
        self._joy_current = (0.0, 0.0)
        self._joy_last_input = 0.0
        self._joy_active = False

        self.create_subscription(NavSatFix, self.gps_topic, self._on_gps, 10)
        # Islemci (2026-12-17): hiz /odometry/global'den de okunur (ayni teker odometrisi); ayri 20 Hz
        # /odometry/local aboneligi yalniz odom_topic baska bir topic verilirse acilir.
        if self.odom_topic != '/odometry/local':
            self.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)
        self.create_subscription(Odometry, '/odometry/global', self._on_map_odom, 10)
        self.create_subscription(Imu, self.heading_topic, self._on_heading, 10)
        self._ned = neden_durdu.Izleyici()
        self._heading_ts = 0.0
        self._imu_ts = 0.0
        self.create_subscription(Imu, '/bno055/imu', lambda m: setattr(self, '_imu_ts', time.time()), 10)

        # MK-mini ESP32 (2026-12-16): durum, batarya, acil stop; isik komutlari
        self._veh: Dict[str, Any] = {}
        self._veh_ts = 0.0
        self._batt: Dict[str, Any] = {}
        self._batt_ts = 0.0
        self._veh_estop: Optional[bool] = None
        self._veh_estop_ts = 0.0
        self.create_subscription(String, '/mkmini/status', self._on_veh_status, qos_profile_sensor_data)
        self.create_subscription(BatteryState, '/mkmini/battery', self._on_battery, qos_profile_sensor_data)
        self.create_subscription(Bool, '/mkmini/estop_state', self._on_veh_estop, qos_profile_sensor_data)
        self._guc = (0.0, {})           # guc_kayit: Pi giris voltaji
        self.guc_pub = self.create_publisher(Bool, '/guc_kayit_ac', 10)
        self.create_subscription(String, '/guc_durumu', self._on_guc, 10)
        self.alan_durum: Dict[str, Any] = {}      # alan_kayit: kameranin gordugu alanin haritasi
        self.alan_pub = self.create_publisher(String, '/alan/komut', 5)
        self.create_subscription(String, '/alan/durum', self._on_alan, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._konum = (0.0, False)      # (zaman, kotu): localization_filter'in GPS sicrama korumasi
        self.create_subscription(String, '/konum_durumu', self._on_konum, 10)
        self._kopru = (0.0, False)
        self.create_subscription(String, '/kopru_durumu', self._on_kopru, 5)
        # Arac gorevde neden duruyor (2026-12-28): yalniz okur; sonuc panele ve kayit icin /neden_durdu'ya gider
        self._neden = None
        self.neden_pub = self.create_publisher(String, '/neden_durdu', 5)
        for konu, ad in (('cmd_vel_nav', 'takip'), ('cmd_vel_fren', 'fren'), ('cmd_vel_smoothed', 'yumusak'), ('cmd_vel', 'komut'),
                         ('cmd_vel_mux', 'mux'), ('cmd_vel_out', 'cikis')):
            self.create_subscription(Twist, '/' + konu, lambda m, a=ad: self._ned.ver(a, m.linear.x, time.time()), 1)
        self.create_subscription(Odometry, '/odom_esp', lambda m: self._ned.ver('hiz', m.twist.twist.linear.x, time.time()), qos_profile_sensor_data)
        self.create_subscription(BehaviorTreeLog, '/behavior_tree_log', lambda m: self._ned.ver(
            'agac', [(e.node_name, e.previous_status, e.current_status) for e in m.event_log], time.time()), 10)
        self.create_subscription(String, '/engel_durumu', lambda m: self._ned_json('engel', m), 5)
        self.create_timer(0.5, self._neden_bak)
        self._atlanan = set()           # ustu kapali oldugu icin atlanan noktalar (rover_bt KapaliNokta)
        self.create_subscription(String, '/nokta_durumu', self._on_nokta, 10)
        # Istenen isik modu (mkmini_aux ya da bu panel yayinlar). ESP durumundaki cmd.turn anlik cikistir
        # (otomatik modda duz giderken 0), istenen mod oradan okunamaz.
        self._turn_req: Optional[int] = None
        self._clear_req: Optional[bool] = None
        self.create_subscription(UInt8, '/mkmini/turn_signal', lambda m: setattr(self, '_turn_req', int(m.data)), 10)
        self.create_subscription(Bool, '/mkmini/clearance_light', lambda m: setattr(self, '_clear_req', bool(m.data)), 10)
        self.turn_pub = self.create_publisher(UInt8, '/mkmini/turn_signal', 10)
        self.clear_pub = self.create_publisher(Bool, '/mkmini/clearance_light', 10)
        self.create_subscription(NavPath, '/plan', self._on_plan, 10)
        # Islemci (2026-12-17): RGB goruntu yalniz izleyen varken alinir (set_stream), renkli Hz de yalniz o
        # zaman sayilir. Stereo camera_info (15 Hz) kullanilmiyordu, kaldirildi. rclpy'de her geri cagirma pahali.
        self.create_subscription(LaserScan, '/oak/scan', self._on_oak_scan, self._cam_qos)
        self.create_subscription(String, '/oak/scan_durum', self._on_oak_status, 10)
        self.create_subscription(String, '/person_follower/status', self._on_follower, 10)
        self.create_subscription(String, '/road_perception/status', self._on_road, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._site_status: Dict[str, Any] = {"available": False}
        self.create_subscription(String, '/site_map/status', self._on_site_status, latched)
        # Girilmez bolgeler: (surum, map cercevesinde cokgenler); geo_map haritaya isledikten sonra yayinlar
        self._bolge = (None, [])
        self.create_subscription(NavPath, '/girilmez_bolgeler', self._on_bolge, latched)
        self._gps_hacc: Optional[float] = None
        for name, topic, _, _ in self._mux_inputs:
            self.create_subscription(Twist, topic, lambda m, n=name: self._mux_ts.__setitem__(n, time.time()), 10)
        self.create_subscription(Twist, '/cmd_vel_smoothed',
                                 lambda m: setattr(self, '_cm_in', (time.time(), m.linear.x)), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, '_cm_out', (time.time(), m.linear.x)), 10)

        self.create_timer(1.0, self._health_cb)
        self.create_timer(0.2, self._nabiz_cb)
        self.create_timer(0.2, self._stream_cb)
        self.create_timer(0.5, self._obs_cb)
        # Joystick rampasi yalniz elle surus varken calisir (bosta 20 Hz bos tetikleme olmasin)
        self._joy_timer = self.create_timer(0.05, self._joy_ramp_cb)
        self._joy_timer.cancel()
        self.create_timer(0.1, self._stopped_publisher_cb)
        self.get_logger().info(f"gps {self.gps_topic}, odom {self.odom_topic}, cmd_vel {self.cmd_vel_topic}")

    def _on_gps(self, msg: NavSatFix):
        if msg.status.status < 0 or (abs(msg.latitude) < 1e-6 and abs(msg.longitude) < 1e-6):
            return
        self._lat = float(msg.latitude)
        self._lon = float(msg.longitude)
        self._gps_status_code = int(msg.status.status)
        self._gps_status_service = int(msg.status.service)
        self._gps_status_label = self._gps_label(msg)
        self._gps_ts = time.time()
        cov = msg.position_covariance
        self._gps_hacc = math.sqrt(max(float(cov[0]), float(cov[4]))) if msg.position_covariance_type and cov[0] > 0 else None
        add = True
        if self._trace:
            last = self._trace[-1]
            dlat = (self._lat - last["lat"]) * 111320.0
            dlon = (self._lon - last["lon"]) * 111320.0 * math.cos(math.radians(self._lat))
            add = dlat * dlat + dlon * dlon >= self._trace_min_dist_sq
        if add:
            self._trace.append({"lat": self._lat, "lon": self._lon})
            if len(self._trace) > self._trace_max:
                self._trace = self._trace[-self._trace_max:]

    def _on_site_status(self, msg: String):
        try:
            self._site_status = json.loads(msg.data)
        except ValueError:
            pass

    def _gps_label(self, msg: NavSatFix) -> str:
        code = self._gps_status_code
        labels = {NavSatStatus.STATUS_GBAS_FIX: "RTK FIX", NavSatStatus.STATUS_SBAS_FIX: "RTK Float",
                  NavSatStatus.STATUS_FIX: "3D FIX", NavSatStatus.STATUS_NO_FIX: "No Fix"}
        if code in labels:
            return labels[code]
        try:
            cov0 = float(msg.position_covariance[0])
        except Exception:
            cov0 = 0.0
        if cov0 > 0:
            std = math.sqrt(cov0)
            if std < 0.2:
                return "RTK FIX"
            if std < 3.0:
                return "RTK Float"
        return self._gps_status_text(code)

    @staticmethod
    def _gps_status_text(code: Optional[int]) -> str:
        if code is None:
            return "UNKNOWN"
        return {-1: "NO_FIX", 0: "FIX", 1: "SBAS_FIX", 2: "GBAS_FIX"}.get(code, f"CODE:{code}")

    def _on_heading(self, msg: Imu):
        q = msg.orientation
        self._heading_deg = quat_to_heading(q.x, q.y, q.z, q.w)
        self._heading_ts = time.time()

    def _on_odom(self, msg: Odometry):
        self._vx = float(msg.twist.twist.linear.x)
        self._vyaw = float(msg.twist.twist.angular.z)

    def _on_map_odom(self, msg: Odometry):
        if self.odom_topic == '/odometry/local':
            self._on_odom(msg)
        pos = msg.pose.pose.position
        self._map_pose = (time.time(), pos.x, pos.y, quat_to_yaw(msg.pose.pose.orientation))

    def _fresh_map_pose(self):
        if self._map_pose is None or time.time() - self._map_pose[0] > 1.0:
            return None
        return self._map_pose

    def _cam_frame(self, kind, m):
        self._cam[kind] = (m, time.time())
        if kind in self._cam_count:
            self._cam_count[kind] += 1

    def _on_oak_scan(self, msg: LaserScan):
        self._ned.ver('tarama', 1, time.time())
        self._oak_scan_msg = msg
        self._oak_scan_ts = time.time()
        self._cam_count['scan'] += 1

    def _on_oak_status(self, m: String):
        try:
            self._oak_status = json.loads(m.data)
        except ValueError:
            pass

    def _on_follower(self, m: String):
        try:
            self._follower = json.loads(m.data)
        except ValueError:
            return
        self._follower_ts = time.time()
        if self._follower.get("state") == "IDLE" and self._mission_state == "PERSON_FOLLOW":
            self._mission_state = "IDLE"

    def _on_road(self, m: String):
        try:
            self._road = json.loads(m.data)
            self._road_ts = time.time()
        except ValueError:
            pass

    def _obstacle_points(self) -> List[List[float]]:
        m = self._oak_scan_msg
        if m is None or time.time() - self._oak_scan_ts > 1.5:
            return []
        if self._obs_pts_cache[0] is m:              # ayni tarama: tekrar hesaplama (her istemci/tik)
            return self._obs_pts_cache[1]
        r = np.asarray(m.ranges, dtype=np.float32)
        a = m.angle_min + np.arange(r.size, dtype=np.float32) * m.angle_increment
        ok = np.isfinite(r)
        out = np.round(np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1), 2).tolist()
        self._obs_pts_cache = (m, out)
        return out

    def _xy_to_ll(self, xs, ys):
        A = self._ll_affine
        xs = np.asarray(xs, dtype=np.float64) - A[6]
        ys = np.asarray(ys, dtype=np.float64) - A[7]
        return A[0] + A[1] * xs + A[2] * ys, A[3] + A[4] * xs + A[5] * ys

    async def refresh_ll_affine(self):
        """map xy -> lat/lon yerel dogrusal donusum: toLL ile aracin konumu ve 100 m dogu/kuzeyi.

        Harita cercevesi buyuk (UTM benzeri) koordinatlarda olabilir: donusum aracin etrafinda alinir,
        arac 150 m uzaklasinca ya da 30 s'de bir yenilenir. GPS/datum yokken (toLL ~0,0) gecersiz.
        """
        while True:
            try:
                pose = self._fresh_map_pose()
                if pose is not None and self.toll_client.service_is_ready():
                    rx, ry = pose[1], pose[2]
                    ll = []
                    for x, y in ((rx, ry), (rx + 100.0, ry), (rx, ry + 100.0)):
                        req = ToLL.Request()
                        req.map_point.x, req.map_point.y, req.map_point.z = x, y, 0.0
                        res = await asyncio.wait_for(wait_future(self.toll_client.call_async(req), 0.02), 2.0)
                        ll.append((res.ll_point.latitude, res.ll_point.longitude))
                    (a0, b0), (a1, b1), (a2, b2) = ll
                    if abs(a0) < 1e-3 and abs(b0) < 1e-3:      # datum yok (GPS gelmedi)
                        self._ll_affine = None
                    else:
                        self._ll_affine = (a0, (a1 - a0) / 100.0, (a2 - a0) / 100.0,
                                           b0, (b1 - b0) / 100.0, (b2 - b0) / 100.0, rx, ry)
                        self._obs_built = (-1, 0.0)            # engel listesi yeni donusumle kurulsun
            except Exception as e:
                self.get_logger().warn(f"toLL donusumu alinamadi: {e}", throttle_duration_sec=30.0)
            for _ in range(30 if self._ll_affine else 3):
                await asyncio.sleep(1.0)
                pose = self._fresh_map_pose()
                if self._ll_affine and pose and math.hypot(pose[1] - self._ll_affine[6],
                                                           pose[2] - self._ll_affine[7]) > 150.0:
                    break

    def _obs_cb(self):
        """2 Hz: son taramayi harita hafizasina isle, web icin lat/lon listesini guncelle."""
        m, pose = self._oak_scan_msg, self._fresh_map_pose()
        if m is not None and m is not self._obs_last_scan and pose is not None \
                and time.time() - self._oak_scan_ts < 0.6:
            self._obs_last_scan = m
            self._obs_mem.update(m, pose[1:])
        v, now = self._obs_mem.version, time.time()
        if self._ll_affine is None:
            if self._obs_ll:
                self._obs_ll = []
                self._obs_v += 1
            return
        if v == self._obs_built[0] and now - self._obs_built[1] < 2.0:
            return
        cells = self._obs_mem.confirmed()
        if cells:
            lat, lon = self._xy_to_ll([c[0] for c in cells], [c[1] for c in cells])
            self._obs_ll = [[round(float(a), 7), round(float(b), 7), 1 if now - c[2] < 2.0 else 0]
                            for a, b, c in zip(lat, lon, cells)]
        else:
            self._obs_ll = []
        self._obs_built = (v, now)
        self._obs_v += 1

    def clear_obstacle_map(self):
        self._obs_mem.clear()
        self._obs_built = (-1, 0.0)

    def set_stream(self, kind: str, watching: bool):
        """Yalniz izleyen sayisi: abonelik ROS is parcaciginda acilip kapanir (_stream_cb). Buradan (web) silinince
        executor'un o an bekledigi abonelik yok oluyor, ROS dongusu olup panel donuyordu (2026-12-22)."""
        with self._stream_lock:
            self._stream_viewers[kind] = max(0, self._stream_viewers.get(kind, 0) + (1 if watching else -1))

    def _nabiz_cb(self):
        self._nabiz = time.monotonic()

    def _stream_cb(self):
        for kind in list(self._stream_viewers):
            self._stream_uygula(kind)

    def _stream_uygula(self, kind: str):
        sources = {'rgb': (CompressedImage, '/oak/rgb/image_raw/compressed', self._cam_qos),
                   'depth': (Image, '/oak/stereo/image_raw', self._cam_qos),
                   'road': (CompressedImage, '/road_perception/overlay', 1)}
        if kind not in sources:
            return
        n = self._stream_viewers.get(kind, 0)
        sub = self._stream_subs.get(kind)
        if n and sub is None:
            msg_type, topic, qos = sources[kind]
            self._stream_subs[kind] = self.create_subscription(msg_type, topic,
                                                               lambda m, k=kind: self._cam_frame(k, m), qos)
        elif not n and sub is not None:
            self.destroy_subscription(sub)
            self._stream_subs[kind] = None
            self._cam.pop(kind, None)

    def _on_veh_status(self, msg):
        try:
            self._veh = json.loads(msg.data)
            self._veh_ts = time.time()
        except ValueError:
            pass

    def _on_battery(self, msg):
        f = lambda x: round(float(x), 2) if math.isfinite(x) else None
        self._batt = {"v": f(msg.voltage), "a": f(msg.current), "soc": f(msg.percentage * 100.0),
                      "temp": f(msg.temperature), "status": int(msg.power_supply_status),
                      "health": int(msg.power_supply_health)}
        self._batt_ts = time.time()

    def _on_konum(self, msg):
        try:
            d = json.loads(msg.data)
            kotu = bool(d["kotu"])
        except (ValueError, KeyError, TypeError):
            return
        if kotu != self._konum[1]:
            self.olay(f"GPS konumu güvenilmez, araç bekletiliyor ({d.get('neden', '')})" if kotu else "GPS konumu düzeldi, araç serbest")
        self._konum = (time.time(), kotu)

    def _ned_json(self, ad, msg):
        try:
            self._ned.ver(ad, json.loads(msg.data), time.time())
        except ValueError:
            pass

    def _neden_bak(self):
        t = time.time()
        for ad, ts, v in (('durum', self._veh_ts, self._veh), ('estop', self._veh_estop_ts, self._veh_estop),
                          ('konum', self._konum[0], {'kotu': self._konum[1]})):
            if ts:
                self._ned.s[ad] = (ts, v)
        n = self._ned.bak(t) if self._current_goal_handle is not None else None
        if n != self._neden and n is not None:
            self.olay("Araç durdu: " + n[1])
        self._neden = n
        self.neden_pub.publish(String(data=json.dumps({"kod": n[0], "neden": n[1]} if n else {"kod": "", "neden": ""}, ensure_ascii=False)))

    def _on_kopru(self, msg):
        try:
            kopuk = bool(json.loads(msg.data)["kopuk"])
        except (ValueError, KeyError, TypeError):
            return
        if kopuk != self._kopru[1]:
            self.olay("Hız komutları araca ulaşmıyor, bağlantı yeniden kuruluyor" if kopuk else "Araç yeniden komut alıyor")
        self._kopru = (time.time(), kopuk)

    def _on_nokta(self, msg):
        """Davranis agaci: ustunde engel olan ara nokta atlandi / son nokta kapali."""
        try:
            d = json.loads(msg.data)
            x, y, son = float(d["x"]), float(d["y"]), bool(d["son"])
        except (ValueError, KeyError, TypeError):
            return
        pts = self._mission_xy or []
        if self._current_goal_handle is None or not pts:
            return
        if son:
            self.olay("Son noktanın üstünde engel var, araç ulaşabildiği yerde durdu")
            self.cancel_mission()
            return
        i = min(range(len(pts)), key=lambda k: math.hypot(pts[k]['x'] - x, pts[k]['y'] - y))
        self._atlanan.add((pts[i]['x'], pts[i]['y']))
        self.olay(f"{self._mission_n - len(pts) + i + 1}. noktanın üstünde engel var, atlandı")

    def _konum_kotu(self) -> bool:
        return self._konum[1] and time.time() - self._konum[0] < 5.0

    def guc_kaydi(self, ac: bool):
        """Voltaj kaydini acar/kapatir, dugumun durumu bildirmesini bekler."""
        son = time.time() + 5.0
        while time.time() < son:
            t, d = self._guc
            if time.time() - t < 3.0 and bool(d.get("kayit")) == ac:
                return
            self.guc_pub.publish(Bool(data=ac))
            time.sleep(0.6)
        raise RuntimeError("Voltaj ölçümü yanıt vermiyor. Tüm sistemi yeniden başlatın.")

    def _on_guc(self, msg):
        try:
            self._guc = (time.time(), json.loads(msg.data))
        except ValueError:
            pass

    def _on_veh_estop(self, msg):
        self._veh_estop = bool(msg.data)
        self._veh_estop_ts = time.time()

    def set_lights(self, turn: Optional[int] = None, clearance: Optional[bool] = None):
        if turn is not None:
            self.turn_pub.publish(UInt8(data=int(turn)))
        if clearance is not None:
            self.clear_pub.publish(Bool(data=bool(clearance)))

    def vehicle(self) -> Dict[str, Any]:
        now = time.time()
        v = self._veh if now - self._veh_ts < 2.0 else {}
        out: Dict[str, Any] = {"online": bool(v) and v.get("veh") == 1}
        if v:
            cmd, stop, fault, lamp = v.get("cmd", {}), v.get("stop", {}), v.get("fault", {}), v.get("lamp", {})
            out.update({
                "esp": True,
                "mode": v.get("mode"), "gear": v.get("gear"), "v": v.get("v"), "steer": v.get("steer"),
                "odo_m": v.get("odo_m"), "timeout": bool(cmd.get("timeout")),
                "hw_estop": bool(stop.get("hw_estop")), "sw_estop": bool(stop.get("sw_estop")),
                "bumper": bool(stop.get("bumper_f") or stop.get("bumper_r")),
                "fault_level": fault.get("level"), "rc_off": bool(fault.get("rc_off")),
                "rc_lost": bool(fault.get("rc_lost")),
                "turn_out": cmd.get("turn") if cmd.get("lights") else 255, "clear_out": bool(cmd.get("clear")),
                "lamp_turn": lamp.get("turn"), "lamp_clear": bool(lamp.get("clear")),
                "can": (v.get("can") or {}).get("st"),
            })
            if not self._batt or now - self._batt_ts > 3.0:
                b = v.get("bat", {})
                self._batt = {"v": b.get("v"), "a": b.get("a"), "soc": b.get("soc"), "temp": b.get("tmax")}
        else:
            out["esp"] = False
        out["turn_req"] = self._turn_req
        out["clear_req"] = self._clear_req
        out["battery"] = self._batt if now - self._batt_ts < 5.0 or v else {}
        if now - self._veh_estop_ts < 2.0:
            out["estop"] = self._veh_estop
        return out

    def _active_source(self) -> str:
        now = time.time()
        for name, _, _, timeout in sorted(self._mux_inputs, key=lambda x: -x[2]):
            ts = self._mux_ts.get(name)
            if ts and now - ts < timeout:
                return name
        return "NONE"

    def _collision_state(self) -> str:
        now = time.time()
        ti, vi = self._cm_in
        to, vo = self._cm_out
        if now - ti > 0.5:
            return "STANDBY"
        if abs(vi) < 0.02:
            return "NORMAL"
        if now - to > 0.5 or abs(vo) < 0.02:
            return "STOP"
        return "SLOW" if abs(vo) < 0.9 * abs(vi) else "NORMAL"

    def _health_cb(self):
        h: Dict[str, Any] = {"t": round(time.time(), 2)}
        for k in self._cam_count:
            self._cam_hz[k] = float(self._cam_count[k])
            self._cam_count[k] = 0
        h["camera_hz"] = dict(self._cam_hz)
        try:
            h["temp_c"] = round(int(open('/sys/class/thermal/thermal_zone0/temp').read()) / 1000.0, 1)
        except Exception:
            h["temp_c"] = None
        try:
            v = int(open(self._throttle_path).read().strip(), 16)
            h["throttled"] = hex(v)
            h["undervoltage_now"] = bool(v & 0x1)
            h["undervoltage_seen"] = bool(v & 0x10000)
        except Exception:
            h["throttled"] = None
        h["neden_durdu"] = self._neden[1] if self._neden else None
        h["kopru_kopuk"] = self._kopru[1] and time.time() - self._kopru[0] < 4.0
        h["guc"] = self._guc[1] if time.time() - self._guc[0] < 4.0 else None
        try:
            h["load"] = round(os.getloadavg()[0], 2)
        except Exception:
            h["load"] = None
        try:
            h["disk_free_gb"] = round(shutil.disk_usage(os.path.expanduser('~/ros2_ws')).free / 1e9, 1)
        except Exception:
            h["disk_free_gb"] = None
        try:
            mem = {k: int(v.split()[0]) for k, v in (s.split(':') for s in open('/proc/meminfo').read().splitlines()[:5])}
            h["mem_pct"] = round(100 * (1 - mem["MemAvailable"] / mem["MemTotal"]))
            h["uptime_s"] = int(float(open('/proc/uptime').read().split()[0]))
        except Exception:
            h["mem_pct"] = h["uptime_s"] = None
        # gorevle birlikte acilan kayit, gorev bittikten 5 s sonra kapanir
        if self._rec_auto_t is not None and self._rec_dir:
            if self.gorev_var():
                self._rec_auto_t = time.time()
            elif time.time() - self._rec_auto_t > 5.0:
                self._rec_auto_t = None
                threading.Thread(target=self.stop_recording, daemon=True).start()
        h["source"] = self._active_source()
        h["collision"] = self._collision_state()
        h["perception"] = dict(self._oak_status)
        h["gps"] = self._gps_status_label or self._gps_status_text(self._gps_status_code)
        h["mission"] = self._mission_state
        self._health = h
        if h["collision"] != self._last_collision:
            self._event("collision", h["collision"])
            self._last_collision = h["collision"]
        if h["source"] != self._last_source:
            self._event("driver", h["source"])
            self._last_source = h["source"]
        if self._rec_dir:
            try:
                with open(os.path.join(self._rec_dir, 'health.jsonl'), 'a') as f:
                    f.write(json.dumps({**h, "lat": self._lat, "lon": self._lon, "vx": self._vx}) + "\n")
            except OSError:
                pass
            if self._rec_proc is not None and self._rec_proc.poll() is not None:
                self.get_logger().error("ros2 bag record exited unexpectedly")
                self._event("recording", "BAG_EXITED")
                self._rec_proc = None

    def olay(self, metin: str):
        self._olaylar = [{"t": datetime.now().strftime("%H:%M:%S"), "m": metin}] + self._olaylar[:59]
        self._olay_v += 1

    def reddedildi(self, neden):
        """Gonderilmeyen gorevin nedeni olay listesinde ve gunlukte kalir (ekrandaki uyari kayboluyor)."""
        self.olay(f"Görev gönderilmedi: {neden}")
        self.get_logger().warn(f"gorev gonderilmedi: {neden}")

    def _on_alan(self, m):
        try:
            self.alan_durum = {**json.loads(m.data), 't': time.time()}
        except ValueError:
            pass

    def gorev_var(self) -> bool:
        return self._current_goal_handle is not None or self._pending or self._paused is not None

    def arac_hizi(self) -> float:
        v = self._veh.get("v") if time.time() - self._veh_ts < 2.0 else None
        return float(v if v is not None else self._vx)

    def _olay_cevir(self, kind, value):
        if kind == "mission" and isinstance(value, dict):
            if "started" in value:
                return f"Görev başladı, {value['started']} nokta"
            if "relative_goal" in value:
                return "Belirli mesafe sürüşü başladı"
            if "fallback_route" in value:
                return "Yol kapalı, çevresinden rota aranıyor"
            if "result" in value:
                return {"SUCCEEDED": "Görev tamamlandı", "CANCELED": "Görev iptal edildi",
                        "ABORTED": "Görev başarısız oldu"}.get(value["result"])
        if kind == "stop":
            return "STOP verildi" if value == "PRESSED" else "STOP kaldırıldı"
        if kind == "collision" and value == "STOP":
            return "Engel koruması aracı durdurdu"
        if kind == "driver" and value == "PERCEPTION_LOSS":
            return "Kamera verisi kesildi, araç durduruldu"
        if kind == "recording":
            return {"STARTED": "Kayıt başladı", "STOPPED": "Kayıt tamamlandı", "BAG_EXITED": "Kayıt beklenmedik şekilde durdu"}.get(value)
        return None

    def _event(self, kind: str, value: Any):
        metin = self._olay_cevir(kind, value)
        if metin:
            self.olay(metin)
        if not self._rec_dir:
            return
        try:
            with open(os.path.join(self._rec_dir, 'events.jsonl'), 'a') as f:
                f.write(json.dumps({"t": round(time.time(), 2), "type": kind, "value": value},
                                   ensure_ascii=False) + "\n")
        except OSError:
            pass

    def start_recording(self, topics=None, name="", note="") -> Dict[str, Any]:
        if self._rec_proc is not None:
            return {"ok": False, "error": "kayıt zaten açık"}
        if topics is not None:
            topics = [t for t in topics if t in arayuz_ek.ADLAR]
            if not topics:
                return {"ok": False, "error": "kaydedilecek veri seçilmedi"}
        if shutil.disk_usage(RECORDING_ROOT).free < 3e9:
            return {"ok": False, "error": "Pi'de yer kalmadı"}
        d = os.path.join(RECORDING_ROOT, datetime.now().strftime('%Y%m%d_%H%M%S'))
        os.makedirs(d, exist_ok=True)
        log = open(os.path.join(d, 'bag_record.log'), 'w')
        self._rec_proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', os.path.join(d, 'bag')]
            + (['-a', '-x', RECORDING_EXCLUDE] if topics is None else list(topics)),
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        # /kayit/rgb ve /kayit/derinlik'i (saniyede 1 kare) bu betik uretir
        betik = os.path.join(RECORDING_ROOT, 'bag', 'kare_kayit.py')
        if topics and any(t.startswith('/kayit/') for t in topics) and os.path.isfile(betik) \
                and self.count_publishers('/kayit/rgb') == 0:
            self._rec_kare = subprocess.Popen(['python3', betik], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self._rec_ad = name or datetime.now().strftime('%d.%m.%Y %H:%M')
        arayuz_ek._bilgi_yaz(Path(d), name=self._rec_ad, note=note)
        self._rec_auto_t = None
        self._rec_dir = d
        self._rec_t0 = time.time()
        self._event("recording", "STARTED")
        self.get_logger().info(f"recording started: {d}")
        return {"ok": True, "dir": d}

    def stop_recording(self) -> Dict[str, Any]:
        if self._rec_proc is None and not self._rec_dir:
            return {"ok": False, "error": "kayıt kapalı"}
        self._event("recording", "STOPPED")
        if self._rec_proc is not None:
            try:
                os.killpg(self._rec_proc.pid, signal.SIGINT)
                self._rec_proc.wait(timeout=10)
            except Exception:
                try:
                    os.killpg(self._rec_proc.pid, signal.SIGKILL)
                except Exception:
                    pass
        if self._rec_kare is not None:
            try:
                os.killpg(self._rec_kare.pid, signal.SIGINT)
                self._rec_kare.wait(timeout=5)
            except Exception:
                try:
                    os.killpg(self._rec_kare.pid, signal.SIGKILL)
                except Exception:
                    pass
            self._rec_kare = None
        self._rec_auto_t = None
        d = self._rec_dir
        self._rec_proc = None
        self._rec_dir = None
        self._rec_t0 = None
        self.get_logger().info(f"recording stopped: {d}")
        return {"ok": True, "dir": d}

    def recording_status(self) -> Dict[str, Any]:
        if not self._rec_dir:
            return {"active": False}
        size = 0
        for root_dir, _, files in os.walk(self._rec_dir):
            for fn in files:
                try:
                    size += os.path.getsize(os.path.join(root_dir, fn))
                except OSError:
                    pass
        return {"active": True, "name": self._rec_ad or os.path.basename(self._rec_dir),
                "duration_s": int(time.time() - self._rec_t0), "size_mb": round(size / 1e6, 1),
                "bag_running": self._rec_proc is not None}

    def _on_plan(self, msg: NavPath):
        loop = getattr(self, "_loop", None)
        if loop is not None and loop.is_running():
            asyncio.run_coroutine_threadsafe(self._process_plan(msg), loop)

    async def _process_plan(self, msg: NavPath):
        if not self.toll_client.service_is_ready():
            return
        points = msg.poses
        if not points:
            self._current_path_ll = []
            return
        if self._ll_affine is not None:          # yerel donusum: servis cagrisi yok (2026-12-17)
            sampled = points[::5] + [points[-1]]
            lat, lon = self._xy_to_ll([p.pose.position.x for p in sampled], [p.pose.position.y for p in sampled])
            self._current_path_ll = [{"lat": float(a), "lon": float(b)} for a, b in zip(lat, lon)]
            return
        sampled = points[::15]
        if points[-1] not in sampled:
            sampled.append(points[-1])
        path_ll = []
        for pose in sampled:
            req = ToLL.Request()
            req.map_point.x = pose.pose.position.x
            req.map_point.y = pose.pose.position.y
            req.map_point.z = 0.0
            try:
                res = await wait_future(self.toll_client.call_async(req), 0.005)
                path_ll.append({"lat": res.ll_point.latitude, "lon": res.ll_point.longitude})
            except Exception as e:
                self.get_logger().warn(f"toLL failed: {e}")
        self._current_path_ll = path_ll

    def clear_trace(self):
        self._trace = []

    def telemetry(self) -> Dict[str, Any]:
        gps_label = self._gps_status_label or self._gps_status_text(self._gps_status_code)
        gps_age = time.time() - self._gps_ts if self._gps_ts is not None else None
        if gps_age is not None and gps_age > 1.0:
            gps_label = "No GPS"
        now = time.time()
        return {
            "lat": self._lat if self._lat is not None else 0.0,
            "lon": self._lon if self._lon is not None else 0.0,
            "yaw_deg": self._display_heading(),
            "vx": self._vx,
            "vyaw": self._vyaw,
            "gps_status": {"code": self._gps_status_code, "service": self._gps_status_service, "str": gps_label,
                           "age_s": round(gps_age, 3) if gps_age is not None else None,
                           "hacc_m": round(self._gps_hacc, 2) if self._gps_hacc is not None else None},
            "site_map": self._site_status,
            "mission_state": self._mission_state,
            "stopped": self._stopped,
            "mission_active": self.gorev_var(),
            "trace_count": len(self._trace),
            "path": self._current_path_ll,
            "health": self._health,
            "obstacles": self._obstacle_points(),
            "recording": self.recording_status(),
            "mission": {"n": self._mission_n, "mode": "PLANNER" if self.use_planner_mission else "STRAIGHT",
                        "fallback": self._fallback_active, "paused": self._paused is not None,
                        "planning": self._pending, **self._mission_fb},
            "follower": self._follower if now - self._follower_ts < 2.0 else {"state": "OFFLINE"},
            "road": self._road if now - self._road_ts < 3.0 else {"ready": False},
            "readiness": self._readiness(),
            "vehicle": self.vehicle(),
        }

    def _vehicle_ready(self) -> bool:
        v = self.vehicle()
        return bool(v.get("online") and v.get("mode") == 0 and not v.get("estop"))

    def _display_heading(self) -> float:
        if time.time() - self._heading_ts < 1.5:
            return self._heading_deg
        pose = self._fresh_map_pose()
        if pose is not None:
            return (90.0 - math.degrees(pose[3])) % 360.0
        return self._heading_deg

    def _readiness(self) -> Dict[str, bool]:
        return {"localization": self._fresh_map_pose() is not None,
                "planner": self._nav_client.server_is_ready(),
                "controller": self._follow_client.server_is_ready(),
                "gps_convert": self.fromll_client.service_is_ready(),
                "obstacle_scan": time.time() - self._oak_scan_ts < 1.5,
                "imu": time.time() - self._imu_ts < 1.5,
                "vehicle": self._vehicle_ready(),
                "gps_heading": time.time() - self._heading_ts < 1.5}

    def _cancel_current_goal(self):
        gh = self._current_goal_handle
        if gh is None:
            return False
        try:
            gh.cancel_goal_async()
        except Exception as e:
            self.get_logger().error(f"goal cancel failed: {e}")
        self._current_goal_handle = None
        return True

    def person_follow(self, command: str):
        if command == "start":
            if self._stopped:
                raise RuntimeError("STOP aktif: önce STOP'u kaldırın")
            if time.time() - self._follower_ts > 2.0:
                raise RuntimeError("kişi takip düğümü çalışmıyor (OAK=1 ve PERSON_FOLLOWER=1 olmalı)")
            if self._cancel_current_goal():
                self._mission_fb["result"] = "CANCELED_FOR_FOLLOW"
            self._mission_state = "PERSON_FOLLOW"
        elif self._mission_state == "PERSON_FOLLOW":
            self._mission_state = "IDLE"
        self.follower_pub.publish(String(data=command))
        self._event("follow", command)

    def emergency_stop(self):
        msg = Twist()
        for _ in range(5):
            self.cmd_pub.publish(msg)
        self._stopped = True
        self._seq += 1
        self._pending = False
        self._paused = None
        self.follower_pub.publish(String(data="stop"))
        if self._cancel_current_goal():
            self._mission_fb["result"] = "CANCELED_BY_STOP"
        self._mission_state = "STOPPED"
        self._event("stop", "PRESSED")
        self.get_logger().warn("emergency stop engaged")

    def resume_stop(self):
        if self._stopped:
            self._stopped = False
            self._mission_state = "IDLE"
            self._event("stop", "RESUMED")
            self.get_logger().info("emergency stop released")

    def _stopped_publisher_cb(self):
        if self._stopped:
            self.cmd_pub.publish(Twist())

    def _prepare_new_mission(self, n: int, remaining_m=None):
        if self._stopped:
            raise RuntimeError("STOP aktif: önce STOP'u kaldırın")
        self._seq += 1
        self._paused = None
        self._pending = True
        self._cancel_current_goal()
        self._current_path_ll = []
        self._mission_n = n
        self._mission_fb = {"remaining_points": n, "remaining_m": remaining_m, "result": None}
        self.follower_pub.publish(String(data="stop"))
        self._mission_points = []
        self._atlanan = set()
        self._fallback_active = False

    def publish_markers(self, poses):
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for i, pose in enumerate(poses):
            sphere = Marker()
            sphere.header.frame_id = "map"
            sphere.header.stamp = self.get_clock().now().to_msg()
            sphere.ns = "mission_waypoints"
            sphere.id = i
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = pose.pose.position.x
            sphere.pose.position.y = pose.pose.position.y
            sphere.pose.position.z = 0.2
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.5
            sphere.color.a, sphere.color.r, sphere.color.g, sphere.color.b = 1.0, 0.0, 1.0, 1.0
            markers.markers.append(sphere)
            label = Marker()
            label.header.frame_id = "map"
            label.ns = "mission_text"
            label.id = 1000 + i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = pose.pose.position.x
            label.pose.position.y = pose.pose.position.y
            label.pose.position.z = 0.8
            label.scale.z = 0.4
            label.color.a = label.color.r = label.color.g = label.color.b = 1.0
            label.text = str(i)
            markers.markers.append(label)
        self.marker_pub.publish(markers)

    async def to_map(self, lat, lon):
        if not self.fromll_client.service_is_ready():
            self.get_logger().error("/fromLL not available (navsat_transform running?)")
            return None, None
        req = FromLL.Request()
        req.ll_point = GeoPoint(latitude=float(lat), longitude=float(lon), altitude=0.0)
        try:
            res = await wait_future(self.fromll_client.call_async(req))
            return res.map_point.x, res.map_point.y
        except Exception as e:
            self.get_logger().error(f"fromLL failed: {e}")
            return None, None

    def _make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _build_wp_poses(self, points):
        poses = []
        for i, pt in enumerate(points):
            yaw = 0.0
            if i < len(points) - 1:
                yaw = math.atan2(points[i + 1]['y'] - pt['y'], points[i + 1]['x'] - pt['x'])
            elif i > 0:
                yaw = math.atan2(pt['y'] - points[i - 1]['y'], pt['x'] - points[i - 1]['x'])
            poses.append(self._make_pose(pt['x'], pt['y'], yaw))
        return poses

    def _build_straight_path(self, points, step=0.3):
        path = NavPath()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for a, b in zip(points, points[1:]):
            dx, dy = b['x'] - a['x'], b['y'] - a['y']
            length = math.hypot(dx, dy)
            if length < 1e-6:
                continue
            yaw = math.atan2(dy, dx)
            n = max(1, int(length / step))
            for k in range(n):
                f = k / n
                path.poses.append(self._make_pose(a['x'] + f * dx, a['y'] + f * dy, yaw))
        last = points[-1]
        prev = points[-2] if len(points) > 1 else last
        path.poses.append(self._make_pose(last['x'], last['y'],
                                          math.atan2(last['y'] - prev['y'], last['x'] - prev['x'])))
        return path

    # --- Varis yonu serbest (MK-mini, 2026-12-17) ---
    # Humble'daki Smac Hybrid hedef yonune gore plan cikarir; yonsuz hedef secenegi (goal_heading_mode)
    # yalniz yeni Nav2 surumlerinde var. Varista yon zaten kontrol edilmiyor (yaw_goal_tolerance 3.14).
    # Burada her nokta icin dogal yon (gidis dogrultusu) + 7 yon daha denenir; bu ayak + bir sonraki
    # ayak toplam maliyeti en dusuk olan secilir (geri gitme/dolambac cezali). Arac hareket etmez,
    # yalniz plan hesaplanir (gorev gonderilirken birkac saniye).
    REVERSE_WEIGHT = 4.0   # nav2_params GridBased.reverse_penalty ile ayni

    YON_ARAMA_S = 8.0      # gorev oncesi varis yonu aramasinin toplam suresi (2026-12-21: uzun ayaklarda 26-42 s suruyordu)

    async def _plan_cost(self, start, goal, bitis):
        """bitis: time.monotonic() siniri; sure dolarsa maliyet sonsuz sayilir."""
        kalan = bitis - time.monotonic()
        if kalan <= 0.0:
            return float('inf'), True
        gh = None
        g = ComputePathToPose.Goal()
        g.planner_id = 'GridBased'
        g.goal = goal
        g.use_start = start is not None
        if start is not None:
            g.start = start
        try:
            gh = await asyncio.wait_for(wait_future(self._plan_client.send_goal_async(g)), min(3.0, kalan))
            if not gh.accepted:
                return float('inf'), True
            res = await asyncio.wait_for(wait_future(gh.get_result_async()), max(0.05, min(5.0, bitis - time.monotonic())))
        except asyncio.TimeoutError:
            if gh is not None:
                gh.cancel_goal_async()
            return float('inf'), True
        P = [(p.pose.position.x, p.pose.position.y, quat_to_yaw(p.pose.orientation)) for p in res.result.path.poses]
        if len(P) < 2:
            return float('inf'), True
        length = rev = 0.0
        cusps, last = 0, None
        for a, b in zip(P, P[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            d = math.hypot(dx, dy)
            if d < 1e-6:
                continue
            back = dx * math.cos(a[2]) + dy * math.sin(a[2]) < 0.0
            length += d
            if back:
                rev += d
            if last is not None and back != last:
                cusps += 1
            last = back
        return length + (self.REVERSE_WEIGHT - 1.0) * rev + 3.0 * cusps, (rev > 0.05 or cusps > 0)

    async def _free_heading_poses(self, poses):
        """poses: dogal yonlu hedefler. Ilk ayak aracin su anki konumundan planlanir."""
        if not poses or not self._plan_client.wait_for_server(timeout_sec=1.0):
            return poses
        out, prev, bas = [], None, time.monotonic()
        son = bas + self.YON_ARAMA_S
        for i, nat in enumerate(poses):
            simdi = time.monotonic()        # kalan sure kalan noktalara esit bolunur; artan sonrakine kalir
            bitis = simdi + max(0.0, son - simdi) / (len(poses) - i)
            x, y = nat.pose.position.x, nat.pose.position.y
            nat_yaw = quat_to_yaw(nat.pose.orientation)
            nxt = poses[i + 1] if i + 1 < len(poses) else None
            cost, _ = await self._plan_cost(prev, nat, bitis)
            best_pose = nat
            if True:   # 2026-12-17: dolambac da (geri gitmesiz) olabildigi icin her zaman ara
                best = cost + (await self._plan_cost(nat, nxt, bitis))[0] if nxt is not None else cost
                for k in (4, 2, 6, 1, 7, 3, 5):      # once en farkli yonler: sure yarida dolabilir
                    if time.monotonic() >= bitis:
                        break
                    cand = self._make_pose(x, y, nat_yaw + k * math.pi / 4.0)
                    c = (await self._plan_cost(prev, cand, bitis))[0]
                    if nxt is not None and c < float('inf'):
                        c += (await self._plan_cost(cand, nxt, bitis))[0]
                    if c < best:
                        best, best_pose = c, cand
                if best_pose is not nat:
                    self.get_logger().info(
                        f"nokta {i + 1}: varis yonu {math.degrees(nat_yaw):.0f} -> "
                        f"{math.degrees(quat_to_yaw(best_pose.pose.orientation)):.0f} deg (daha az manevra)")
            out.append(best_pose)
            prev = best_pose
        self.get_logger().info(f"varis yonu aramasi: {time.monotonic() - bas:.1f} s, {len(poses)} nokta")
        return out

    def _on_bolge(self, m):
        c = {}
        for p in m.poses:
            c.setdefault(int(p.pose.position.z), []).append((p.pose.position.x, p.pose.position.y))
        self._bolge = (str(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec), [c[k] for k in sorted(c)])

    def _bolge_denetle(self, points, duz):
        """Girilmez bolgeye giden gorev gonderilmez. Duz cizgi planlayiciyi atladigi icin butun yol denetlenir."""
        if self._konum_kotu():
            raise RuntimeError("GPS konumu güvenilmez, araç nerede olduğunu bilmiyor. Kumandayla açık alana çıkarın, GPS hatasının 1 metrenin altına inmesini bekleyin.")
        surum, cok = self._bolge
        if surum != bolgeler.surum() and not (surum is None and bolgeler.surum() == '0'):
            raise RuntimeError("Girilmez bölgeler rota haritasına henüz işlenmedi. GPS konumu varken birkaç saniye sonra yeniden deneyin.")
        if not cok:
            return
        pose = self._fresh_map_pose()
        if pose is None:
            raise RuntimeError("Konum yok, girilmez bölgeler denetlenemiyor")
        if min(bolgeler.govde_uzakligi(pose[1], pose[2], pose[3], c) for c in cok) < bolgeler.PAY + 0.2:
            raise RuntimeError("Araç girilmez bölgenin içinde ya da çok yakınında. Önce kumandayla uzaklaştırın.")
        en_az = bolgeler.PAY + 0.5          # govde yarisi 0.32 + plan payi 0.18
        if duz:
            if any(bolgeler.uzaklik(a, b, c) < en_az for a, b in zip(points, points[1:]) for c in cok):
                raise RuntimeError("Düz çizgi girilmez bölgeden geçiyor ya da çok yakınından geçiyor. Akıllı rota seçeneğini kullanın.")
            return
        for i, p in enumerate(points, 1):
            if any(bolgeler.uzaklik(p, p, c) < en_az for c in cok):
                raise RuntimeError(f"{i}. nokta girilmez bölgenin içinde ya da çok yakınında. Noktayı taşıyın.")

    def _send_planner_goal(self, poses):
        self._bolge_denetle([(p.pose.position.x, p.pose.position.y) for p in poses], False)
        if not self._nav_client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError("Nav2 (/navigate_through_poses) hazır değil")
        goal = NavigateThroughPoses.Goal()
        goal.poses = poses
        return self._nav_client.send_goal_async(goal, feedback_callback=self._on_nav_fb)

    def _send_straight_goal(self, points):
        self._bolge_denetle([(p['x'], p['y']) for p in points], True)
        if not self._follow_client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError("controller (/follow_path) hazır değil")
        self._mission_points = points
        path = self._build_straight_path(points)
        self.plan_pub.publish(path)
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'goal_checker'
        return self._follow_client.send_goal_async(goal, feedback_callback=self._on_follow_fb)

    def _hala_gecerli(self, seq):
        """Hazirlik sirasinda STOP/iptal/yeni gorev geldiyse hedef gonderilmez (2026-12-21)."""
        if seq != self._seq or self._stopped:
            raise RuntimeError("Görev başlamadan durduruldu")

    def _hazirlik_bitti(self, seq, hata=False):
        if seq == self._seq:
            self._pending = False
            if hata and self._current_goal_handle is None and self._mission_state != "MISSION_REJECTED":
                self._mission_state = "MISSION_ABORTED"

    async def _await_acceptance(self, future, seq):
        gh = await wait_future(future)
        if gh.accepted and (seq != self._seq or self._stopped):
            gh.cancel_goal_async()
            raise RuntimeError("Görev başlamadan durduruldu")
        if not gh.accepted:
            self._mission_state = "MISSION_REJECTED"
            raise RuntimeError("Nav2 görevi reddetti")
        self._current_goal_handle = gh
        self._mission_state = "MISSION_STARTED"
        gh.get_result_async().add_done_callback(lambda f, h=gh: self._on_mission_result(f, h))

    async def relative_goal(self, forward: float, left: float, mode: str):
        seq = self._seq + 1                 # _prepare_new_mission bir artirir
        try:
            await self._relative_goal(forward, left, mode)
        except BaseException:
            self._hazirlik_bitti(seq, True)
            raise
        self._hazirlik_bitti(seq)

    async def _relative_goal(self, forward: float, left: float, mode: str):
        pose = self._fresh_map_pose()
        if pose is None:
            raise RuntimeError("map konumu yok (/odometry/global gelmiyor)")
        _, x, y, yaw = pose
        tx = x + forward * math.cos(yaw) - left * math.sin(yaw)
        ty = y + forward * math.sin(yaw) + left * math.cos(yaw)
        self._prepare_new_mission(1, round(math.hypot(forward, left), 1))
        seq = self._seq
        self._mission_xy = [{'x': tx, 'y': ty}]
        self.use_planner_mission = mode == "PLANNER"
        self._event("mission", {"relative_goal": [forward, left], "mode": mode})
        self.get_logger().info(f"relative goal {forward} m forward, {left} m left -> ({tx:.2f}, {ty:.2f}), {mode}")
        if self.use_planner_mission:
            poses = await self._free_heading_poses([self._make_pose(tx, ty, math.atan2(ty - y, tx - x))])
            self._hala_gecerli(seq)
            future = self._send_planner_goal(poses)
        else:
            future = self._send_straight_goal([{'x': x, 'y': y}, {'x': tx, 'y': ty}])
        await self._await_acceptance(future, seq)

    def pause_mission(self):
        """Hedef iptal edilir (Nav2 durdurur), kalan noktalar saklanir; resume_mission onlarla yeniden planlar."""
        if self._pending:
            raise RuntimeError("Rota hazırlanıyor, birkaç saniye sonra deneyin")
        gh = self._current_goal_handle
        if gh is None or not self._mission_xy:
            raise RuntimeError("Duraklatılacak görev yok")
        pts = self._mission_xy
        duz = not self.use_planner_mission or self._fallback_active
        if not duz:
            kalan = int(self._mission_fb.get("remaining_points") or 1)
            pts = [q for q in pts if (q['x'], q['y']) not in self._atlanan] or pts
            pts = pts[-max(1, min(kalan, len(pts))):]
        elif len(pts) > 1 and self._fresh_map_pose() is not None:
            # duz cizgi: araca en yakin ayagin ucundan devam
            _, x, y, _ = self._fresh_map_pose()
            en_i, en_d = 0, float('inf')
            for i in range(len(pts) - 1):
                ax, ay, bx, by = pts[i]['x'], pts[i]['y'], pts[i + 1]['x'], pts[i + 1]['y']
                l2 = (bx - ax) ** 2 + (by - ay) ** 2
                f = 0.0 if l2 < 1e-9 else max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / l2))
                u = math.hypot(ax + f * (bx - ax) - x, ay + f * (by - ay) - y)
                if u < en_d:
                    en_i, en_d = (i if f <= 0.0 else i + 1), u
            pts = pts[en_i:]
        self._paused = {"xy": pts, "mode": "STRAIGHT" if duz else "PLANNER", "n": self._mission_n}
        self._mission_fb["remaining_points"] = len(pts)
        self._seq += 1
        self._fallback_active = False
        self._current_goal_handle = None
        gh.cancel_goal_async()
        self._current_path_ll = []
        self._mission_state = "PAUSED"
        self.olay("Görev duraklatıldı")

    async def resume_mission(self):
        p = self._paused
        if p is None:
            raise RuntimeError("Duraklatılmış görev yok")
        self._prepare_new_mission(len(p["xy"]))
        seq = self._seq
        self._mission_n = p["n"]
        self._mission_xy = p["xy"]
        self.use_planner_mission = p["mode"] == "PLANNER"
        try:
            pose = self._fresh_map_pose()
            if pose is None:
                raise RuntimeError("Konum yok, görev devam edemez")
            if self.use_planner_mission:
                poses = await self._free_heading_poses(self._build_wp_poses(p["xy"]))
                self._hala_gecerli(seq)
                future = self._send_planner_goal(poses)
            else:
                future = self._send_straight_goal([{'x': pose[1], 'y': pose[2]}] + p["xy"])
            await self._await_acceptance(future, seq)
            self.olay("Görev devam ediyor")
        except BaseException:
            if seq == self._seq and not self._stopped:      # kosul duzelince yeniden denenebilsin
                self._paused = p
                self._mission_state = "PAUSED"
            raise
        finally:
            self._hazirlik_bitti(seq)

    async def send_mission_latlon(self, waypoints: List[Dict[str, float]], mode: Optional[str] = None):
        seq = self._seq + 1                 # _prepare_new_mission bir artirir
        try:
            await self._send_mission_latlon(waypoints, mode)
        except BaseException:
            self._hazirlik_bitti(seq, True)
            raise
        self._hazirlik_bitti(seq)

    async def _send_mission_latlon(self, waypoints: List[Dict[str, float]], mode: Optional[str] = None):
        self._prepare_new_mission(len(waypoints))
        seq = self._seq
        if mode in ("PLANNER", "STRAIGHT"):
            self.use_planner_mission = mode == "PLANNER"
        self._event("mission", {"started": len(waypoints), "mode": mode})
        points = []
        for wp in waypoints:
            mx, my = await self.to_map(wp.get('lat'), wp.get('lon'))
            if mx is not None:
                points.append({'x': mx, 'y': my})
        if not points:
            raise RuntimeError("hiçbir nokta harita koordinatına çevrilemedi")
        if len(points) != len(waypoints):
            raise RuntimeError("bazı noktalar harita koordinatına çevrilemedi, görev gönderilmedi")
        self._mission_xy = list(points)
        poses = self._build_wp_poses(points)
        self.publish_markers(poses)
        if self.use_planner_mission:
            poses = await self._free_heading_poses(poses)
            self._hala_gecerli(seq)
            future = self._send_planner_goal(poses)
        else:
            if self._lat and self._lon:
                rx, ry = await self.to_map(self._lat, self._lon)
                if rx is not None:
                    points.insert(0, {'x': rx, 'y': ry})
            self._hala_gecerli(seq)
            future = self._send_straight_goal(points)
        self.get_logger().info(f"mission with {len(waypoints)} waypoints sent "
                               f"({'planner' if self.use_planner_mission else 'straight'})")
        await self._await_acceptance(future, seq)

    def _on_nav_fb(self, fb):
        f = fb.feedback
        self._mission_fb.update({"remaining_points": int(f.number_of_poses_remaining),
                                 "remaining_m": round(float(f.distance_remaining), 1),
                                 "recoveries": int(f.number_of_recoveries)})

    def _on_follow_fb(self, fb):
        f = fb.feedback
        self._mission_fb.update({"remaining_m": round(float(f.distance_to_goal), 1), "speed": round(float(f.speed), 2)})

    def _on_mission_result(self, future, gh=None):
        try:
            status = future.result().status
        except Exception:
            status = -1
        result = RESULT_NAMES.get(status, f"STATUS_{status}")
        if gh is not None and gh is not self._current_goal_handle:
            # duraklatilan / yerine yenisi verilen gorevin gec gelen sonucu
            self._event("mission", {"stale_result": result})
            return
        if self._stopped:
            self._event("mission", {"result": result, "stop": True})
            return
        if self._fallback_active:
            self._fallback_active = False
            self.use_planner_mission = False
        elif (result == "ABORTED" and not self.use_planner_mission and self.fallback_route
              and self._mission_points and self._start_fallback_route()):
            return
        self._mission_fb["result"] = result
        self._current_path_ll = []
        if result == "SUCCEEDED":
            self._mission_fb["remaining_points"] = 0
        self._mission_state = "MISSION_" + result
        self.alan_pub.publish(String(data='bitir'))
        self._current_goal_handle = None
        self._event("mission", {"result": result})
        self.get_logger().info(f"mission result: {result}")

    def _start_fallback_route(self) -> bool:
        points = self._mission_points
        pose = self._fresh_map_pose()
        if pose is None or not self._nav_client.server_is_ready():
            return False
        _, x, y, _ = pose
        best_i, best_d = 0, float('inf')
        for i in range(len(points) - 1):
            ax, ay, bx, by = points[i]['x'], points[i]['y'], points[i + 1]['x'], points[i + 1]['y']
            l2 = (bx - ax) ** 2 + (by - ay) ** 2
            f = 0.0 if l2 < 1e-9 else max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / l2))
            d = math.hypot(ax + f * (bx - ax) - x, ay + f * (by - ay) - y)
            if d < best_d:
                best_i, best_d = i, d
        remaining = points[best_i + 1:] if len(points) > 1 else points
        if not remaining:
            return False
        goal = NavigateThroughPoses.Goal()
        goal.poses = self._build_wp_poses([{'x': x, 'y': y}] + remaining)[1:]
        self._fallback_active = True
        self.use_planner_mission = True
        self._mission_points = []
        self._mission_fb.update({"result": None, "remaining_points": len(remaining)})
        self._mission_state = "FALLBACK_ROUTE"
        self._event("mission", {"fallback_route": len(remaining)})
        self.get_logger().warn(f"straight mission blocked, planning around with {len(remaining)} remaining points")

        def on_response(fut):
            gh = fut.result()
            if not gh.accepted:
                self._fallback_active = False
                self.use_planner_mission = False
                self._mission_fb["result"] = "ABORTED"
                self._mission_state = "MISSION_ABORTED"
                self._current_goal_handle = None
                return
            self._current_goal_handle = gh
            gh.get_result_async().add_done_callback(lambda f, h=gh: self._on_mission_result(f, h))

        self._nav_client.send_goal_async(goal, feedback_callback=self._on_nav_fb).add_done_callback(on_response)
        return True

    def cancel_mission(self):
        gh = self._current_goal_handle
        hazir = self._pending or self._paused is not None
        self._seq += 1
        self._pending = False
        self._paused = None
        if gh is None:
            self._mission_state = "MISSION_CANCELED" if hazir else "IDLE"
            if hazir:
                self.olay("Görev iptal edildi")
            return
        gh.cancel_goal_async().add_done_callback(lambda f, h=gh: self._on_cancel_done(h))
        self._mission_state = "CANCELLING"

    def _on_cancel_done(self, gh):
        if gh is not self._current_goal_handle:
            return
        self._mission_state = "MISSION_CANCELED"
        self.alan_pub.publish(String(data='bitir'))
        self._mission_fb["result"] = "CANCELED"
        self._current_path_ll = []
        self._current_goal_handle = None
        self._event("mission", {"result": "CANCELED"})

    def publish_cmd_vel_joy(self, linear_x: float, angular_z_deg: float):
        lin = max(-self.joy_max_linear, min(self.joy_max_linear, float(linear_x)))
        self._joy_target = (lin, math.radians(float(angular_z_deg)))
        self._joy_last_input = time.monotonic()
        self._joy_active = True
        if self._joy_timer.is_canceled():
            self._joy_timer.reset()

    @staticmethod
    def _step(cur: float, target: float, up: float, down: float, dt: float) -> float:
        rate = up if (abs(target) > abs(cur) and cur * target >= 0) else down
        d = target - cur
        lim = rate * dt
        return target if abs(d) <= lim else cur + math.copysign(lim, d)

    def _joy_ramp_cb(self):
        if not self._joy_active:
            self._joy_timer.cancel()
            return
        if time.monotonic() - self._joy_last_input > 0.5:
            self._joy_target = (0.0, 0.0)
        dt = 0.05
        lin = self._step(self._joy_current[0], self._joy_target[0], self.joy_accel, self.joy_decel, dt)
        ang = self._step(self._joy_current[1], self._joy_target[1], self.joy_ang_accel, self.joy_ang_accel * 1.5, dt)
        self._joy_current = (lin, ang)
        msg = Twist()
        msg.linear.x = lin
        # MK-mini (Ackermann): joystick direksiyon simidi gibi davranir. Twist'te angular.z govdenin donus
        # hizidir; geri giderken ayni yone donmek icin tekerler ters cevrilir (ESP: aci = atan(L*wz/v)).
        # Elle surucu ise "sola = tekerler sola" bekler -> geri giderken isaret cevrilir. Nav2 etkilenmez.
        msg.angular.z = -ang if lin < 0.0 else ang
        self.cmd_vel_joy_pub.publish(msg)
        if lin == 0.0 and ang == 0.0 and self._joy_target == (0.0, 0.0):
            self._joy_active = False


ros_node: Optional[WebBridgeNode] = None
ros_thread: Optional[threading.Thread] = None


@app.on_event("startup")
async def on_startup():
    global ros_node, ros_thread
    rclpy.init(args=None)
    ros_node = WebBridgeNode()
    ros_node._loop = asyncio.get_running_loop()
    asyncio.get_running_loop().create_task(ros_node.refresh_ll_affine())
    executor = SingleThreadedExecutor()
    executor.add_node(ros_node)

    def spin():
        while rclpy.ok():
            try:
                executor.spin()
                return                          # duzgun kapanis
            except Exception as e:              # tek hata paneli dondurmasin
                if not rclpy.ok():
                    return
                print(f"ros dongusu hatasi, devam ediliyor: {type(e).__name__}: {e}", flush=True)
                time.sleep(0.05)

    ros_thread = threading.Thread(target=spin, name="ros_spin", daemon=True)
    ros_thread.start()
    ros_node._executor = executor
    asyncio.get_running_loop().create_task(ros_bekcisi())


def ros_donuk() -> bool:
    return ros_node is None or time.monotonic() - ros_node._nabiz > 2.0


async def ros_bekcisi():
    """ROS dongusu 10 s ses vermezse web sureci ayni komutla kendini bastan baslatir (gorev Nav2'de surer)."""
    if os.environ.pop("PF_STOP", None):               # STOP basiliyken yeniden basladi: STOP surer
        ros_node.emergency_stop()
    while True:
        await asyncio.sleep(0.1)
        if ros_donuk() and ros_node._stopped:         # sifir hizi normalde ROS zamanlayicisi basar
            ros_node.cmd_pub.publish(Twist())
        if time.monotonic() - ros_node._nabiz > 10.0:
            print("ROS dongusu dondu, web yeniden basliyor", flush=True)
            if ros_node._stopped:
                os.environ["PF_STOP"] = "1"
            os.execvp(sys.orig_argv[0], sys.orig_argv)


@app.on_event("shutdown")
async def on_shutdown():
    if ros_node and getattr(ros_node, "_executor", None):
        ros_node._executor.shutdown(timeout_sec=1.0)
    if ros_thread:
        ros_thread.join(timeout=2.0)
    if ros_node:
        ros_node.destroy_node()
    rclpy.try_shutdown()


def image_to_jpeg(msg) -> Optional[bytes]:
    import cv2
    if isinstance(msg, CompressedImage):
        if "jpeg" in msg.format or "jpg" in msg.format:
            return bytes(msg.data)
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return None
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        return jpg.tobytes() if ok else None
    h, w, enc = msg.height, msg.width, msg.encoding
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if enc in ("bgr8", "rgb8"):
        img = buf.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)
        if enc == "rgb8":
            img = img[:, :, ::-1]
    elif enc in ("mono8", "8UC1"):
        img = buf.reshape(h, msg.step)[:, :w]
    elif enc in ("16UC1", "mono16"):
        d = buf.reshape(h, msg.step).view(np.uint16)[:, :w]
        dmm = np.clip(d, 0, 5000).astype(np.float32)
        img8 = (255 - dmm * 255.0 / 5000.0).astype(np.uint8)
        img8[d == 0] = 0
        img = cv2.applyColorMap(img8, cv2.COLORMAP_JET)
        img[d == 0] = 0
    elif enc in ("yuv422", "yuv422_yuy2"):
        img = cv2.cvtColor(buf.reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUY2)
    else:
        return None
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
    return jpg.tobytes() if ok else None


@app.get("/api/camera/{kind}.mjpg")
async def camera_mjpeg(kind: str):
    if kind not in ("rgb", "depth", "road"):
        return {"error": "kind must be rgb, depth or road"}

    async def gen():
        last = None
        ros_node.set_stream(kind, True)
        try:
            while True:
                item = ros_node._cam.get(kind)
                if item and item[1] != last:
                    last = item[1]
                    jpg = await asyncio.get_event_loop().run_in_executor(None, image_to_jpeg, item[0])
                    if jpg:
                        yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
                await asyncio.sleep(0.1)
        finally:
            ros_node.set_stream(kind, False)

    return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.get("/api/camera/status")
async def camera_status():
    now = time.time()
    return {k: round(now - v[1], 1) for k, v in (ros_node._cam.items() if ros_node else [])}


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    yeni = ws.query_params.get("v") == "2"
    olay_sent = -1
    sent = 0
    obs_sent = -1
    try:
        while True:
            if ros_donuk():                           # eski veri gonderilmez: sayfa "Bağlantı yok" gosterir
                await asyncio.sleep(0.5)
                continue
            t = dict(shared_telemetry())      # istemciler ayni anlik goruntuyu paylasir
            trace = ros_node._trace
            if len(trace) < sent:
                sent = 0
                t["trace_reset"] = True
            t["trace_add"] = [[round(q["lat"], 7), round(q["lon"], 7)] for q in trace[sent:]]
            sent = len(trace)
            # Haritadaki engel hafizasi yalniz degisince gonderilir (2026-12-17)
            if ros_node._obs_v != obs_sent:
                obs_sent = ros_node._obs_v
                t["obstacle_map"] = ros_node._obs_ll
            if yeni:                                  # yeni arayuz kullanmiyor: mobil veri bosa gitmesin
                for k in ("obstacles", "follower", "road"):
                    t.pop(k, None)
                if ros_node._olay_v != olay_sent:
                    olay_sent = ros_node._olay_v
                    t["events"] = ros_node._olaylar
            await ws.send_text(json.dumps(t, separators=(",", ":")))
            await asyncio.sleep(0.2)
    except Exception:
        pass


_tel_cache: Dict[str, Any] = {"t": 0.0, "v": None}


def shared_telemetry() -> Dict[str, Any]:
    now = time.monotonic()
    if _tel_cache["v"] is None or now - _tel_cache["t"] > 0.15:
        _tel_cache["v"] = ros_node.telemetry()
        _tel_cache["t"] = now
    return _tel_cache["v"]


@app.post("/api/obstacles/clear")
async def api_obstacles_clear():
    ros_node.clear_obstacle_map()
    return {"ok": True}


@app.post("/api/stop")
async def api_stop(payload: Optional[Dict[str, Any]] = None):
    if (payload or {}).get("action") == "resume":
        ros_node.resume_stop()
        return {"ok": True, "state": "resumed"}
    ros_node.emergency_stop()
    return {"ok": True, "state": "stopped"}


@app.post("/api/lights")
async def api_lights(payload: Dict[str, Any]):
    # turn: 0 kapali, 1 sol, 2 sag, 3 dortlu, 4 otomatik, 255 VCU'ya birak; clearance: park lambasi
    turn = payload.get("turn")
    if turn is not None and int(turn) not in (0, 1, 2, 3, 4, 255):
        return {"ok": False, "error": "gecersiz sinyal"}
    clearance = payload.get("clearance")
    ros_node.set_lights(None if turn is None else int(turn), None if clearance is None else bool(clearance))
    return {"ok": True}


@app.post("/api/mission")
async def api_mission(payload: Dict[str, Any]):
    wps = payload.get("waypoints", [])
    if not isinstance(wps, list) or not wps:
        return {"ok": False, "error": "nokta yok"}
    try:
        if payload.get("auto_record") and not ros_node._rec_dir:
            r = await asyncio.get_event_loop().run_in_executor(
                None, ros_node.start_recording, payload.get("topics") or None, "Görev " + datetime.now().strftime("%d.%m %H:%M"), "")
            if r.get("ok"):
                ros_node._rec_auto_t = time.time()
            else:
                ros_node.olay("Kayıt başlatılamadı: " + str(r.get("error")))
        await ros_node.send_mission_latlon(wps, payload.get("mode"))
    except Exception as e:
        ros_node.reddedildi(e)
        return {"ok": False, "error": str(e)}
    return {"ok": True}


@app.post("/api/relative_goal")
async def api_relative_goal(payload: Dict[str, Any]):
    try:
        forward = float(payload.get("forward", 0.0))
        left = float(payload.get("left", 0.0))
        if not 0.0 < math.hypot(forward, left) <= 15.0:
            return {"ok": False, "error": "mesafe 0-15 m olmalı"}
        await ros_node.relative_goal(forward, left, payload.get("mode", "STRAIGHT"))
        return {"ok": True}
    except Exception as e:
        ros_node.reddedildi(e)
        return {"ok": False, "error": str(e)}


@app.post("/api/person_follow")
async def api_person_follow(payload: Dict[str, Any]):
    command = payload.get("command")
    if command not in ("start", "stop"):
        return {"ok": False, "error": "command: start | stop"}
    try:
        ros_node.person_follow(command)
        return {"ok": True}
    except Exception as e:
        return {"ok": False, "error": str(e)}


@app.post("/api/recording")
async def api_recording(payload: Dict[str, Any]):
    if payload.get("active"):
        return await asyncio.get_event_loop().run_in_executor(
            None, ros_node.start_recording, payload.get("topics"), str(payload.get("name") or "")[:60], str(payload.get("note") or "")[:200])
    return await asyncio.get_event_loop().run_in_executor(None, ros_node.stop_recording)


@app.post("/api/cancel")
async def api_cancel():
    ros_node.cancel_mission()
    return {"ok": True}


@app.post("/api/clear_trace")
async def api_clear_trace():
    if ros_node:
        ros_node.clear_trace()
    return {"ok": True}


@app.post("/api/cmd_vel_joy")
async def api_cmd_vel_joy(payload: Dict[str, Any]):
    linear = float(payload.get("linear", 0.0))
    angular = float(payload.get("angular", 0.0))
    if ros_node._current_goal_handle is not None or (ros_node._pending and (linear or angular)):
        ros_node.cancel_mission()
    if ros_node._mission_state == "PERSON_FOLLOW" and (abs(linear) > 0.01 or abs(angular) > 0.5):
        ros_node.person_follow("stop")
    ros_node.publish_cmd_vel_joy(linear, angular)
    return {"ok": True}


site_map_cache: Dict[str, Any] = {"map": None, "png": None, "error": None}


def site_map():
    if site_map_cache["map"] is None and site_map_cache["error"] is None:
        try:
            if load_site_map is None:
                raise RuntimeError("rover_bringup.site_map not importable")
            site_map_cache["map"] = load_site_map(SITE_MAP_DIR)
            if site_map_cache["map"] is None:
                site_map_cache["error"] = "no map"
        except Exception as e:
            site_map_cache["error"] = str(e)
    return site_map_cache["map"]


@app.get("/api/site_map")
async def api_site_map():
    m = await asyncio.get_event_loop().run_in_executor(None, site_map)
    if m is None:
        return {"available": False, "error": site_map_cache["error"]}
    return m.info()


@app.get("/api/site_map.png")
async def api_site_map_png():
    m = await asyncio.get_event_loop().run_in_executor(None, site_map)
    if m is None:
        return Response(status_code=404)
    if site_map_cache["png"] is None:
        site_map_cache["png"] = await asyncio.get_event_loop().run_in_executor(None, m.render_png)
    return Response(site_map_cache["png"], media_type="image/png", headers={"Cache-Control": "max-age=300"})


@app.post("/api/site_map/snap")
async def api_site_map_snap(payload: Dict[str, Any]):
    m = await asyncio.get_event_loop().run_in_executor(None, site_map)
    points = payload.get("points") or []
    max_shift = float(payload.get("max_shift_m", 4.0))
    if m is None:
        return {"ok": True, "available": False,
                "points": [{"status": "nomap", "lat": float(p["lat"]), "lon": float(p["lon"]), "shift_m": None} for p in points]}
    return {"ok": True, "available": True,
            "points": [m.classify(float(p["lat"]), float(p["lon"]), max_shift) for p in points]}


def mission_path(name: str) -> Optional[Path]:
    slug = re.sub(r"[^0-9A-Za-zçğıöşüÇĞİÖŞÜ _.-]", "", str(name)).strip()[:60]
    if not slug or slug.startswith("."):
        return None
    return MISSION_DIR / f"{slug}.json"


@app.get("/api/missions")
async def api_missions():
    if not MISSION_DIR.is_dir():
        return {"ok": True, "missions": []}
    items = []
    for f in sorted(MISSION_DIR.glob("*.json"), key=lambda x: x.stat().st_mtime, reverse=True):
        try:
            d = json.loads(f.read_text(encoding="utf-8"))
            items.append({"name": f.stem, "mode": d.get("mode"), "waypoints": d.get("waypoints", []),
                          "saved": d.get("saved")})
        except (OSError, ValueError):
            continue
    return {"ok": True, "missions": items}


@app.post("/api/missions")
async def api_missions_save(payload: Dict[str, Any]):
    path = mission_path(payload.get("name", ""))
    wps = payload.get("waypoints")
    if path is None:
        return {"ok": False, "error": "geçersiz görev adı"}
    if not isinstance(wps, list) or not wps:
        return {"ok": False, "error": "nokta yok"}
    clean = [{"lat": float(w["lat"]), "lon": float(w["lon"])} for w in wps]
    MISSION_DIR.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"mode": payload.get("mode", "PLANNER"), "waypoints": clean,
                                "saved": datetime.now().isoformat(timespec="seconds")}, ensure_ascii=False), encoding="utf-8")
    return {"ok": True, "name": path.stem}


@app.delete("/api/missions/{name}")
async def api_missions_delete(name: str):
    path = mission_path(name)
    if path is None or not path.is_file():
        return {"ok": False, "error": "görev bulunamadı"}
    path.unlink()
    return {"ok": True}


arayuz_ek.kur(app, lambda: ros_node)
