import asyncio
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np
from fastapi import FastAPI, WebSocket
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

# ROS 2
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import time
import os
import signal
import shutil
import subprocess
from datetime import datetime

from robot_localization.srv import FromLL, ToLL
from geographic_msgs.msg import GeoPoint
from sensor_msgs.msg import NavSatFix,Imu,NavSatStatus,PointCloud2,Image,CameraInfo,LaserScan,CompressedImage
from nav_msgs.msg import Odometry, Path as NavPath
from geometry_msgs.msg import Twist,PoseStamped
from nav2_msgs.action import NavigateThroughPoses, FollowPath
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Bool, String

FRONTEND_DIR = (Path(__file__).parent.parent / "frontend").resolve()

app = FastAPI()


class LanOnlyMiddleware:
    """Yalnizca yerel ag (ozel/loopback IP) istemcilerine izin verir; HTTP ve WebSocket.

    Modemde port yonlendirme/DMZ acik kalsa bile internetten gelen istekler 403 / kapali soket alir.
    """

    def __init__(self, inner):
        self.inner = inner

    @staticmethod
    def _allowed(scope) -> bool:
        import ipaddress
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


def quat_to_heading(x, y, z, w):
    """
    Quaternion (ENU, ROS standard) → Gerçek pusula heading (0–360°)
    """

    # 1️⃣ Quaternion → yaw (RAD)
    yaw = math.atan2(
        2.0 * (w*z + x*y),
        1.0 - 2.0 * (y*y + z*z)
    )

    # 2️⃣ Yaw → derece
    yaw_deg = math.degrees(yaw)

    # 3️⃣ Yaw → Heading dönüşümü
    heading_deg = (90.0 - yaw_deg) % 360.0

    return heading_deg

class WebBridgeNode(Node):
    def __init__(self):
        super().__init__("pathfinder_web_bridge")

        # Topics - change if needed
        self.gps_topic = self.declare_parameter("gps_topic", "/fix").value
        self.odom_topic = self.declare_parameter("odom_topic", "/odometry/local").value
        self.cmd_vel_topic = self.declare_parameter("cmd_vel_topic", "/cmd_vel_stop").value
        self.heading_topic = self.declare_parameter("heading_topic", "/gps/imu").value

        # GOREV MODU:
        #   True  = NavigateThroughPoses (eski: NavFn planner + BT replan)
        #   False = FollowPath (YENI: planner YOK, WP'ler arasi birebir duz cizgi
        #           enterpole edilip dogrudan controller'a verilir -> replan/hipotenus
        #           kaynakli cizgiden sapma ortadan kalkar)
        self.use_planner_mission = self.declare_parameter("use_planner_mission", False).value
        self.fromll_client = self.create_client(FromLL, '/fromLL')
        self.toll_client = self.create_client(ToLL, '/toLL')
        self.marker_pub = self.create_publisher(MarkerArray, '/waypoint_markers', 10)
        self.get_logger().info("FromLL and ToLL Service Clients initialized.")
        self._lat: Optional[float] = None
        self._lon: Optional[float] = None
        self._heading_deg: float = 0.0
        self._vx: float = 0.0
        self._vyaw: float = 0.0

        # Nav2 Path storage
        self._current_path_ll: List[Dict[str, float]] = []

        # GPS status tracking (NavSatFix.status)
        self._gps_status_code: Optional[int] = None
        self._gps_status_service: Optional[int] = None
        self._gps_status_label: Optional[str] = None  # friendly label like 'RTK FIX', 'RTK Float', '3D FIX'
        self._gps_ts: Optional[float] = None  # time.time() of last received NavSatFix

        self._trace: List[Dict[str, float]] = []
        # 0.5m aralikli noktalarla 20000 nokta = ~10km iz. Clear butonuna
        # basilmadikca silinmez (eskiden 1000 nokta @20Hz = ~50sn'de siliniyordu).
        self._trace_max = 20000
        self._trace_min_dist_sq = 0.25  # 0.5m^2: bundan az hareket ettiyse nokta ekleme

        self._mission_state: str = "IDLE"

        # --- Lidar 2B engel katmani ---
        # Abonelik SADECE lidar sekmesi acikken kurulur (ws_lidar client sayaci);
        # yoksa 10Hz x 2.4MB PointCloud2 deserializasyonu Pi'de bosuna CPU yakar.
        self.lidar_topic = self.declare_parameter("lidar_topic", "/lidar_points").value
        # Sensore gore yukseklik filtresi: zemin donusunu at, engel bandini tut.
        # Lidar montaj yuksekligine gore ayarlanmali (z=0 sensor duzlemi).
        self._lidar_z_min = float(self.declare_parameter("lidar_z_min", -0.3).value)
        self._lidar_z_max = float(self.declare_parameter("lidar_z_max", 1.2).value)
        self._lidar_bins = 360           # 1 derece cozunurluk
        self._lidar_min_range = 0.5      # arac gövdesi/yakin donusler
        self._lidar_max_range = 30.0
        self._lidar_sub = None
        self._lidar_clients = 0
        self._lidar_last_proc = 0.0
        self._lidar_scan: Optional[List[float]] = None
        self._lidar_ts: Optional[float] = None

        self.create_subscription(NavSatFix, self.gps_topic, self._on_gps, 10)
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)
        self.create_subscription(Imu, self.heading_topic, self._on_heading, 10)  # just to keep the topic alive
        self.create_subscription(NavPath, '/plan', self._on_plan, 10)

        # OAK camera: keep the latest frame, JPEG-encode on demand for the web
        self._cam: Dict[str, Any] = {}
        cam_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(CompressedImage, '/oak/rgb/image_raw/compressed',
                                 lambda m: self._cam_frame('rgb', m), cam_qos)
        self._oak_k = None  # depth intrinsics (fx, fy, cx, cy)
        self.create_subscription(CameraInfo, '/oak/stereo/camera_info',
                                 lambda m: setattr(self, '_oak_k', (m.k[0], m.k[4], m.k[2], m.k[5])), cam_qos)
        self.create_subscription(Image, '/oak/stereo/image_raw',
                                 lambda m: self._cam_frame('depth', m), cam_qos)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.cmd_vel_joy_pub = self.create_publisher(Twist, '/cmd_vel_joy', 10)

        # Telefon kokpiti (apps/telefon_pilot): durumu goster, surus iznini ver/al
        self._telefon: Optional[Dict[str, Any]] = None
        self._telefon_ts: Optional[float] = None
        self.create_subscription(String, '/telefon/pilot', self._on_telefon, 10)
        self.telefon_izin_pub = self.create_publisher(Bool, '/telefon/surus_izni', 10)

        # --- Saha durumu (2026-12-02): kim suruyor, carpisma korumasi, kamera, Pi sagligi ---
        # twist_mux girisleri: (ad, topic, oncelik, timeout) -- twist_mux.yaml ile ayni
        self._mux_inputs = [("STOP", "/cmd_vel_stop", 100, 1.0), ("JOYSTICK", "/cmd_vel_joy", 20, 0.5),
                            ("TELEFON", "/cmd_vel_telefon", 15, 0.5), ("ALGI_KAYBI", "/cmd_vel_algi", 12, 0.5),
                            ("NAV2", "/cmd_vel", 10, 0.5)]
        self._mux_ts: Dict[str, float] = {}
        for ad, top, _, _ in self._mux_inputs:
            self.create_subscription(Twist, top, lambda m, ad=ad: self._mux_ts.__setitem__(ad, time.time()), 10)
        self._cm_in = (0.0, 0.0)   # (zaman, v) collision_monitor girisi
        self._cm_out = (0.0, 0.0)  # (zaman, v) cikisi
        self.create_subscription(Twist, '/cmd_vel_smoothed', lambda m: setattr(self, '_cm_in', (time.time(), m.linear.x)), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, '_cm_out', (time.time(), m.linear.x)), 10)
        self._oak_scan_msg = None
        self._oak_scan_ts = None
        self._oak_durum: Dict[str, Any] = {}
        self.create_subscription(LaserScan, '/oak/scan', self._on_oak_scan, cam_qos)
        self.create_subscription(String, '/oak/scan_durum',
                                 lambda m: setattr(self, '_oak_durum', json.loads(m.data)), 10)
        # rgb/depth: web'in yakalayabildigi kare hizi (Python tek is parcacigi, kameradan dusuk olabilir)
        # tarama: /oak/scan hizi = derinligin engel algisina gercekten ulasma hizi (asil saglik olcusu)
        self._cam_count = {'rgb': 0, 'depth': 0, 'tarama': 0}
        self._cam_hz = {'rgb': 0.0, 'depth': 0.0, 'tarama': 0.0}
        self._saglik: Dict[str, Any] = {}
        self._throttle_path = '/sys/devices/platform/soc/soc:firmware/get_throttled'
        # Gorev ilerlemesi
        self._mission_fb: Dict[str, Any] = {}
        self._mission_n = 0
        # Kayit (ros2 bag + saglik/olay gunlukleri)
        self._kayit_root = os.path.expanduser('~/ros2_ws/kayitlar')
        self._kayit_proc: Optional[subprocess.Popen] = None
        self._kayit_dir: Optional[str] = None
        self._kayit_t0: Optional[float] = None
        self._son_cm = None
        self._son_kaynak = None
        self.create_timer(1.0, self._saglik_cb)
        # Ic mekan testi: GPS yokken de kuresel EKF map cercevesinde konum uretir
        self._map_pose = None  # (zaman, x, y, yaw)
        self.create_subscription(Odometry, '/odometry/global', self._on_map_odom, 10)

        # Joystick yumusatma (rampa): web'den gelen hedef hiza ivme sinirlariyla yaklasilir.
        # Acil dur (/cmd_vel_stop) bu yoldan gecmez, aninda etkilidir.
        self.joy_accel = self.declare_parameter("joy_accel", 0.8).value        # m/s^2 hizlanirken
        self.joy_decel = self.declare_parameter("joy_decel", 1.5).value        # m/s^2 yavaslarken
        self.joy_ang_accel = self.declare_parameter("joy_ang_accel", 3.0).value  # rad/s^2
        self.joy_max_linear = self.declare_parameter("joy_max_linear", 2.0).value  # m/s ust sinir
        self._joy_target = (0.0, 0.0)
        self._joy_current = (0.0, 0.0)
        self._joy_last_input = 0.0
        self._joy_active = False
        self.create_timer(0.05, self._joy_ramp_cb)  # 20 Hz
        self._nav_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self._follow_client = ActionClient(self, FollowPath, 'follow_path')
        # Duz cizgi modunda planner olmadigi icin /plan'i biz yayinliyoruz
        # (webui rota cizgisi + mission_logger bundan besleniyor)
        self.plan_pub = self.create_publisher(NavPath, '/plan', 10)
        self._current_goal_handle = None

        # Emergency stop state: when True publish zero cmd_vel continuously
        self._stopped: bool = False
        self._mission_state_before_stop: Optional[str] = None
        # timer to publish zero cmd_vel while stopped (10 Hz)
        self.create_timer(0.1, self._stopped_publisher_cb)

        self.get_logger().info(f"GPS topic: {self.gps_topic}")
        self.get_logger().info(f"Odom topic: {self.odom_topic}")
        self.get_logger().info(f"cmd_vel topic: {self.cmd_vel_topic}")

    def _on_gps(self, msg: NavSatFix):
        # No fix (indoors) arrives as 0,0: keep the last valid position
        if msg.status.status < 0 or (abs(msg.latitude) < 1e-6 and abs(msg.longitude) < 1e-6):
            return
        self._lat = float(msg.latitude)
        self._lon = float(msg.longitude)

        # capture NavSatFix status (code & service) for frontend display
        try:
            self._gps_status_code = int(msg.status.status)
            self._gps_status_service = int(msg.status.service)
        except Exception:
            self._gps_status_code = None
            self._gps_status_service = None

        # Prefer RTD100 driver's semantics: explicit NAVSAT status codes indicate RTK
        label = None
        try:
            # Direct mapping from NavSatStatus when set by driver
            if self._gps_status_code == NavSatStatus.STATUS_GBAS_FIX:
                label = "RTK FIX"
            elif self._gps_status_code == NavSatStatus.STATUS_SBAS_FIX:
                label = "RTK Float"
            elif self._gps_status_code == NavSatStatus.STATUS_FIX:
                label = "3D FIX"
            elif self._gps_status_code == NavSatStatus.STATUS_NO_FIX:
                label = "No Fix"

            # Otherwise, fall back to covariance heuristic (driver sets covariance for BESTPOSA/GGA)
            if label is None:
                cov0 = None
                if hasattr(msg, 'position_covariance') and msg.position_covariance:
                    try:
                        cov0 = float(msg.position_covariance[0])
                    except Exception:
                        cov0 = None
                if cov0 is not None and cov0 > 0:
                    std_m = math.sqrt(cov0)
                    if std_m < 0.2:
                        label = "RTK FIX"
                    elif std_m < 3.0:
                        label = "RTK Float"

            # Final fallback
            if label is None:
                label = self._gps_status_text(self._gps_status_code)
        except Exception:
            label = self._gps_status_text(self._gps_status_code)

        # Debug log for diagnosis (will only show when logger level allows debug)
        try:
            cov0_debug = None
            if hasattr(msg, 'position_covariance') and msg.position_covariance:
                cov0_debug = float(msg.position_covariance[0])
            self.get_logger().debug(f"GPS label calc: code={self._gps_status_code}, svc={self._gps_status_service}, cov0={cov0_debug}, label={label}")
        except Exception:
            pass

        self._gps_status_label = label
        try:
            self._gps_ts = time.time()
        except Exception:
            self._gps_ts = None

        if self._lat and self._lon:
            # Mesafe filtresi: son noktadan >=0.5m hareket ettiyse ekle.
            # (GPS 20Hz; filtresiz buffer saniyeler icinde dolup eski izi siliyordu)
            add_point = True
            if self._trace:
                last = self._trace[-1]
                dlat_m = (self._lat - last["lat"]) * 111320.0
                dlon_m = (self._lon - last["lon"]) * 111320.0 * math.cos(math.radians(self._lat))
                add_point = (dlat_m * dlat_m + dlon_m * dlon_m) >= self._trace_min_dist_sq
            if add_point:
                self._trace.append({"lat": self._lat, "lon": self._lon})
                if len(self._trace) > self._trace_max:
                    self._trace = self._trace[-self._trace_max:]
    def _cam_frame(self, kind, m):
        self._cam[kind] = (m, time.time())
        self._cam_count[kind] += 1

    def _on_oak_scan(self, msg: LaserScan):
        self._oak_scan_msg = msg
        self._oak_scan_ts = time.time()
        self._cam_count['tarama'] += 1

    def oak_scan(self) -> Optional[List[float]]:
        """/oak/scan (oak_scan dugumu, base_link) -> web dizisi (0 = engel yok), dilim sayisi taramaninki."""
        m = self._oak_scan_msg
        if m is None or time.time() - self._oak_scan_ts > 2.0:
            return None
        r = np.asarray(m.ranges, dtype=np.float32)
        r[~np.isfinite(r)] = 0.0
        if abs(m.angle_min + math.pi) > 1e-3:  # web dizisi -pi'den baslar
            return None
        return [round(float(v), 2) for v in r]

    def _engel_noktalari(self) -> List[List[float]]:
        """/oak/scan'deki engeller, robot cercevesinde [x ileri, y sol] (m)."""
        m = self._oak_scan_msg
        if m is None or time.time() - self._oak_scan_ts > 1.5:
            return []
        out = []
        for i, r in enumerate(m.ranges):
            if math.isfinite(r):
                a = m.angle_min + i * m.angle_increment
                out.append([round(r * math.cos(a), 2), round(r * math.sin(a), 2)])
        return out

    # ---------------- saha durumu ----------------
    def _aktif_kaynak(self) -> str:
        now = time.time()
        for ad, _, _, to in sorted(self._mux_inputs, key=lambda x: -x[2]):
            ts = self._mux_ts.get(ad)
            if ts and now - ts < to:
                return ad
        return "YOK"

    def _carpisma_durumu(self) -> str:
        now = time.time()
        ti, vi = self._cm_in
        to, vo = self._cm_out
        if now - ti > 0.5:
            return "BEKLEMEDE"
        if abs(vi) < 0.02:
            return "NORMAL"
        if now - to > 0.5 or abs(vo) < 0.02:
            return "DUR"
        return "YAVAS" if abs(vo) < 0.9 * abs(vi) else "NORMAL"

    def _saglik_cb(self):
        s: Dict[str, Any] = {"t": round(time.time(), 2)}
        for k in ('rgb', 'depth', 'tarama'):
            self._cam_hz[k] = float(self._cam_count[k])
            self._cam_count[k] = 0
        s["kamera_hz"] = dict(self._cam_hz)
        try:
            s["sicaklik_c"] = round(int(open('/sys/class/thermal/thermal_zone0/temp').read()) / 1000.0, 1)
        except Exception:
            s["sicaklik_c"] = None
        try:
            v = int(open(self._throttle_path).read().strip(), 16)
            s["throttled"] = hex(v)
            s["voltaj_dusuk_simdi"] = bool(v & 0x1)
            s["voltaj_dusuk_oldu"] = bool(v & 0x10000)
        except Exception:
            s["throttled"] = None
        try:
            s["yuk"] = round(os.getloadavg()[0], 2)
        except Exception:
            s["yuk"] = None
        try:
            du = shutil.disk_usage(os.path.expanduser('~/ros2_ws'))
            s["disk_bos_gb"] = round(du.free / 1e9, 1)
        except Exception:
            s["disk_bos_gb"] = None
        s["kaynak"] = self._aktif_kaynak()
        s["carpisma"] = self._carpisma_durumu()
        s["algi"] = dict(self._oak_durum)
        s["gps"] = self._gps_status_label if self._gps_status_label is not None else self._gps_status_text(self._gps_status_code)
        s["gorev"] = self._mission_state
        self._saglik = s
        if s["carpisma"] != self._son_cm:
            self._olay("carpisma", s["carpisma"])
            self._son_cm = s["carpisma"]
        if s["kaynak"] != self._son_kaynak:
            self._olay("surucu", s["kaynak"])
            self._son_kaynak = s["kaynak"]
        if self._kayit_dir:
            try:
                with open(os.path.join(self._kayit_dir, 'saglik.jsonl'), 'a') as f:
                    f.write(json.dumps({**s, "lat": self._lat, "lon": self._lon, "vx": self._vx}) + "\n")
            except Exception:
                pass
            if self._kayit_proc is not None and self._kayit_proc.poll() is not None:
                self.get_logger().error("ros2 bag kaydi beklenmedik sekilde durdu")
                self._olay("kayit", "BAG_DURDU")
                self._kayit_proc = None

    def _olay(self, tur: str, deger: Any):
        if not self._kayit_dir:
            return
        try:
            with open(os.path.join(self._kayit_dir, 'olaylar.jsonl'), 'a') as f:
                f.write(json.dumps({"t": round(time.time(), 2), "tur": tur, "deger": deger}, ensure_ascii=False) + "\n")
        except Exception:
            pass

    # rosbag2 -x regex_search kullanir: her desen ^...$ ile sabitlenmeli. RGB yalniz JPEG (compressed) kaydedilir.
    # Derinlik ham kaydedilir (320x200 16 bit, ~7 GB/saat): zemin modeli egitiminde otomatik etiket kaynagi.
    KAYIT_HARIC = (r'^/oak/(left|right)/.*$'
                   r'|^/oak/rgb/image_raw$'
                   r'|^/oak/(rgb|stereo)/image_raw/(compressedDepth|theora|zstd|ffmpeg).*$'
                   r'|^/oak/stereo/image_raw/compressed$'
                   r'|^/global_costmap/costmap.*$|^/map$'
                   # canli harita: hizalanmis ham goruntu ve RTAB-Map'in buyuk harita konulari (harita zaten .db'de)
                   r'|^/reg/.*$|^/rtabmap/(cloud_|grid_|octomap|mapData|map$|elevation).*$')

    def kayit_baslat(self) -> Dict[str, Any]:
        if self._kayit_proc is not None:
            return {"ok": False, "error": "kayit zaten acik"}
        ad = datetime.now().strftime('%Y%m%d_%H%M%S')
        d = os.path.join(self._kayit_root, ad)
        os.makedirs(d, exist_ok=True)
        log = open(os.path.join(d, 'bag_kayit.log'), 'w')
        self._kayit_proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-a', '-x', self.KAYIT_HARIC, '-o', os.path.join(d, 'bag')],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self._kayit_dir = d
        self._kayit_t0 = time.time()
        self._olay("kayit", "BASLADI")
        self.get_logger().info(f"Kayit basladi: {d}")
        return {"ok": True, "dir": d}

    def kayit_durdur(self) -> Dict[str, Any]:
        if self._kayit_proc is None and not self._kayit_dir:
            return {"ok": False, "error": "kayit kapali"}
        self._olay("kayit", "DURDU")
        if self._kayit_proc is not None:
            try:
                os.killpg(self._kayit_proc.pid, signal.SIGINT)
                self._kayit_proc.wait(timeout=10)
            except Exception:
                try:
                    os.killpg(self._kayit_proc.pid, signal.SIGKILL)
                except Exception:
                    pass
        d = self._kayit_dir
        self._kayit_proc = None
        self._kayit_dir = None
        self._kayit_t0 = None
        self.get_logger().info(f"Kayit durdu: {d}")
        return {"ok": True, "dir": d}

    def kayit_durumu(self) -> Dict[str, Any]:
        if not self._kayit_dir:
            return {"acik": False}
        boyut = 0
        for root, _, files in os.walk(self._kayit_dir):
            for fn in files:
                try:
                    boyut += os.path.getsize(os.path.join(root, fn))
                except OSError:
                    pass
        return {"acik": True, "ad": os.path.basename(self._kayit_dir),
                "sure_s": int(time.time() - self._kayit_t0), "boyut_mb": round(boyut / 1e6, 1),
                "bag_calisiyor": self._kayit_proc is not None}

    def lidar_client_add(self):
        self._lidar_clients += 1
        if self._lidar_sub is None:
            qos = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
            self._lidar_sub = self.create_subscription(
                PointCloud2, self.lidar_topic, self._on_lidar, qos)
            self.get_logger().info("Lidar aboneligi acildi (web client bagli).")

    def lidar_client_remove(self):
        self._lidar_clients = max(0, self._lidar_clients - 1)
        if self._lidar_clients == 0 and self._lidar_sub is not None:
            self.destroy_subscription(self._lidar_sub)
            self._lidar_sub = None
            self._lidar_scan = None
            self._lidar_ts = None
            self.get_logger().info("Lidar aboneligi kapatildi (client kalmadi).")

    def _on_lidar(self, msg: PointCloud2):
        now = time.monotonic()
        if now - self._lidar_last_proc < 0.2:  # en fazla 5 Hz isle
            return
        self._lidar_last_proc = now
        try:
            offs = {f.name: f.offset for f in msg.fields}
            dtype = np.dtype({'names': ['x', 'y', 'z'],
                              'formats': ['<f4', '<f4', '<f4'],
                              'offsets': [offs['x'], offs['y'], offs['z']],
                              'itemsize': msg.point_step})
            pts = np.frombuffer(msg.data, dtype=dtype)
            x, y, z = pts['x'], pts['y'], pts['z']

            m = (np.isfinite(x) & np.isfinite(y)
                 & (z >= self._lidar_z_min) & (z <= self._lidar_z_max))
            x, y = x[m], y[m]
            r = np.hypot(x, y)
            m2 = (r >= self._lidar_min_range) & (r <= self._lidar_max_range)
            x, y, r = x[m2], y[m2], r[m2]

            # Polar histogram: her 1 derecelik dilimde en yakin donus.
            # Bin i acisi: -pi + (i+0.5)*2pi/N (ROS: x ileri, y sol, CCW)
            nb = self._lidar_bins
            idx = ((np.arctan2(y, x) + np.pi) / (2.0 * np.pi) * nb).astype(np.int32) % nb
            scan = np.full(nb, np.inf, dtype=np.float32)
            np.minimum.at(scan, idx, r)
            scan[~np.isfinite(scan)] = 0.0  # 0 = o yonde engel yok
            self._lidar_scan = [round(float(v), 2) for v in scan]
            self._lidar_ts = time.time()
        except Exception as e:
            self.get_logger().warn(f"Lidar isleme hatasi: {e}")

    def _on_heading(self, msg: Imu):
        q = msg.orientation
        heading_deg = quat_to_heading(q.x, q.y, q.z, q.w)
        self._heading_deg = heading_deg

    def _on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        # self._heading_deg = quat_to_heading_deg(q.x, q.y, q.z, q.w)
        self._vx = float(msg.twist.twist.linear.x)
        self._vyaw = float(msg.twist.twist.angular.z)

    def _on_plan(self, msg: NavPath):
        """Callback for Nav2 global plan updates."""
        # Safe way to bridge ROS callback thread -> asyncio loop
        try:
            loop = getattr(self, "_loop", None)  # geri cagri ROS is parcaciginda: web dongusune gonder
            if loop is not None and loop.is_running():
                 asyncio.run_coroutine_threadsafe(self._process_plan(msg), loop)
            else:
                # Fallback if loop logic is tricky (rare case in FastAPI app context)
                pass
        except Exception:
            # If no loop is found in this context, we might skip
            pass

    async def _process_plan(self, msg: NavPath):
        if not self.toll_client.service_is_ready():
            return

        points = msg.poses
        if not points:
            self._current_path_ll = []
            return

        # Downsample: Take every 10th point to reduce service calls
        # Adjust step size based on path length if needed
        step = 15
        downsampled = points[::step]
        # Always include the last point
        if points[-1] not in downsampled:
            downsampled.append(points[-1])

        new_path_ll = []

        # We need to process these sequentially or in batches.
        # Making 50-100 service calls might be slow but it's the safest way
        # without duplicating robot_localization logic.

        for pose in downsampled:
            req = ToLL.Request()
            req.map_point.x = pose.pose.position.x
            req.map_point.y = pose.pose.position.y
            req.map_point.z = 0.0 # Assuming 2D plan on ground

            future = self.toll_client.call_async(req)
            # Polling wait
            while not future.done():
                await asyncio.sleep(0.005)

            try:
                res = future.result()
                new_path_ll.append({
                    "lat": res.ll_point.latitude,
                    "lon": res.ll_point.longitude
                })
            except Exception as e:
                self.get_logger().warn(f"ToLL service failed for point: {e}")

        self._current_path_ll = new_path_ll

    def _gps_status_text(self, code: Optional[int]) -> str:
        if code is None:
            return "UNKNOWN"
        mapping = {
            -1: "NO_FIX",
             0: "FIX",
             1: "SBAS_FIX",
             2: "GBAS_FIX",
        }
        return mapping.get(code, f"CODE:{code}")

    def clear_trace(self):
        """Clears the stored trace history."""
        self._trace = []
        self.get_logger().info("Trace history cleared.")

    def telemetry(self) -> Dict[str, Any]:
        lat = self._lat if self._lat is not None else 0.0
        lon = self._lon if self._lon is not None else 0.0
        heading_deg = self._heading_deg

        # Compute GPS label and age; report 'No GPS' if last message older than 1s
        gps_label = (self._gps_status_label if self._gps_status_label is not None else self._gps_status_text(self._gps_status_code))
        gps_age = None
        try:
            if self._gps_ts is not None:
                gps_age = time.time() - self._gps_ts
                if gps_age > 1.0:
                    gps_label = "No GPS"
        except Exception:
            pass

        return {
            "lat": lat,
            "lon": lon,
            "yaw_deg": heading_deg,
            "vx": self._vx,
            "vyaw": self._vyaw,
            "gps_status": {
                "code": self._gps_status_code,
                "service": self._gps_status_service,
                "str": gps_label,
                "age_s": round(gps_age, 3) if gps_age is not None else None,
            },
            "mission_state": self._mission_state,
            "stopped": self._stopped,
            "gorev_aktif": self._current_goal_handle is not None,
            "telefon": self._telefon_durum(),
            "trace": self._trace,  # tam iz; silme sadece Clear butonu ile
            "path": self._current_path_ll,
            "saglik": self._saglik,
            "engel": self._engel_noktalari(),
            "kayit": self.kayit_durumu(),
            "gorev": {"n": self._mission_n, "mod": "PLANNER" if self.use_planner_mission else "DUZ",
                      **self._mission_fb},
        }

    def _on_telefon(self, msg: String):
        try:
            self._telefon = json.loads(msg.data)
            self._telefon_ts = time.time()
        except ValueError:
            pass

    def _telefon_durum(self) -> Optional[Dict[str, Any]]:
        """Telefon pilotunun son durumu; pilot calismiyorsa None."""
        if self._telefon is None or self._telefon_ts is None or time.time() - self._telefon_ts > 2.0:
            return None
        return self._telefon

    def set_telefon_surus(self, acik: bool):
        self.telefon_izin_pub.publish(Bool(data=bool(acik)))
        self.get_logger().warn(f"Telefon surusu {'ACIK' if acik else 'KAPALI'}")

    def emergency_stop(self):
        """Engage emergency stop: publish zero cmd_vel immediately and start continuous publishing."""
        self.set_telefon_surus(False)
        msg = Twist()
        # publish immediate few messages for robustness
        for _ in range(5):
            self.cmd_pub.publish(msg)
        # set stopped flag so timer will continue publishing zeros
        self._stopped = True
        # Nav2 gorevi iptal edilmezse Devam'da robot eski goreve kaldigi yerden devam ederdi
        gh = self._current_goal_handle
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception as e:
                self.get_logger().error(f"STOP: gorev iptali basarisiz: {e}")
            self._current_goal_handle = None
            self._mission_fb["sonuc"] = "STOP_IPTAL"
        self._mission_state = "STOPPED"
        self._olay("stop", "BASILDI")
        self.get_logger().warn("EMERGENCY STOP: engaged, publishing cmd_vel=0 continuously")

    def resume_stop(self):
        """Resume from emergency stop: stop continuous publishing and restore mission state."""
        if self._stopped:
            self._stopped = False
            self._mission_state = "IDLE"
            self._olay("stop", "DEVAM")
            self.get_logger().info("EMERGENCY STOP: resumed, stopped publishing cmd_vel")

    def _yeni_gorev_hazirla(self, n: int, kalan_m=None):
        """Yeni gorev oncesi: STOP kontrolu, onceki gorevi iptal, eski rota/ozeti temizle."""
        if self._stopped:
            raise RuntimeError("STOP aktif: once 'Devam' ile STOP'u kaldirin")
        gh = self._current_goal_handle
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception:
                pass
            self._current_goal_handle = None
        self._current_path_ll = []
        self._mission_n = n
        self._mission_fb = {"kalan_nokta": n, "kalan_m": kalan_m, "sonuc": None}

    def _stopped_publisher_cb(self):
        """Timer callback that publishes zero cmd_vel while stopped."""
        if not self._stopped:
            return
        try:
            msg = Twist()
            self.cmd_pub.publish(msg)
        except Exception:
            self.get_logger().error("Failed to publish stop cmd_vel")
    def publish_markers(self, goal_msg):
        """
        Waypointleri RViz'de görmek için MarkerArray yayınlar.
        """
        marker_array = MarkerArray()

        # Eski markerları temizle (DELETEALL)
        delete_marker = Marker()
        delete_marker.action = Marker.DELETEALL
        marker_array.markers.append(delete_marker)
        
        # Yeni noktaları ekle
        for i, pose in enumerate(goal_msg.poses):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "mission_waypoints"
            marker.id = i
            marker.type = Marker.SPHERE  # Noktaları küre olarak göster
            marker.action = Marker.ADD
            
            # Pozisyon
            marker.pose.position.x = pose.pose.position.x
            marker.pose.position.y = pose.pose.position.y
            marker.pose.position.z = 0.2  # Yerde kaybolmasın diye hafif yukarı
            
            # Boyut (0.5 metre çapında toplar)
            marker.scale.x = 0.5
            marker.scale.y = 0.5
            marker.scale.z = 0.5
            
            # Renk (Cam Göbeği - Cyan)
            marker.color.a = 1.0 # Opaklık
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 1.0
            
            marker_array.markers.append(marker)

            # Opsiyonel: Sıra numarasını gösteren yazı (TEXT)
            text_marker = Marker()
            text_marker.header.frame_id = "map"
            text_marker.ns = "mission_text"
            text_marker.id = 1000 + i
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = pose.pose.position.x
            text_marker.pose.position.y = pose.pose.position.y
            text_marker.pose.position.z = 0.8 # Topun üzerinde yazsın
            text_marker.scale.z = 0.4 # Yazı boyutu
            text_marker.color.a = 1.0
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.text = str(i)
            
            marker_array.markers.append(text_marker)

        self.marker_pub.publish(marker_array)
        self.get_logger().info("RViz markerları yayınlandı.")
    async def get_map_coordinates(self, lat, lon):
        """
        /fromLL servisine güvenli asenkron çağrı yapar.
        ROS Future ile FastAPI async yapısını barıştırmak için polling kullanır.
        """
        # 1. Servis aktif mi kontrol et
        if not self.fromll_client.service_is_ready():
            self.get_logger().error("/fromLL servisi bulunamadı! 'ros2 run robot_localization navsat_transform_node' çalışıyor mu?")
            return None, None

        # 2. İsteği Hazırla
        req = FromLL.Request()
        req.ll_point = GeoPoint()
        req.ll_point.latitude = float(lat)
        req.ll_point.longitude = float(lon)
        req.ll_point.altitude = 0.0

        # 3. İsteği gönder (call_async)
        future = self.fromll_client.call_async(req)

        # 4. KRİTİK: ROS işlemini asyncio içinde bekletme (Polling)
        while not future.done():
            await asyncio.sleep(0.02) # 20ms bekle ve tekrar kontrol et

        # 5. Sonucu al
        try:
            result = future.result()
            return result.map_point.x, result.map_point.y
        except Exception as e:
            self.get_logger().error(f"Servis çağrısı hatası: {e}")
            return None, None

    def _on_map_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._map_pose = (time.time(), msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    async def ic_hedef(self, ileri: float, sol: float, mod: str):
        """Robota gore goreli hedef (m): GPS gerekmez. mod PLANNER -> NavigateThroughPoses, DUZ -> FollowPath."""
        if self._map_pose is None or time.time() - self._map_pose[0] > 1.0:
            raise RuntimeError("map konumu yok (/odometry/global gelmiyor)")
        _, x, y, yaw = self._map_pose
        tx = x + ileri * math.cos(yaw) - sol * math.sin(yaw)
        ty = y + ileri * math.sin(yaw) + sol * math.cos(yaw)
        hyaw = math.atan2(ty - y, tx - x)
        self._yeni_gorev_hazirla(1, round(math.hypot(ileri, sol), 1))
        self.use_planner_mission = (mod != "DUZ")
        self._olay("gorev", {"ic_hedef": [ileri, sol], "mod": mod})
        self.get_logger().info(f"Ic hedef: ileri {ileri} m, sol {sol} m -> map ({tx:.2f}, {ty:.2f}), mod {mod}")
        if self.use_planner_mission:
            if not self._nav_client.wait_for_server(timeout_sec=2.0):
                raise RuntimeError("Nav2 (/navigate_through_poses) hazir degil")
            g = NavigateThroughPoses.Goal()
            g.poses = [self._make_pose(tx, ty, hyaw)]
            fut = self._nav_client.send_goal_async(g, feedback_callback=self._on_nav_fb)
        else:
            if not self._follow_client.wait_for_server(timeout_sec=2.0):
                raise RuntimeError("controller (/follow_path) hazir degil")
            path = self._build_straight_path([{'x': x, 'y': y}, {'x': tx, 'y': ty}])
            self.plan_pub.publish(path)
            g = FollowPath.Goal()
            g.path = path
            g.controller_id = 'FollowPath'
            g.goal_checker_id = 'goal_checker'
            fut = self._follow_client.send_goal_async(g, feedback_callback=self._on_follow_fb)
        while not fut.done():
            await asyncio.sleep(0.02)
        gh = fut.result()
        if not gh.accepted:
            self._mission_state = "MISSION_REJECTED"
            raise RuntimeError("Nav2 hedefi reddetti")
        self._current_goal_handle = gh
        self._mission_state = "MISSION_STARTED"
        gh.get_result_async().add_done_callback(lambda f, gh=gh: self._on_mission_result(f, gh))

    def _make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _build_wp_poses(self, map_points):
        """WP listesinden, her biri sonraki noktaya bakan PoseStamped listesi."""
        poses = []
        for i, pt in enumerate(map_points):
            yaw = 0.0
            if i < len(map_points) - 1:
                nxt = map_points[i + 1]
                yaw = math.atan2(nxt['y'] - pt['y'], nxt['x'] - pt['x'])
            elif i > 0:
                prv = map_points[i - 1]
                yaw = math.atan2(pt['y'] - prv['y'], pt['x'] - prv['x'])
            poses.append(self._make_pose(pt['x'], pt['y'], yaw))
        return poses

    def _build_straight_path(self, map_points, step=0.3):
        """
        WP'ler arasi BIREBIR duz cizgi: poligonu 'step' araliklarla enterpole eder.
        Planner yok -> hipotenus/replan sapmasi yok; RPP cizgiden sapinca
        cizgiye GERI DONER (asil istenen davranis).
        """
        path = NavPath()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for i in range(len(map_points) - 1):
            a, b = map_points[i], map_points[i + 1]
            seg_dx, seg_dy = b['x'] - a['x'], b['y'] - a['y']
            seg_len = math.hypot(seg_dx, seg_dy)
            if seg_len < 1e-6:
                continue
            yaw = math.atan2(seg_dy, seg_dx)
            n = max(1, int(seg_len / step))
            for k in range(n):
                f = k / n
                path.poses.append(self._make_pose(a['x'] + f * seg_dx,
                                                  a['y'] + f * seg_dy, yaw))
        # son nokta
        last = map_points[-1]
        prev = map_points[-2] if len(map_points) > 1 else last
        end_yaw = math.atan2(last['y'] - prev['y'], last['x'] - prev['x'])
        path.poses.append(self._make_pose(last['x'], last['y'], end_yaw))
        return path

    async def send_mission_latlon(self, waypoints: List[Dict[str, float]], mod: Optional[str] = None):
        """
        Waypoint listesini alır, dönüştürür ve göreve başlatır.
        use_planner_mission=True  -> NavigateThroughPoses (planner + BT)
        use_planner_mission=False -> FollowPath (duz cizgi, planner yok)
        """
        self._yeni_gorev_hazirla(len(waypoints))
        if mod in ("PLANNER", "DUZ"):
            self.use_planner_mission = (mod == "PLANNER")
        self._olay("gorev", {"basladi": len(waypoints), "mod": mod})
        self.get_logger().info(f"{len(waypoints)} noktalı görev hazırlanıyor "
                               f"(mod: {'PLANNER' if self.use_planner_mission else 'DUZ CIZGI'})...")

        # 1. Tüm noktaları map koordinatına dönüştür
        map_points = []
        for i, wp in enumerate(waypoints):
            lat = wp.get('lat')
            lon = wp.get('lon')
            map_x, map_y = await self.get_map_coordinates(lat, lon)
            self.get_logger().info(f"Dönüşüm Kontrolü: Giriş(Lat:{lat}, Lon:{lon}) -> Çıkış(X:{map_x}, Y:{map_y})")
            if map_x is not None:
                map_points.append({'x': map_x, 'y': map_y})

        if not map_points:
            raise RuntimeError("Hiçbir waypoint geçerli bir harita koordinatına dönüştürülemedi!")

        wp_poses = self._build_wp_poses(map_points)

        # RViz/logger markerlari (her iki modda da WP'ler yayinlanir)
        from types import SimpleNamespace
        self.publish_markers(SimpleNamespace(poses=wp_poses))

        if self.use_planner_mission:
            # ============ ESKI MOD: NavigateThroughPoses ============
            if not self._nav_client.wait_for_server(timeout_sec=2.0):
                self.get_logger().error("Nav2 Action Server (/navigate_through_poses) bulunamadı!")
                raise RuntimeError("Nav2 sistemi hazır değil. (Simülasyon veya Robot açık mı?)")

            goal_msg = NavigateThroughPoses.Goal()
            goal_msg.poses = wp_poses
            self.get_logger().info(f"Nav2'ye {len(wp_poses)} noktalı görev gönderiliyor (planner)...")
            send_goal_future = self._nav_client.send_goal_async(goal_msg, feedback_callback=self._on_nav_fb)
        else:
            # ============ YENI MOD: FollowPath (duz cizgi) ============
            if not self._follow_client.wait_for_server(timeout_sec=2.0):
                self.get_logger().error("FollowPath Action Server (/follow_path) bulunamadı!")
                raise RuntimeError("Controller server hazır değil. (Robot açık mı?)")

            # Robotun mevcut konumunu yolun basina ekle (GPS'ten cevir);
            # olmazsa yol ilk WP'den baslar (RPP en yakin noktadan devam eder).
            pts = list(map_points)
            if self._lat and self._lon:
                rx, ry = await self.get_map_coordinates(self._lat, self._lon)
                if rx is not None:
                    pts.insert(0, {'x': rx, 'y': ry})

            path = self._build_straight_path(pts)
            self.plan_pub.publish(path)   # webui + logger icin
            goal_msg = FollowPath.Goal()
            goal_msg.path = path
            goal_msg.controller_id = 'FollowPath'
            goal_msg.goal_checker_id = 'goal_checker'
            self.get_logger().info(
                f"Controller'a {len(path.poses)} noktalı DUZ CIZGI yolu gönderiliyor...")
            send_goal_future = self._follow_client.send_goal_async(goal_msg, feedback_callback=self._on_follow_fb)

        while not send_goal_future.done():
            await asyncio.sleep(0.02)

        # Sonucu İşle
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Görev reddedildi!')
            self._mission_state = "MISSION_REJECTED"
            return

        self.get_logger().info('Görev kabul edildi, robot harekete başlıyor.')
        self._current_goal_handle = goal_handle
        self._mission_state = "MISSION_STARTED"
        goal_handle.get_result_async().add_done_callback(lambda f, gh=goal_handle: self._on_mission_result(f, gh))

    def _on_nav_fb(self, fb):
        f = fb.feedback
        self._mission_fb.update({"kalan_nokta": int(f.number_of_poses_remaining),
                                 "kalan_m": round(float(f.distance_remaining), 1),
                                 "kurtarma": int(f.number_of_recoveries)})

    def _on_follow_fb(self, fb):
        f = fb.feedback
        self._mission_fb.update({"kalan_m": round(float(f.distance_to_goal), 1), "hiz": round(float(f.speed), 2)})

    def _on_mission_result(self, future, gh=None):
        try:
            st = future.result().status
        except Exception:
            st = -1
        ad = {4: "TAMAMLANDI", 5: "IPTAL", 6: "BASARISIZ"}.get(st, f"DURUM_{st}")
        if gh is not None and self._current_goal_handle is not None and gh is not self._current_goal_handle:
            self._olay("gorev", {"eski_gorev_sonucu": ad})
            return  # yerini yeni goreve birakmis eski gorev
        if self._stopped:
            self._olay("gorev", {"sonuc": ad, "stop": True})
            return  # STOP durumu/ozeti korunur
        self._mission_fb["sonuc"] = ad
        self._current_path_ll = []
        if ad == "TAMAMLANDI":
            self._mission_fb["kalan_nokta"] = 0
        self._mission_state = "MISSION_" + ad
        self._current_goal_handle = None
        self._olay("gorev", {"sonuc": ad})
        self.get_logger().info(f"Gorev sonucu: {ad}")

    def _mission_accepted_callback(self, future):
        """Nav2 görevi kabul etti mi etmedi mi burada anlarız ve Handle'ı saklarız."""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error('Görev Nav2 tarafından reddedildi!')
            self._mission_state = "MISSION_REJECTED"
            return

        self.get_logger().info('Görev kabul edildi, robot harekete başlıyor.')
        # --- KRİTİK NOKTA: Handle'ı saklıyoruz ---
        self._current_goal_handle = goal_handle

    async def cancel_mission(self):
        self.get_logger().warn("İptal isteği alındı...")

        # 1. Aktif bir görev var mı kontrol et
        if self._current_goal_handle is None:
            self.get_logger().info("İptal edilecek aktif bir görev yok.")
            self._mission_state = "IDLE"
            return

        # 2. İptal isteğini Nav2'ye gönder
        self.get_logger().info("Nav2'ye iptal sinyali gönderiliyor...")
        gh = self._current_goal_handle
        future = gh.cancel_goal_async()
        
        # İptal sonucunu beklemek için callback ekleyebiliriz (opsiyonel)
        future.add_done_callback(lambda f, gh=gh: self._cancel_done_callback(f, gh))
        
        self._mission_state = "CANCELLING..."

    def _cancel_done_callback(self, future, gh=None):
        """İptal işlemi tamamlandığında çalışır"""
        if gh is not None and gh is not self._current_goal_handle:
            return  # bu arada yeni gorev baslamis
        self.get_logger().info("Görev başarıyla iptal edildi.")
        self._mission_state = "MISSION_CANCELLED"
        self._mission_fb["sonuc"] = "IPTAL"
        self._current_path_ll = []
        self._current_goal_handle = None

    def publish_cmd_vel_joy(self, linear_x: float, angular_z_deg: float):
        """Joystick hedefini ayarla (deg/s -> rad/s). Yayini _joy_ramp_cb rampali yapar."""
        lin = max(-self.joy_max_linear, min(self.joy_max_linear, float(linear_x)))
        self._joy_target = (lin, float(angular_z_deg) * math.pi / 180.0)
        self._joy_last_input = time.monotonic()
        self._joy_active = True

    @staticmethod
    def _step(cur: float, target: float, up: float, down: float, dt: float) -> float:
        """cur'u target'a dogru tasir; buyuklugu artarken 'up', azalirken/yon degistirirken 'down' ivmesi."""
        rate = up if (abs(target) > abs(cur) and cur * target >= 0) else down
        d = target - cur
        lim = rate * dt
        return target if abs(d) <= lim else cur + lim * (1 if d > 0 else -1)

    def _joy_ramp_cb(self):
        if not self._joy_active:
            return
        if time.monotonic() - self._joy_last_input > 0.5:   # baglanti/arayuz koparsa yumusak dur
            self._joy_target = (0.0, 0.0)
        dt = 0.05
        lin = self._step(self._joy_current[0], self._joy_target[0], self.joy_accel, self.joy_decel, dt)
        ang = self._step(self._joy_current[1], self._joy_target[1], self.joy_ang_accel, self.joy_ang_accel * 1.5, dt)
        self._joy_current = (lin, ang)
        msg = Twist()
        msg.linear.x = lin
        msg.angular.z = ang
        self.cmd_vel_joy_pub.publish(msg)
        if lin == 0.0 and ang == 0.0 and self._joy_target == (0.0, 0.0):
            self._joy_active = False   # yayini kes: twist_mux 0.5 s sonra kontrolu Nav2'ye birakir

ros_node: Optional[WebBridgeNode] = None
ros_spin_task: Optional[asyncio.Task] = None


@app.on_event("startup")
async def on_startup():
    global ros_node, ros_spin_task
    rclpy.init(args=None)
    ros_node = WebBridgeNode()
    ros_node._loop = asyncio.get_running_loop()

    # ROS ayri is parcaciginda doner (2026-12-07). Eskiden asyncio dongusunde her 10 ms'de
    # TEK geri cagri isleniyordu: /oak/scan 15 Hz yerine 6 Hz geliyor, bos spin_once
    # web dongusunu 100 ms'ye kadar bloke ediyordu (STOP istekleri dahil).
    import threading
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    ex.add_node(ros_node)

    def spin():
        try:
            ex.spin()
        except Exception as e:  # kapanista
            print(f"ROS spin bitti: {e}")

    ros_spin_task = threading.Thread(target=spin, name="ros_spin", daemon=True)
    ros_spin_task.start()
    ros_node._executor = ex


@app.on_event("shutdown")
async def on_shutdown():
    global ros_node, ros_spin_task
    if ros_node and getattr(ros_node, "_executor", None):
        ros_node._executor.shutdown(timeout_sec=1.0)
    if ros_spin_task:
        ros_spin_task.join(timeout=2.0)
    if ros_node:
        ros_node.destroy_node()
    rclpy.shutdown()


def _image_to_jpeg(msg) -> Optional[bytes]:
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
        dmm = np.clip(d, 0, 5000).astype(np.float32)  # 0-5 m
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
    if kind not in ("rgb", "depth"):
        return {"error": "kind must be rgb or depth"}

    async def gen():
        last = None
        while True:
            item = ros_node._cam.get(kind) if ros_node else None
            if item and item[1] != last:
                last = item[1]
                jpg = await asyncio.get_event_loop().run_in_executor(None, _image_to_jpeg, item[0])
                if jpg:
                    yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
            await asyncio.sleep(0.1)  # max 10 fps

    return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.get("/api/camera/status")
async def camera_status():
    now = time.time()
    return {k: round(now - v[1], 1) for k, v in (ros_node._cam.items() if ros_node else [])}


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    try:
        while True:
            await asyncio.sleep(0.1)  # 10 Hz
            await ws.send_json(ros_node.telemetry())
    except Exception:
        pass


@app.websocket("/ws_lidar")
async def ws_lidar_endpoint(ws: WebSocket):
    await ws.accept()
    ros_node.lidar_client_add()

    async def rx_config():
        # Istemciden canli filtre ayari: {"z_min": ..., "z_max": ...}
        # (zemin donusu filtresi; sensor yerde/montajda farkli deger ister)
        while True:
            data = await ws.receive_json()
            if "z_min" in data:
                ros_node._lidar_z_min = float(data["z_min"])
            if "z_max" in data:
                ros_node._lidar_z_max = float(data["z_max"])

    rx_task = asyncio.get_event_loop().create_task(rx_config())
    try:
        while True:
            await asyncio.sleep(0.2)  # 5 Hz
            age = (time.time() - ros_node._lidar_ts) if ros_node._lidar_ts else None
            ranges, source = ros_node._lidar_scan, "lidar"
            bins = ros_node._lidar_bins
            if age is None or age > 2.0:
                oak = ros_node.oak_scan()
                if oak is not None:
                    ranges, source = oak, "oak"
                    bins = len(oak)
                    age = time.time() - ros_node._oak_scan_ts
            await ws.send_json({
                "source": source,
                "ranges": ranges,
                "bins": bins,
                "min_range": ros_node._lidar_min_range,
                "max_range": ros_node._lidar_max_range,
                "z_min": ros_node._lidar_z_min,
                "z_max": ros_node._lidar_z_max,
                "age_s": round(age, 2) if age is not None else None,
            })
    except Exception:
        pass
    finally:
        rx_task.cancel()
        ros_node.lidar_client_remove()


@app.post("/api/stop")
async def api_stop(payload: Optional[Dict[str, Any]] = None):
    # Varsayilan: STOP (idempotent). Yalnizca {"islem": "devam"} STOP'u kaldirir.
    if (payload or {}).get("islem") == "devam":
        ros_node.resume_stop()
        return {"ok": True, "state": "resumed"}
    ros_node.emergency_stop()
    return {"ok": True, "state": "stopped"}


@app.post("/api/mission")
async def api_mission(payload: Dict[str, Any]):
    wps = payload.get("waypoints", [])
    if not isinstance(wps, list) or len(wps) == 0:
        return {"ok": False, "error": "No waypoints provided."}
    try:
        await ros_node.send_mission_latlon(wps, payload.get("mod"))
    except Exception as e:
        return {"ok": False, "error": str(e)}
    return {"ok": True}


@app.post("/api/ic_hedef")
async def api_ic_hedef(payload: Dict[str, Any]):
    try:
        ileri = float(payload.get("ileri", 0.0))
        sol = float(payload.get("sol", 0.0))
        if not (0.0 < math.hypot(ileri, sol) <= 15.0):
            return {"ok": False, "error": "mesafe 0-15 m olmali"}
        await ros_node.ic_hedef(ileri, sol, payload.get("mod", "DUZ"))
        return {"ok": True}
    except Exception as e:
        return {"ok": False, "error": str(e)}


@app.post("/api/kayit")
async def api_kayit(payload: Dict[str, Any]):
    if payload.get("acik"):
        return ros_node.kayit_baslat()
    return await asyncio.get_event_loop().run_in_executor(None, ros_node.kayit_durdur)


@app.post("/api/cancel")
async def api_cancel():
    await ros_node.cancel_mission()
    return {"ok": True}


@app.post("/api/clear_trace")
async def api_clear_trace():
    if ros_node:
        ros_node.clear_trace()
    return {"ok": True}


@app.post("/api/telefon_surus")
async def api_telefon_surus(payload: Dict[str, Any]):
    if ros_node._telefon_durum() is None and payload.get("acik"):
        return {"ok": False, "error": "telefon pilotu calismiyor"}
    ros_node.set_telefon_surus(bool(payload.get("acik", False)))
    return {"ok": True}


@app.post("/api/cmd_vel_joy")
async def api_cmd_vel_joy(payload: Dict[str, Any]):
    linear = float(payload.get("linear", 0.0))
    angular = float(payload.get("angular", 0.0))
    # Auto-cancel any active Nav2 mission when manual input is sent
    if ros_node._current_goal_handle is not None:
        await ros_node.cancel_mission()
    ros_node.publish_cmd_vel_joy(linear, angular)
    return {"ok": True}