"""telefon_pilot.py - Telefon kokpitinin kararlarini robota uygular.

Telefon (UDP 5005, Pi'nin "pathfinder" Wi-Fi agi uzerinden) her karede yollar:
    karar         SUR | DUR | IPTAL | BEKLE
    rota_egrilik  secilen yerel rotanin egriligi (1/m, sag +)   (sadece SUR iken)
    neden, nesneler, zemin_orani, t_kare, t_gonder ...

Bu dugum:
  * Web arayuzunden verilen hedefi (/plan'in son noktasi) robota gore (ileri, sag) hesaplayip
    telefona yollar (UDP 5006, 5 Hz; hedef yoksa da Pi'nin canli oldugu ve izin durumu gider).
  * Telefon surusu yalnizca web'den acilinca (/telefon/surus_izni = True) VE haritada hedef varken baslar.
    Acildigi anda Nav2 hedefleri iptal edilir (pilot cokerse Nav2 alttan surmesin diye).
    Tum komutlar /cmd_vel_telefon'a gider (twist_mux onceligi 15):
        SUR                       -> v = hiz / (1 + 2|k|), w = -v * k
        DUR / BEKLE / veri kesik  -> sifir (Nav2'yi bastirir; joystick yine gecer)
        IPTAL / hedefe 1 m kala   -> 2 s sifir, telefon surusu kapanir
    Oncelik: web STOP (/cmd_vel_stop, 100) > joystick/WASD (20) > telefon (15) > Nav2 (10).
    Pilot /cmd_vel_stop'a hic yazmaz; acil durdurma yalnizca web STOP'undadir.
  * Durumu /telefon/pilot (JSON) olarak yayinlar; web arayuzu bunu gosterir.

    source /opt/ros/humble/setup.bash
    python3 telefon_pilot.py [--hiz 0.4] [--kamera-x 0.3]
"""
import argparse
import json
import math
import socket
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

PORT_AL = 5005
PORT_GONDER = 5006
ZAMAN_ASIMI = 0.5
VARIS_M = 1.0


class TelefonPilot(Node):
    def __init__(self, hiz: float, kamera_x: float):
        super().__init__("telefon_pilot")
        self.hiz = hiz
        self.kamera_x = kamera_x      # kameranin base_link'e gore ileri konumu (m)

        self.p_durum = self.create_publisher(String, "/telefon/durum", 10)
        self.p_pilot = self.create_publisher(String, "/telefon/pilot", 10)
        self.p_zemin = self.create_publisher(Float32, "/telefon/zemin_orani", 10)
        self.p_nesne = self.create_publisher(String, "/telefon/nesneler", 10)
        self.p_cmd = self.create_publisher(Twist, "/cmd_vel_telefon", 10)
        self.create_subscription(Path, "/plan", self.plan_al, 10)
        self.create_subscription(Bool, "/telefon/surus_izni", self.izin_al, 10)

        self.tf = Buffer()
        self.tf_dinle = TransformListener(self.tf, self)
        self.iptaller = [self.create_client(CancelGoal, f"/{a}/_action/cancel_goal")
                         for a in ("follow_path", "navigate_through_poses", "navigate_to_pose")]

        self.soket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.soket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.soket.bind(("", PORT_AL))
        self.soket.setblocking(False)
        self.gonder = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.izin = False
        self.telefon = None           # son mesajin geldigi adres
        self.son_alim = 0.0
        self.son = {}
        self.hedef = None             # (x, y) map
        self.gorev = ""
        self.hedef_mesafe = None
        self.stop_bitis = 0.0
        self.olay = ""                # son onemli olay (arayuzde gosterilir)
        self.adet = 0
        self.hz = 0.0

        self.create_timer(0.005, self.oku)
        self.create_timer(0.1, self.dongu)
        self.create_timer(0.2, self.hedef_gonder)
        self.create_timer(2.0, self.olc)
        self.get_logger().info(f"UDP {PORT_AL} dinleniyor; telefon surusu KAPALI (web arayuzunden acilir)")

    # ------------------------------------------------------------ girdiler

    def izin_al(self, m: Bool):
        if m.data == self.izin:
            return
        if m.data and self.hedef is None:
            self.olay = "hedef yok: önce haritadan hedef ver"
            self.get_logger().warn(self.olay)
            return
        self.izin = m.data
        if m.data:
            self.nav2_iptal()                 # surusu telefon devralir; Nav2 alttan surmesin
            self.olay = "telefon sürüşü açıldı"
        else:
            self.olay = "telefon sürüşü kapatıldı"
            self.p_cmd.publish(Twist())
        self.get_logger().warn(self.olay)

    def plan_al(self, msg: Path):
        if not msg.poses or msg.header.frame_id not in ("map", ""):
            return
        p = msg.poses[-1].pose.position
        gorev = f"{p.x:.1f},{p.y:.1f}"
        if gorev != self.gorev:
            self.get_logger().info(f"yeni hedef (map): {gorev}")
        self.hedef, self.gorev = (p.x, p.y), gorev

    def robot_map(self):
        try:
            t = self.tf.lookup_transform("map", "base_link", Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def hedef_gonder(self):
        """Telefona: Pi canli, surus izni, varsa hedefin robota gore konumu (ileri, sag)."""
        mesaj = {"gorev": self.gorev, "izin": self.izin}
        r = self.robot_map() if self.hedef is not None else None
        if r is None:
            self.hedef_mesafe = None
        else:
            x, y, yaw = r
            dx, dy = self.hedef[0] - x, self.hedef[1] - y
            self.hedef_mesafe = math.hypot(dx, dy)
            mesaj["hedef_ileri"] = math.cos(yaw) * dx + math.sin(yaw) * dy - self.kamera_x
            mesaj["hedef_yanal"] = math.sin(yaw) * dx - math.cos(yaw) * dy     # sag +
        if self.telefon is not None:
            self.gonder.sendto(json.dumps(mesaj).encode(), (self.telefon, PORT_GONDER))

    def oku(self):
        while True:
            try:
                veri, adres = self.soket.recvfrom(65535)
            except BlockingIOError:
                return
            try:
                m = json.loads(veri)
            except ValueError:
                continue
            self.telefon = adres[0]
            self.son_alim = time.monotonic()
            self.adet += 1
            if m.get("karar") != self.son.get("karar"):
                self.get_logger().info(f"telefon karari: {m.get('karar')}  {m.get('neden', '')}")
            self.son = m
            self.p_durum.publish(String(data=m.get("durum", "BEKLE")))
            self.p_zemin.publish(Float32(data=float(m.get("zemin_orani", 0.0))))
            self.p_nesne.publish(String(data=json.dumps(m.get("nesneler", []), ensure_ascii=False)))

    # ------------------------------------------------------------ surus

    def nav2_iptal(self):
        for c in self.iptaller:
            if c.service_is_ready():
                c.call_async(CancelGoal.Request())        # bos istek = tum hedefleri iptal

    def surusu_bitir(self, neden):
        self.nav2_iptal()
        self.izin = False
        self.olay = neden
        self.get_logger().error(f"TELEFON SURUSU BITTI: {neden}")

    def dongu(self):
        simdi = time.monotonic()
        kopuk = not self.son_alim or simdi - self.son_alim > ZAMAN_ASIMI
        karar = "KOPUK" if kopuk else self.son.get("karar", "BEKLE")
        komut = Twist()
        if self.izin:
            if self.hedef_mesafe is not None and self.hedef_mesafe < VARIS_M:
                self.surusu_bitir("hedefe varıldı")
                self.hedef, self.gorev = None, ""
                self.stop_bitis = simdi + 2.0
            elif karar == "IPTAL":
                self.surusu_bitir(f"telefon STOP: {self.son.get('neden', '')}")
                self.stop_bitis = simdi + 2.0
            elif karar == "SUR" and self.hedef_mesafe is not None:
                k = float(self.son.get("rota_egrilik", 0.0))
                v = self.hiz / (1 + 2 * abs(k))
                komut.linear.x = v
                komut.angular.z = -v * k            # telefonda sag +, ROS'ta sola donus +
            # DUR / BEKLE / KOPUK / konum yok: komut sifir kalir (Nav2'yi bastirir, joystick gecer)
            self.p_cmd.publish(komut)
        elif simdi < self.stop_bitis:
            self.p_cmd.publish(komut)
        self.p_pilot.publish(String(data=json.dumps({
            "izin": self.izin,
            "karar": karar,
            "neden": self.son.get("neden", "") if not kopuk else "telefondan veri yok",
            "telefon": self.telefon,
            "hz": round(self.hz, 1),
            "gecikme_ms": (self.son.get("t_gonder", 0) - self.son.get("t_kare", 0)) if not kopuk else None,
            "hedef_m": round(self.hedef_mesafe, 1) if self.hedef_mesafe is not None else None,
            "v": round(komut.linear.x, 2),
            "w": round(komut.angular.z, 2),
            "olay": self.olay,
        }, ensure_ascii=False)))

    def olc(self):
        self.hz, self.adet = self.adet / 2.0, 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hiz", type=float, default=0.4, help="telefon surusunde azami hiz (m/s)")
    ap.add_argument("--kamera-x", type=float, default=0.3, help="kameranin base_link onundeki mesafesi (m)")
    a = ap.parse_args()
    rclpy.init()
    dugum = TelefonPilot(a.hiz, a.kamera_x)
    try:
        rclpy.spin(dugum)
    except KeyboardInterrupt:
        pass
    finally:
        dugum.p_cmd.publish(Twist())
        dugum.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
