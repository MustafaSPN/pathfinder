#!/usr/bin/env python3
"""
Manuel surus sirasinda rota kaydedici.

/fix (NavSatFix) dinler, her N saniyede bir mevcut konumu "lat,lon" olarak yazar.
Cikti formati web arayuzundeki waypoint kutusuyla birebir ayni -> dosyayi
oldugu gibi yapistirip gorev gonderilebilir.

Kullanim (container icinde, rover sistemi calisirken):
    python3 ~/ros2_ws/tools/record_route.py                 # 2 sn, routes/route_<tarih>.txt
    python3 ~/ros2_ws/tools/record_route.py -i 1 -o yol.txt
Durdurmak icin Ctrl+C. Her nokta aninda diske yazilir (cokme/elektrik kesilmesinde
o ana kadarki rota kaybolmaz).
"""
import argparse
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

STATUS_NAMES = {-1: "NO_FIX", 0: "FIX", 1: "SBAS", 2: "GBAS/RTK"}


class RouteRecorder(Node):
    def __init__(self, out_path: Path, interval: float, topic: str):
        super().__init__("route_recorder")
        self.out_path = out_path
        self.interval = interval
        self.latest = None
        self.latest_ts = 0.0
        self.count = 0

        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self.f = open(self.out_path, "w")

        self.create_subscription(NavSatFix, topic, self._on_fix, 10)
        self.create_timer(interval, self._on_timer)
        self.get_logger().info(f"Kayit basladi: {self.out_path} ({interval} sn aralik, topic {topic})")
        self.get_logger().info("Durdurmak icin Ctrl+C")

    def _on_fix(self, msg: NavSatFix):
        if msg.status.status < 0 or not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        self.latest = msg
        self.latest_ts = time.monotonic()

    def _on_timer(self):
        if self.latest is None:
            self.get_logger().warn("GPS fix bekleniyor...", throttle_duration_sec=5.0)
            return
        age = time.monotonic() - self.latest_ts
        if age > self.interval:
            self.get_logger().warn(f"GPS verisi eski ({age:.1f} sn), nokta atlandi")
            return

        lat, lon = self.latest.latitude, self.latest.longitude
        self.f.write(f"{lat:.8f},{lon:.8f}\n")
        self.f.flush()
        self.count += 1
        status = STATUS_NAMES.get(self.latest.status.status, str(self.latest.status.status))
        self.get_logger().info(f"#{self.count}  {lat:.8f},{lon:.8f}  [{status}]")

    def close(self):
        self.f.close()


def main():
    ap = argparse.ArgumentParser(description="Manuel surusten lat,lon rota kaydi")
    ap.add_argument("-i", "--interval", type=float, default=2.0, help="kayit araligi (sn), varsayilan 2")
    ap.add_argument("-o", "--output", type=str, default=None, help="cikti .txt dosyasi")
    ap.add_argument("-t", "--topic", type=str, default="/fix", help="NavSatFix topic, varsayilan /fix")
    args = ap.parse_args()

    if args.output:
        out = Path(args.output).expanduser()
    else:
        out = Path(__file__).resolve().parent.parent / "routes" / f"route_{datetime.now():%Y%m%d_%H%M%S}.txt"

    rclpy.init()
    node = RouteRecorder(out, args.interval, args.topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        print(f"\n{node.count} nokta kaydedildi -> {out}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
