"""MK-mini ESP32 yardimcisi (2026-12-16).

- Acilista sinyal (varsayilan 4 = otomatik), park lambasi ve vites komutunu ESP'ye gonderir.
- Istenen isik/vites durumunu tutar: baska biri (web paneli) mkmini/turn_signal vb. yayinlarsa
  onu benimser. ESP yeniden baglaninca (agent/USB kopmasi) son durumu hemen, ayrica her
  resend_s saniyede bir tekrar gonderir (sonradan acilan web paneli de istenen modu gorsun).
- stop_to_estop: /cmd_vel_stop (web STOP, 10 Hz sifir hiz) gelirken mkmini/estop=true tutar;
  STOP kalkinca (stop_release_s boyunca mesaj yok) mkmini/estop=false gonderir.

- Kopru bekcisi (2026-12-26): /cmd_vel_out akarken ESP komut almiyorsa (2 s) micro-ROS ajanini yeniden baslatir
  (tools/rover_yardimci.py uzerinden) ve /kopru_durumu yayinlar (panel uyarisi).

Kumanda her zaman onceliklidir (SWA yukari = kontrol kumandada); bu dugum onu degistirmez.
"""
import collections
import json
import threading
import urllib.request

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String, UInt8


class KopruBekcisi:
    """Komut gonderiliyor ama ESP almiyor mu? bak() 'yeniden' derse ajan yeniden baslatilmali."""

    def __init__(self, sure=2.0, ara=30.0, en_cok=3):
        self.sure, self.ara, self.en_cok = sure, ara, en_cok
        self.kom, self.st, self.st_t = collections.deque(), {}, -1e9
        self.bas, self.son, self.deneme, self.kopuk = None, -1e9, 0, False

    def komut(self, t, v):
        self.kom.append((t, abs(v)))

    def durum(self, t, j):
        self.st, self.st_t = j, t

    def bak(self, t):
        while self.kom and t - self.kom[0][0] > 1.0:
            self.kom.popleft()
        if len(self.kom) < 5:                              # komut yok: karar verilemez
            self.bas = None
            return None
        sessiz = t - self.st_t > 1.5                       # ESP'den hic haber yok: daha uzun beklenir (ajan aciliyor olabilir)
        c = self.st.get('cmd', {})
        # ESP acildigindan beri hic komut almadiysa 'timeout' 0 kalir: otonomda hiz istenirken uyguladigi hiz hep 0'dir
        hic = (c.get('timeout') == 0 and self.st.get('mode') == 0 and c.get('v') == 0 and min(v for _, v in self.kom) > 0.3
               and not any(self.st.get('stop', {}).values()) and self.st.get('fault', {}).get('level', 0) == 0)
        if not sessiz and c.get('timeout') != 1 and not hic:
            self.bas = None
            if self.kopuk:
                self.kopuk, self.deneme = False, 0
                return 'duzeldi'
            return None
        if self.bas is None:
            self.bas = t
        if t - self.bas < (5.0 if sessiz else self.sure) or t - self.son < self.ara or self.deneme >= self.en_cok:
            return None
        self.kopuk, self.son, self.deneme, self.bas = True, t, self.deneme + 1, None
        return 'yeniden'


class MkminiAux(Node):
    def __init__(self):
        super().__init__('mkmini_aux')
        p = self.declare_parameter
        self.signal = int(p('turn_signal', 4).value)
        self.clearance = bool(p('clearance_light', False).value)
        self.gear = int(p('gear', 0).value)
        self.stop_to_estop = bool(p('stop_to_estop', True).value)
        self.stop_release_s = float(p('stop_release_s', 1.0).value)
        self.resend_s = float(p('resend_s', 2.0).value)
        self.last_send = 0.0

        self.signal_pub = self.create_publisher(UInt8, 'mkmini/turn_signal', 10)
        self.clear_pub = self.create_publisher(Bool, 'mkmini/clearance_light', 10)
        self.gear_pub = self.create_publisher(UInt8, 'mkmini/gear_cmd', 10)
        self.estop_pub = self.create_publisher(Bool, 'mkmini/estop', 10)

        # Baskasinin (web) komutlarini izle; kendi yayinlarimiz da gelir, zarari yok
        self.create_subscription(UInt8, 'mkmini/turn_signal', self.on_signal, 10)
        self.create_subscription(Bool, 'mkmini/clearance_light', self.on_clearance, 10)
        self.create_subscription(UInt8, 'mkmini/gear_cmd', self.on_gear, 10)
        self.create_subscription(Bool, 'mkmini/estop', self.on_estop, 10)
        if self.stop_to_estop:
            self.create_subscription(Twist, '/cmd_vel_stop', self.on_stop, 10)

        self.estop = False          # istenen yazilim acil stopu
        self.last_stop = None       # son /cmd_vel_stop zamani
        self.stop_active = False
        self.esp_seen = False
        self.bekci = KopruBekcisi()
        self.kopru_pub = self.create_publisher(String, '/kopru_durumu', 5)
        self.create_subscription(Twist, '/cmd_vel_out', lambda m: self.bekci.komut(self.now(), m.linear.x), 10)
        self.create_subscription(String, '/mkmini/status', self.on_status, qos_profile_sensor_data)
        self.create_timer(0.2, self.tick)
        self.create_timer(0.25, self.kopru)
        self.create_timer(1.0, self.kopru_yay)
        self.get_logger().info(
            f'sinyal={self.signal} park={self.clearance} vites={self.gear} stop_to_estop={self.stop_to_estop}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, m):
        try:
            self.bekci.durum(self.now(), json.loads(m.data))
        except ValueError:
            pass

    def kopru(self):
        s = self.bekci.bak(self.now())
        if s == 'yeniden':
            self.get_logger().error(f'KOPRU KOPUK: komut gonderiliyor, ESP almiyor -> ajan yeniden baslatiliyor ({self.bekci.deneme}. deneme)')
            threading.Thread(target=self.ajan_yenile, daemon=True).start()
        elif s == 'duzeldi':
            self.get_logger().info('kopru duzeldi: ESP komut aliyor')
        if s:
            self.kopru_yay()

    def kopru_yay(self):
        self.kopru_pub.publish(String(data=json.dumps({'kopuk': self.bekci.kopuk, 'deneme': self.bekci.deneme})))

    def ajan_yenile(self):
        try:
            r = urllib.request.Request('http://127.0.0.1:8011/birim/1_microros', data=b'{}', headers={'X-Rover': '1'}, method='POST')
            urllib.request.urlopen(r, timeout=6).read()
        except OSError as e:
            self.get_logger().error(f'ajan yeniden baslatilamadi: {e}')

    def on_signal(self, m):
        self.signal = m.data

    def on_clearance(self, m):
        self.clearance = m.data

    def on_gear(self, m):
        self.gear = m.data

    def on_estop(self, m):
        self.estop = m.data

    def on_stop(self, _):
        self.last_stop = self.now()
        if not self.stop_active:
            self.stop_active = True
            self.get_logger().warn('STOP -> mkmini/estop true')
            self.estop = True
            self.estop_pub.publish(Bool(data=True))

    def send_all(self):
        self.last_send = self.now()
        self.signal_pub.publish(UInt8(data=self.signal))
        self.clear_pub.publish(Bool(data=self.clearance))
        self.gear_pub.publish(UInt8(data=self.gear))
        self.estop_pub.publish(Bool(data=self.estop))

    def tick(self):
        # ESP baglandi mi? (firmware dugum adi: mkmini_base)
        esp = 'mkmini_base' in self.get_node_names()
        if esp and not self.esp_seen:
            self.get_logger().info('ESP bagli: isik/vites/acil stop durumu gonderiliyor')
            self.send_all()
        elif esp and self.now() - self.last_send > self.resend_s:
            self.send_all()
        elif not esp and self.esp_seen:
            self.get_logger().warn('ESP baglantisi yok (micro-ROS agent?)')
        self.esp_seen = esp

        if self.stop_active and self.now() - self.last_stop > self.stop_release_s:
            self.stop_active = False
            self.estop = False
            self.get_logger().info('STOP kalkti -> mkmini/estop false')
            self.estop_pub.publish(Bool(data=False))
        elif self.stop_active:
            self.estop_pub.publish(Bool(data=True))  # ESP arada yeniden baglanirsa da tutsun


def main():
    rclpy.init()
    node = MkminiAux()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
