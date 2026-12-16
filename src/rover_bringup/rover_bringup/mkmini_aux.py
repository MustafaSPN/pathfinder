"""MK-mini ESP32 yardimcisi (2026-12-16).

- Acilista sinyal (varsayilan 4 = otomatik), park lambasi ve vites komutunu ESP'ye gonderir.
- Istenen isik/vites durumunu tutar: baska biri (web paneli) mkmini/turn_signal vb. yayinlarsa
  onu benimser. ESP yeniden baglaninca (agent/USB kopmasi) son durumu hemen, ayrica her
  resend_s saniyede bir tekrar gonderir (sonradan acilan web paneli de istenen modu gorsun).
- stop_to_estop: /cmd_vel_stop (web STOP, 10 Hz sifir hiz) gelirken mkmini/estop=true tutar;
  STOP kalkinca (stop_release_s boyunca mesaj yok) mkmini/estop=false gonderir.

Kumanda her zaman onceliklidir (SWA yukari = kontrol kumandada); bu dugum onu degistirmez.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8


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
        self.create_timer(0.2, self.tick)
        self.get_logger().info(
            f'sinyal={self.signal} park={self.clearance} vites={self.gear} stop_to_estop={self.stop_to_estop}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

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
