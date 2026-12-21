#!/usr/bin/env python3
"""Besleme kaydi (2026-12-21): Pi giris voltaji + arac bataryasi. /guc_durumu (JSON, 1 Hz) hep yayinlanir,
kayitlar/guc/*.csv yalniz panelden acilinca yazilir (/guc_kayit_ac). Pi yeniden acilinca kayit kapali baslar.

Pi 5'in guc yongasi (PMIC) 5 V girisini olcer; vcgencmd pmic_read_adc'nin kullandigi /dev/vcio cagrisiyla okunur.
Kayitta saniyede 10 (yoksa 2) ornek alinir, her saniyenin en dusuk / ortalama / en yuksek degeri yazilir ve diske zorlanir: Pi aniden
kapansa da son saniyeler kalir. Pi ~4.63 V altinda dusuk voltaj uyarisi verir.
"""
import csv
import fcntl
import json
import os
import re
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String

KLASOR = '/root/ros2_ws/kayitlar/guc'
ISARET = os.path.join(KLASOR, '.acik')     # acilis kimligi + dosya: dugum cokup yeniden baslarsa kayit surer
SUTUN = ['saat', 'epoch', 'acilis_s', 'pi_v_min', 'pi_v_ort', 'pi_v_max', 'ornek', 'islemci_a', 'dusuk_voltaj_simdi',
         'dusuk_voltaj_oldu', 'batarya_v_min', 'batarya_v', 'batarya_a', 'batarya_soc', 'hiz', 'mod', 'yuk', 'sicaklik']


def vcgencmd(komut):
    b = bytearray(1052)
    struct.pack_into('<7I', b, 0, len(b), 0, 0x00030080, 1024, 0, 0, 0)
    b[24:24 + len(komut)] = komut.encode()
    with open('/dev/vcio', 'rb') as f:
        fcntl.ioctl(f, 0xC0086400, b, True)
    return b[24:].split(b'\0')[0].decode()


def olc(kanal):
    return float(re.search(r'=([\d.]+)', vcgencmd('pmic_read_adc ' + kanal)).group(1))


class GucKayit(Node):
    def __init__(self):
        super().__init__('guc_kayit')
        self.kilit = threading.Lock()
        self.ornek, self.bat_v = [], []
        self.bat = self.arac = None
        self.hata = ''
        os.makedirs(KLASOR, exist_ok=True)
        self.f, self.basla = None, 0.0
        self.acilis = open('/proc/sys/kernel/random/boot_id').read()[:8]
        try:
            acilis, ad = open(ISARET).read().split()
            if acilis == self.acilis:
                self.ac(ad)
            else:
                os.remove(ISARET)
        except (OSError, ValueError):
            pass
        self.pub = self.create_publisher(String, '/guc_durumu', 10)
        self.create_subscription(BatteryState, '/mkmini/battery', self.on_bat, qos_profile_sensor_data)
        self.create_subscription(String, '/mkmini/status', self.on_arac, qos_profile_sensor_data)
        self.create_subscription(Bool, '/guc_kayit_ac', self.on_ac, 10)
        self.create_timer(1.0, self.yaz)
        threading.Thread(target=self.dongu, daemon=True).start()

    def on_ac(self, m):
        if m.data and self.f is None:
            self.ac(f'guc_{self.saat("%Y%m%d_%H%M%S")}.csv')
        elif not m.data and self.f is not None:
            self.f.close()
            self.f = None
            try:
                os.remove(ISARET)
            except OSError:
                pass
            self.get_logger().info('besleme kaydi kapandi')

    def ac(self, ad):
        self.f = open(os.path.join(KLASOR, ad), 'a', newline='')
        self.w, self.ad, self.basla = csv.writer(self.f), ad, time.monotonic()
        if self.f.tell() == 0:
            self.w.writerow(SUTUN)
        with open(ISARET, 'w') as i:
            i.write(f'{self.acilis} {ad}')
        self.get_logger().info('besleme kaydi: ' + ad)

    @staticmethod
    def saat(bicim):
        return time.strftime(bicim, time.gmtime(time.time() + 10800))

    def on_bat(self, m):
        self.bat = (time.monotonic(), m)
        self.bat_v.append(m.voltage)

    def on_arac(self, m):
        try:
            d = json.loads(m.data)
            self.arac = (time.monotonic(), d.get('v'), d.get('mode'))
        except ValueError:
            pass

    def dongu(self):
        while rclpy.ok():
            t = time.monotonic()
            try:
                v = olc('EXT5V_V')
                with self.kilit:
                    self.ornek.append(v)
                self.hata = ''
            except (OSError, AttributeError, ValueError) as e:
                self.hata = str(e)
            time.sleep(max(0.02, (0.1 if self.f else 0.5) - (time.monotonic() - t)))

    def yaz(self):
        with self.kilit:
            o, self.ornek = self.ornek, []
        bv, self.bat_v = self.bat_v, []
        if not o:
            self.get_logger().warn('Pi voltaji okunamadi: ' + self.hata, throttle_duration_sec=60.0)
            return
        t = time.monotonic()
        try:
            uyari = int(vcgencmd('get_throttled').split('=')[1], 16)
            amper = round(olc('VDD_CORE_A'), 2)
            isi = round(int(open('/sys/class/thermal/thermal_zone0/temp').read()) / 1000, 1)
        except (OSError, AttributeError, ValueError, IndexError):
            uyari = amper = isi = None
        b = self.bat[1] if self.bat and t - self.bat[0] < 3.0 else None
        a = self.arac if self.arac and t - self.arac[0] < 3.0 else (0, None, None)
        s = {'pi_min': round(min(o), 3), 'pi_ort': round(sum(o) / len(o), 3), 'pi_max': round(max(o), 3),
             'dusuk': None if uyari is None else bool(uyari & 1), 'kayit': self.f is not None,
             'dosya': self.ad if self.f else None, 'sure': round(t - self.basla) if self.f else 0}
        self.pub.publish(String(data=json.dumps(s)))
        if self.f is None:
            return
        self.w.writerow([self.saat('%Y-%m-%d %H:%M:%S'), round(time.time(), 1), round(float(open('/proc/uptime').read().split()[0]), 1),
                         s['pi_min'], s['pi_ort'], s['pi_max'], len(o), amper,
                         *(('', '') if uyari is None else (uyari & 1, uyari >> 16 & 1)),
                         round(min(bv), 2) if bv else '', *((round(b.voltage, 2), round(b.current, 2), round(b.percentage * 100)) if b else ('', '', '')),
                         a[1], a[2], round(os.getloadavg()[0], 2), isi])
        self.f.flush()
        os.fsync(self.f.fileno())


def main():
    rclpy.init()
    n = GucKayit()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if n.f:
            n.f.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
