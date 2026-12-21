#!/usr/bin/env python3
"""Rover yardimcisi (2026-12-21): Pi acilinca sistemi baslatir, web panelinden gelen yeniden baslatma isteklerini yapar.

systemd servisi olarak 'pi' kullanicisiyla calisir (tools/yardimci_kur.sh). Yalniz 127.0.0.1:8011'i dinler.
  POST /sistem        rover_launch.sh stop + rover_launch.sh
  POST /pi            sistemi durdur + Raspberry Pi'yi yeniden baslat
  POST /birim/<ad>    tek tmux penceresi (1_microros, 2_bringup, 3_navigation, 4_web, 6_kamera)
Son acilis ayarlari (NTRIP, KAMERA...) ~/.rover_son_ayar dosyasindan okunur; rover_launch.sh yazar.
"""
import json
import os
import re
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

EV = os.path.expanduser('~')
LAUNCH = f'{EV}/ros2_ws/rover_launch.sh'
AYAR = f'{EV}/.rover_son_ayar'
OTURUM, KONTEYNER = 'rover_mission', 'ros2_humble'
BIRIM = {'1_microros': 'micro_ros_agent', '2_bringup': 'rover[.]launch[.]py', '3_navigation': 'navigation[.]launch[.]py',
         '4_web': 'uvicorn', '6_kamera': 'oak[.]launch[.]py'}
kilit = threading.Lock()


def yaz(*a):
    print(time.strftime('%H:%M:%S'), *a, flush=True)


def calistir(*k, **kw):
    return subprocess.run(k, stdin=subprocess.DEVNULL, capture_output=True, text=True, **kw)


def ortam():
    e = dict(os.environ)
    e.pop('TMUX', None)
    try:
        for s in open(AYAR):
            m = re.fullmatch(r'([A-Z_0-9]+)=([01])', s.strip())
            if m:
                e[m[1]] = m[2]
    except OSError:
        pass
    return e


def sistem():
    e = ortam()
    r = calistir('bash', LAUNCH, 'stop', env=e, timeout=60)
    yaz('durdur:', r.returncode, r.stdout[-200:].strip())
    if r.returncode:
        return
    r = calistir('bash', LAUNCH, env=e, timeout=180)      # sondaki tmux attach terminal olmadigi icin hata verir, onemsiz
    yaz('baslat:', r.stdout[-300:].strip())


def pi():
    yaz('Pi yeniden baslatiliyor')
    calistir('bash', LAUNCH, 'stop', env=ortam(), timeout=60)
    r = calistir('sudo', '-n', '/usr/bin/systemctl', 'reboot')
    yaz('reboot:', r.returncode, r.stderr.strip())


def surec(desen):
    return calistir('docker', 'exec', KONTEYNER, 'pgrep', '-f', desen, timeout=15).stdout.split()


def pencere(ad):
    for s in calistir('tmux', 'list-panes', '-s', '-t', OTURUM, '-F', '#{pane_id}\t#{@birim}\t#{@komut}').stdout.splitlines():
        p = s.split('\t')
        if len(p) == 3 and p[1] == ad and p[2]:
            return p[0], p[2]
    return None


def birim(ad, p):
    time.sleep(.6)                                  # web kendini yeniden baslatiyorsa yaniti gonderebilsin
    kimlik, komut = p
    calistir('tmux', 'send-keys', '-t', kimlik, 'C-c')
    son = time.time() + 20
    while surec(BIRIM[ad]) and time.time() < son:
        time.sleep(.5)
    if surec(BIRIM[ad]):
        yaz(ad, 'kapanmadi, ikinci kopya acilmadi')
        return
    calistir('tmux', 'send-keys', '-t', kimlik, komut, 'C-m')
    yaz(ad, 'yeniden baslatildi')


def arkada(f, *a):
    def is_():
        try:
            f(*a)
        except Exception as e:
            yaz('HATA', f.__name__, e)
        finally:
            kilit.release()
    threading.Thread(target=is_, daemon=True).start()


class Istek(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def yanit(self, kod, **b):
        d = json.dumps(b).encode()
        self.send_response(kod)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(d)))
        self.end_headers()
        self.wfile.write(d)

    def do_POST(self):
        if self.headers.get('X-Rover') != '1':      # tarayicidaki baska bir sayfa bunu gonderemez
            return self.yanit(403, ok=False, error='yetkisiz')
        if not kilit.acquire(blocking=False):
            return self.yanit(409, ok=False, error='Başka bir yeniden başlatma sürüyor')
        try:
            if self.path == '/sistem':
                self.yanit(200, ok=True)
                return arkada(sistem)
            if self.path == '/pi':
                if calistir('sudo', '-n', '-l', '/usr/bin/systemctl', 'reboot').returncode:
                    kilit.release()
                    return self.yanit(500, ok=False, error="Pi'yi yeniden başlatma izni kurulmamış")
                self.yanit(200, ok=True)
                return arkada(pi)
            ad = self.path.removeprefix('/birim/')
            p = pencere(ad) if ad in BIRIM else None
            if p is None:
                kilit.release()
                return self.yanit(404, ok=False, error='Bu grup çalışmıyor. Tüm sistemi yeniden başlatın.')
            self.yanit(200, ok=True)
            arkada(birim, ad, p)
        except Exception as e:
            yaz('HATA', e)
            if kilit.locked():
                kilit.release()


def acilis():
    """Yalniz Pi yeni acildiysa: Docker hazir olunca sistemi bir kez baslat."""
    if float(open('/proc/uptime').read().split()[0]) > 300:
        return
    for _ in range(60):
        r = calistir('docker', 'inspect', '-f', '{{.State.Running}}', KONTEYNER)
        if r.stdout.strip() == 'true':
            break
        time.sleep(2)
    else:
        return yaz('konteyner acilmadi, sistem baslatilmadi')
    time.sleep(10)                                  # USB aygitlari (ESP, GPS, kamera) otursun
    if not kilit.acquire(blocking=False):
        return
    try:
        if surec('ros2 launch|micro_ros_agent|uvicorn'):
            return yaz('sistem zaten calisiyor')
        yaz('acilis: sistem baslatiliyor')
        r = calistir('bash', LAUNCH, env=ortam(), timeout=180)
        yaz('baslat:', r.stdout[-300:].strip())
    finally:
        kilit.release()


if __name__ == '__main__':
    if '--acilis-yok' not in sys.argv:
        threading.Thread(target=acilis, daemon=True).start()
    yaz('hazir: 127.0.0.1:8011')
    HTTPServer(('127.0.0.1', 8011), Istek).serve_forever()
