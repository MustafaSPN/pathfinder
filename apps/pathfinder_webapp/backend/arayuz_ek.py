"""Yeni arayuzun (2026-12-21) ek islevleri: ev, topic secerek kayit, kayit inceleme, yeniden baslatma.

app.py icinden kur(app, node_getir) ile baglanir. Gorev duraklatma app.py'deki WebBridgeNode'dadir.
Yeniden baslatma: tek node -> surec kapatilir, launch 'respawn' ile yeniden acar;
grup / tum sistem / Pi -> tools/rover_yardimci.py (Pi'de, 127.0.0.1:8011).
"""
import asyncio
import base64
import gzip
import json
import math
import os
import re
import shutil
import signal
import sqlite3
import subprocess
import time
import urllib.error
import urllib.request
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Optional

import yaml
from fastapi import Request
from fastapi.responses import JSONResponse, Response, StreamingResponse

from std_msgs.msg import String

from rover_bringup import alan_depo, bolgeler

os.environ['TZ'] = '<+03>-3'      # konteyner UTC'de; web saatleri Turkiye saati
time.tzset()
KAYIT = Path(os.path.expanduser('~/ros2_ws/kayitlar'))
EV = KAYIT / 'arayuz_ev.json'
YARDIMCI = 'http://127.0.0.1:8011'
EARTH = 6378137.0


def _t(group, name, title, hz, mb, heavy=False):
    return {"group": group, "name": name, "title": title, "hz": hz, "mb_min": mb, "heavy": heavy}


# hz ve MB/dk: 19.12.2026 test_20261219_140431 kaydindan olculdu (tam hizli kamera satirlari tahmin)
TOPICS = [
    _t("Konum", "/fix", "GPS konumu", 5, .04), _t("Konum", "/gps/heading", "GPS yönü", 5, .1),
    _t("Konum", "/gps/imu", "GPS yönü (IMU)", 5, .1), _t("Konum", "/odometry/gps", "GPS'ten konum", 5, .21),
    _t("Konum", "/odometry/local", "Yerel konum", 21.5, .93), _t("Konum", "/odometry/global", "Harita konumu", 23, .99),
    _t("Konum", "/tf", "Eksen dönüşümleri", 44.5, .26), _t("Konum", "/tf_static", "Sabit eksenler", .1, 0),
    _t("Araç", "/mkmini/status", "Araç durumu", 2, .07), _t("Araç", "/mkmini/battery", "Batarya", 1, .01),
    _t("Araç", "/guc_durumu", "Pi giriş voltajı", 1, .01),
    _t("Araç", "/mkmini/steering_angle", "Direksiyon açısı", 19.9, .01), _t("Araç", "/mkmini/estop_state", "Acil stop", 5, .01),
    _t("Araç", "/odom_esp", "Tekerlek ölçümü", 19.9, .86), _t("Araç", "/odom_yaw_rate", "Dönüş hızı", 19.9, .43),
    _t("Hız komutları", "/cmd_vel_nav", "Otonom komut", 4, .01), _t("Hız komutları", "/cmd_vel_smoothed", "Yumuşatılmış komut", 8.3, .03),
    _t("Hız komutları", "/cmd_vel", "Koruma sonrası komut", 8.7, .03), _t("Hız komutları", "/cmd_vel_joy", "Joystick komutu", 1, .01),
    _t("Hız komutları", "/cmd_vel_algi", "Kamera kaybı durdurması", 1, .01), _t("Hız komutları", "/cmd_vel_mux", "Seçilen komut", 8.7, .03),
    _t("Hız komutları", "/cmd_vel_out", "Araca giden komut", 8.7, .03),
    _t("Planlayıcı", "/plan", "Planlanan rota", .3, .12), _t("Planlayıcı", "/received_global_plan", "İzlenen rota", 4, .46),
    _t("Planlayıcı", "/behavior_tree_log", "Karar günlüğü", 2.2, .07), _t("Planlayıcı", "/speed_limit", "Hız sınırı", .5, .01),
    _t("Engeller", "/oak/scan", "Engel taraması", 7.5, 1.32), _t("Engeller", "/oak/scan_durum", "Tarama durumu", 1, .01),
    _t("Kamera", "/kayit/rgb", "Renkli, saniyede 1 kare", 1, 3.3), _t("Kamera", "/kayit/derinlik", "Derinlik, saniyede 1 kare", 1, 7.7),
    _t("Kamera", "/oak/imu/data", "Kamera IMU", 25.7, .51), _t("Kamera", "/oak/yaw_rate", "Kamera dönüş hızı", 25.7, .5),
    _t("Kamera", "/oak/stereo/camera_info", "Kamera ayarları", 15, .42),
    _t("Kamera", "/oak/rgb/image_raw/compressed", "Renkli, tam hız", 15, 49, True),
    _t("Kamera", "/oak/stereo/image_raw", "Derinlik, tam hız", 15, 115, True),
]
ADLAR = {t["name"] for t in TOPICS}
GUC = KAYIT / 'guc'                   # guc_kayit'in voltaj kayitlari
GUC_AD = re.compile(r'guc_[0-9]{8}_[0-9]{6}(_[0-9a-f]{8})?\.csv')


def guc_oku(acik):
    """Voltaj kayitlarinin ozeti, yeniden eskiye."""
    liste = []
    for d in sorted((x for x in GUC.glob('guc_*.csv') if GUC_AD.fullmatch(x.name)), key=lambda x: x.name[4:19], reverse=True):
        en, top, n = None, 0.0, 0
        try:
            with open(d, encoding='utf-8', errors='replace') as f:
                next(f, None)
                for s in f:
                    k = s.split(',')
                    try:
                        a, o = float(k[3]), float(k[4])
                    except (IndexError, ValueError):
                        continue                  # Pi aniden kapandiysa son satir yarim olabilir
                    en, top, n = a if en is None else min(en, a), top + o, n + 1
        except OSError:
            continue
        g = d.name[4:19]
        liste.append({'ad': d.name, 'tarih': f'{g[6:8]}.{g[4:6]}.{g[:4]} {g[9:11]}:{g[11:13]}', 'sure_s': n,
                      'en_az': en, 'ort': round(top / n, 2) if n else None, 'acik': d.name == acik})
    return liste

# tur 'birim': tmux penceresi (yardimci yeniden baslatir); 'node': tek surec (launch respawn)
NODES = [
    dict(id="esp", title="ESP bağlantısı", effect="Araçla haberleşme birkaç saniye kesilir.", tur="birim", birim="1_microros", ara=["micro_ros_agent"], members=["micro_ros_agent"]),
    dict(id="konum", title="Konum ve araç grubu", effect="Araç hareketsizken yapın. Harita başlangıcı ve konum yeniden hesaplanır.", tur="birim", birim="2_bringup", ara=["ekf_filter_node_odom", "ekf_filter_node_map", "navsat_transform_node", "localization_filter"],
         members=["ekf_filter_node_odom", "ekf_filter_node_map", "navsat_transform_node", "localization_filter", "set_datum_auto", "GPS ve araç node'ları"]),
    dict(id="nav2", title="Nav2 planlayıcı grubu", effect="Otonom sürüş bir süre kapanır.", tur="birim", birim="3_navigation", ara=["controller_server", "planner_server", "behavior_server", "bt_navigator", "velocity_smoother", "collision_monitor"],
         members=["controller_server", "planner_server", "behavior_server", "bt_navigator", "velocity_smoother", "collision_monitor", "lifecycle_manager"]),
    dict(id="kamera", title="Kamera", effect="Görüntü ve engel taraması kesilir.", tur="birim", birim="6_kamera", ara=["oak.launch.py"], members=["oak", "oak_scan"]),
    dict(id="web", title="Web arayüzü", effect="Bu sayfanın bağlantısı birkaç saniye kopar.", tur="birim", birim="4_web", ara=["uvicorn"], members=["pathfinder_web_bridge"]),
    dict(id="gps", title="GPS", effect="Konum birkaç saniye gelmez.", tur="node", members=["swegeo_gps_driver"]),
    dict(id="tarama", title="Engel taraması", effect="Araç kısa süre engelleri göremez.", tur="node", members=["oak_scan"]),
    dict(id="aux", title="Araç yardımcısı", effect="Işık ve STOP iletimi kısa süre kesilir.", tur="node", members=["mkmini_aux"]),
    dict(id="mux", title="Komut seçici", effect="Araca giden hız komutu kısa süre kesilir.", tur="node", members=["twist_mux"]),
    dict(id="steer", title="Direksiyon kilidi", effect="Araca giden hız komutu kısa süre kesilir.", tur="node", members=["steer_gate"]),
    dict(id="geo", title="Harita", effect="Planlayıcı alan haritasını ve girilmez bölgeleri yeniden yükler.", tur="node", members=["geo_map"]),
    dict(id="donus", title="Dönüş yavaşlatıcı", effect="İleri geri geçişte yavaşlama kısa süre çalışmaz.", tur="node", members=["donus_yavaslat"]),
    dict(id="model", title="Araç modeli", effect="Sensör yerleri yeniden yayınlanır.", tur="node", members=["robot_state_publisher"]),
]
_basla: Dict[str, float] = {}


def surecler():
    """[(pid, cmdline)] - kabuk satirlari haric."""
    out = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            cmd = open(f'/proc/{d}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        if cmd and not cmd.startswith(('bash', '/bin/bash', 'sh ', '/bin/sh')):
            out.append((int(d), cmd))
    return out


def _bul(liste, ad):
    if ad in ('micro_ros_agent', 'uvicorn', 'oak.launch.py'):
        return [p for p, c in liste if ad in c]
    # controller_server __node:= almaz (costmap'i de tasir), program adindan bulunur
    return [p for p, c in liste if re.search(rf'(__node:=|^\S*/){re.escape(ad)}(\s|$)', c)]


def node_durumlari():
    liste, now, out = surecler(), time.time(), []
    for n in NODES:
        var = all(_bul(liste, a) for a in n.get("ara", n["members"]))
        son = _basla.get(n["id"], 0)
        st = "start" if now - son < (4 if n["tur"] == "node" else 9) or (not var and now - son < 40) else ("ok" if var else "off")
        out.append({k: n[k] for k in ("id", "title", "effect", "members")} | {"state": st})
    return out


def yardimci(yol: str) -> Dict[str, Any]:
    req = urllib.request.Request(YARDIMCI + yol, data=b'{}', headers={'X-Rover': '1'}, method='POST')
    try:
        return json.loads(urllib.request.urlopen(req, timeout=6).read())
    except urllib.error.HTTPError as e:
        try:
            raise RuntimeError(json.loads(e.read()).get('error') or 'yeniden başlatılamadı')
        except ValueError:
            raise RuntimeError('yeniden başlatılamadı')
    except OSError:
        raise RuntimeError("Yeniden başlatma servisi Pi'de çalışmıyor")


def tek_node(n):
    pidler = [p for a in n["members"] for p in _bul(surecler(), a)]
    if not pidler:
        raise RuntimeError("Bu node çalışmıyor. Tüm sistemi yeniden başlatın.")
    for p in pidler:
        os.kill(p, signal.SIGINT)
    son = time.time() + 5
    while time.time() < son and any(os.path.exists(f'/proc/{p}') for p in pidler):
        time.sleep(.1)
    for p in pidler:
        if os.path.exists(f'/proc/{p}'):
            try:
                os.kill(p, signal.SIGKILL)
            except OSError:
                pass


# ---------------- kayitlar ----------------
def kayit_dizini(kid: str) -> Optional[Path]:
    """k_<klasor> -> kayitlar/<klasor>, b_<klasor> -> kayitlar/bag/<klasor>"""
    m = re.fullmatch(r'([kb])_([A-Za-z0-9_]+)', kid or '')
    if not m:
        return None
    d = (KAYIT if m[1] == 'k' else KAYIT / 'bag') / m[2]
    return d if d.is_dir() and not d.is_symlink() and _meta(d) else None


def _meta(d: Path) -> Optional[Path]:
    for f in (d / 'bag' / 'metadata.yaml', d / 'metadata.yaml'):
        if f.is_file():
            return f
    return None


def _bilgi(d: Path) -> Dict[str, Any]:
    try:
        return json.loads((d / 'bilgi.json').read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}


def _bilgi_yaz(d: Path, **kw):
    b = _bilgi(d) | kw
    (d / 'bilgi.json').write_text(json.dumps(b, ensure_ascii=False), encoding='utf-8')


_liste_cache: Dict[str, Any] = {}


def kayit_listesi(acik: Optional[str]):
    out = []
    for on, kok in (('k', KAYIT), ('b', KAYIT / 'bag')):
        if not kok.is_dir():
            continue
        for d in kok.iterdir():
            if not re.fullmatch(r'[A-Za-z0-9_]+', d.name) or not d.is_dir() or str(d) == acik:
                continue
            m = _meta(d)
            if m is None:
                continue
            key, mt = str(d), m.stat().st_mtime
            c = _liste_cache.get(key)
            if c is None or c['mt'] != mt:
                try:
                    i = yaml.load(m.read_text(), Loader=getattr(yaml, 'CSafeLoader', yaml.SafeLoader))['rosbag2_bagfile_information']
                except Exception:
                    continue
                c = {'mt': mt, 'dur': i['duration']['nanoseconds'] / 1e9, 't': i['starting_time']['nanoseconds_since_epoch'] / 1e9,
                     'mb': sum(f.stat().st_size for f in d.rglob('*') if f.is_file()) / 1e6}
                if c['dur'] <= 0 or c['t'] > 4e9:
                    c['t'], c['dur'] = mt, 0
                _liste_cache[key] = c
            b = _bilgi(d)
            out.append({'id': f'{on}_{d.name}', 'name': b.get('name') or d.name, 'note': b.get('note', ''), 'ts': c['t'],
                        'date': datetime.fromtimestamp(c['t']).strftime('%d.%m.%Y %H:%M'), 'duration_s': round(c['dur']), 'size_mb': round(c['mb'], 1)})
    return sorted(out, key=lambda x: -x['ts'])


def _db(d: Path):
    f = sorted(_meta(d).parent.glob('*.db3'))
    if not f:
        raise RuntimeError('Kayıt dosyası bulunamadı')
    # birden cok parca: ilk parca incelenir
    c = sqlite3.connect(f'file:{f[0]}?mode=ro&immutable=1', uri=True)
    return c, {n: i for i, n in c.execute('select id,name from topics')}


def _yakin(liste, t, izin):
    """liste: [(t, deger)] sirali; t'ye en yakin."""
    import bisect
    i = bisect.bisect_left(liste, (t,))
    aday = [x for x in liste[max(0, i - 1):i + 1] if abs(x[0] - t) <= izin]
    return min(aday, key=lambda x: abs(x[0] - t))[1] if aday else None


def zaman_cizgisi(d: Path) -> bytes:
    onbellek = d / 'inceleme_v1.json.gz'
    if onbellek.is_file():
        return onbellek.read_bytes()
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu, LaserScan, NavSatFix
    from std_msgs.msg import String
    c, tid = _db(d)
    isim = {i: n for n, i in tid.items()}
    zaman: Dict[str, list] = {}
    iste = [tid[n] for n in ('/fix', '/gps/heading', '/mkmini/status', '/oak/scan', '/kayit/rgb') if n in tid]
    if not iste:
        return gzip.compress(json.dumps({'ok': True, 'points': [], 'marks': [], 'camera': False}).encode())
    for i, k, t in c.execute(f"select id,topic_id,timestamp from messages where topic_id in ({','.join('?' * len(iste))}) order by timestamp", iste):
        zaman.setdefault(isim[k], []).append((t / 1e9, i))
    fix = zaman.get('/fix', [])
    adim = max(1.0, (fix[-1][0] - fix[0][0]) / 600) if fix else 1.0

    def oku(topic, tip, f, aralik):
        out, son = [], -1e9
        for t, i in zaman.get(topic, []):
            if t - son < aralik:
                continue
            son = t
            try:
                v = f(deserialize_message(c.execute('select data from messages where id=?', (i,)).fetchone()[0], tip))
            except Exception:
                v = None
            if v is not None:
                out.append((t, v))
            time.sleep(0)       # ROS is parcacigina sira ver
        return out

    def ffix(m):
        if m.status.status < 0 or abs(m.latitude) < 1e-6 or m.latitude != m.latitude:
            return None
        k = m.position_covariance
        return m.latitude, m.longitude, math.sqrt(max(k[0], k[4])) if k[0] > 0 else None

    def fyon(m):
        q = m.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (90.0 - math.degrees(yaw)) % 360.0

    def fscan(m):
        out = []
        for j, r in enumerate(m.ranges):
            if 0.2 < r <= 5.0:
                a = m.angle_min + j * m.angle_increment
                out.append((r * math.cos(a), r * math.sin(a)))
        return out[::max(1, len(out) // 40)]

    F = oku('/fix', NavSatFix, ffix, adim * .95)
    Y = oku('/gps/heading', Imu, fyon, adim * .5)
    D = oku('/mkmini/status', String, lambda m: json.loads(m.data), adim * .5)
    O = oku('/oak/scan', LaserScan, fscan, adim * .5)
    c.close()
    P, yon = [], None
    for n, (t, (lat, lon, hacc)) in enumerate(F):
        y = _yakin(Y, t, 2.0)
        if y is None and n:
            de, dn = (lon - F[n - 1][1][1]) * math.cos(math.radians(lat)), lat - F[n - 1][1][0]
            y = math.degrees(math.atan2(de, dn)) % 360 if math.hypot(de, dn) * 111320 > .3 else yon
        yon = y if y is not None else 0.0
        s, obs, h = _yakin(D, t, 3.0) or {}, [], math.radians(yon)
        for x, yl in _yakin(O, t, 1.0) or []:
            e, no = x * math.sin(h) - yl * math.cos(h), x * math.cos(h) + yl * math.sin(h)
            obs.append([round(lat + math.degrees(no / EARTH), 7), round(lon + math.degrees(e / EARTH / math.cos(math.radians(lat))), 7), 1])
        P.append({'t': round(t - F[0][0], 1), 'lat': round(lat, 7), 'lon': round(lon, 7), 'yaw': round(yon, 1), 'v': s.get('v'), 'steer': s.get('steer'),
                  'soc': (s.get('bat') or {}).get('soc'), 'hacc': round(hacc, 3) if hacc else None, 'obs': obs})
    marks = []
    try:
        for satir in (d / 'events.jsonl').read_text(encoding='utf-8').splitlines():
            e = json.loads(satir)
            if e.get('type') == 'mark' and F:
                marks.append({'t': max(0, round(e['t'] - F[0][0], 1)), 'label': str(e['value'])})
    except (OSError, ValueError, KeyError):
        pass
    z = gzip.compress(json.dumps({'ok': True, 'points': P, 'marks': marks, 'camera': '/kayit/rgb' in zaman, 't0': F[0][0] if F else 0}, separators=(',', ':')).encode())
    try:
        onbellek.write_bytes(z)
    except OSError:
        pass
    return z


def kare(d: Path, t: float) -> Optional[bytes]:
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage
    t0 = json.loads(gzip.decompress(zaman_cizgisi(d))).get('t0', 0)
    c, tid = _db(d)
    try:
        ns = int((t0 + t) * 1e9)
        r = c.execute('select data from messages where topic_id=? and timestamp between ? and ? order by abs(timestamp-?) limit 1',
                      (tid.get('/kayit/rgb', -1), ns - 2_000_000_000, ns + 2_000_000_000, ns)).fetchone()
        return bytes(deserialize_message(r[0], CompressedImage).data) if r else None
    finally:
        c.close()


def kur(app, node):
    """node: calisan WebBridgeNode'u veren islev."""
    def arka(f, *a):
        return asyncio.get_event_loop().run_in_executor(None, f, *a)

    def hata(e):
        return JSONResponse({'ok': False, 'error': str(e)})

    @app.get('/api/home')
    async def ev_oku():
        try:
            return {'ok': True, 'home': json.loads(EV.read_text())}
        except (OSError, ValueError):
            return {'ok': True, 'home': None}

    @app.post('/api/home')
    async def ev_yaz(b: Dict[str, Any]):
        lat, lon = float(b['lat']), float(b['lon'])
        if not (-90 < lat < 90 and -180 < lon < 180) or abs(lat) < 1e-6:
            return hata('geçersiz konum')
        gecici = EV.with_suffix('.tmp')
        gecici.write_text(json.dumps({'lat': lat, 'lon': lon}))
        gecici.replace(EV)
        node().olay('Ev konumu kaydedildi')
        return {'ok': True, 'home': {'lat': lat, 'lon': lon}}

    @app.get('/api/bolgeler')
    async def bolge_oku():
        try:
            return {'ok': True, 'surum': bolgeler.surum(), 'bolgeler': bolgeler.oku()}
        except Exception as e:
            return hata(f'Girilmez bölgeler okunamadı: {e}')

    @app.post('/api/bolgeler')
    async def bolge_yaz(b: Dict[str, Any]):
        n = node()
        if n.gorev_var():
            return hata('Görev sürerken girilmez bölgeler değişmez. Önce görevi iptal edin.')
        if b.get('surum') != bolgeler.surum():
            return hata('Bölgeler başka bir sayfadan değişmiş. Sayfayı yenileyip yeniden deneyin.')
        try:
            yeni = bolgeler.denetle(b.get('bolgeler'))
            bolgeler.yaz(yeni)
        except (ValueError, KeyError, TypeError, OSError) as e:
            return hata(e)
        n.olay(f'Girilmez bölgeler kaydedildi: {len(yeni)}')
        return {'ok': True, 'surum': bolgeler.surum(), 'bolgeler': yeni}

    # --- Alan haritasi (2026-12-28): kameranin gordugu bos yerler ve duvarlar ---
    alan_kilit = asyncio.Lock()

    async def _is(f, *a):
        return await asyncio.get_event_loop().run_in_executor(None, f, *a)

    def _alan_liste():
        cik = []
        for ad in alan_depo.bekleyenler():
            try:
                with alan_depo.np.load(alan_depo.yol('bekleyen', ad + '.npz'), allow_pickle=False) as z:
                    cik.append({'ad': ad, 'duvar': int(z['b_duvar']), 'bos_m2': float(z['b_bos_m2'])})
            except Exception:
                cik.append({'ad': ad, 'bozuk': True})
        return cik

    @app.get('/api/alan')
    async def alan_oku():
        d = node().alan_durum
        return {'ok': True, 'kayit': alan_depo.kayit_acik(), 'surum': alan_depo.surum(), 'bekleyen': await _is(_alan_liste),
                'geri_var': os.path.exists(alan_depo.yol('onceki.npz')), 'durum': d if time.time() - d.get('t', 0) < 5 else None}

    @app.post('/api/alan/kayit')
    async def alan_ac(b: Dict[str, Any]):
        try:
            if not b.get('acik'):
                node().alan_pub.publish(String(data='bitir'))      # suren surus kaybolmasin
                await asyncio.sleep(0.5)
            alan_depo.kayit_ayarla(bool(b.get('acik')))
        except OSError as e:
            return hata(e)
        node().olay('Alan kaydı açıldı' if b.get('acik') else 'Alan kaydı kapatıldı')
        return {'ok': True}

    @app.get('/api/alan/resim')
    async def alan_resim(ad: str = ''):
        def f():
            h = alan_depo.oku(alan_depo._bekleyen(ad)) if ad else alan_depo.onayli()
            return alan_depo.resim(h) if h is not None else None
        try:
            r = await _is(f)
        except Exception as e:
            return hata(f'Alan haritası açılamadı: {e}')
        if r is None:
            return hata('Henüz onaylanmış alan haritası yok')
        return {'ok': True, 'png': 'data:image/png;base64,' + base64.b64encode(r[0]).decode(), 'sinir': r[1]}

    @app.post('/api/alan/{is_}')
    async def alan_islem(is_: str, b: Dict[str, Any]):
        n = node()
        if n.gorev_var() and is_ != 'sil':
            return hata('Görev sürerken harita değişmez. Görev bitince yeniden deneyin.')
        async with alan_kilit:
            try:
                if is_ == 'ekle':
                    s = await _is(alan_depo.ekle, b.get('ad'))
                    if s == 'uyusmuyor':
                        return hata('Bu sürüşün duvarları haritayla uyuşmuyor, GPS kaymış olabilir. Harita değişmedi.')
                    n.olay('Sürüş alan haritasına eklendi')
                    return {'ok': True, 'sonuc': s}
                if is_ == 'sil':
                    await _is(alan_depo.sil, b.get('ad'))
                elif is_ == 'geri_al':
                    await _is(alan_depo.geri_al)
                    n.olay('Alan haritasında son değişiklik geri alındı')
                elif is_ == 'temizle':
                    return {'ok': True, 'silinen': await _is(alan_depo.temizle, float(b['lat']), float(b['lon']))}
                else:
                    return hata('bilinmeyen işlem')
            except (ValueError, KeyError, TypeError, OSError) as e:
                return hata(e)
        return {'ok': True}

    @app.post('/api/pause')
    async def duraklat():
        try:
            node().pause_mission()
            return {'ok': True}
        except Exception as e:
            return hata(e)

    @app.post('/api/resume')
    async def devam():
        try:
            await node().resume_mission()
            return {'ok': True}
        except Exception as e:
            node().reddedildi(e)
            return hata(e)

    @app.get('/api/topics')
    async def topics():
        n = node()
        rgb = n.count_publishers('/oak/rgb/image_raw') > 0
        return {'ok': True, 'free_gb': round(shutil.disk_usage(KAYIT).free / 1e9, 1),
                'topics': [t | {'live': rgb if t['name'].startswith('/kayit/') else n.count_publishers(t['name']) > 0} for t in TOPICS]}

    @app.post('/api/recording/mark')
    async def isaret(b: Dict[str, Any]):
        if not node()._rec_dir:
            return hata('kayıt kapalı')
        ad = str(b.get('label') or 'İşaret')[:60]
        node()._event('mark', ad)
        node().olay(f'İşaret: {ad}')
        return {'ok': True}

    @app.get('/api/recordings')
    async def kayitlar():
        return {'ok': True, 'recordings': await arka(kayit_listesi, node()._rec_dir)}

    @app.get('/api/recordings/{kid}/timeline')
    async def incele(kid: str):
        d = kayit_dizini(kid)
        if d is None:
            return hata('Kayıt bulunamadı')
        try:
            return Response(await arka(zaman_cizgisi, d), media_type='application/json', headers={'Content-Encoding': 'gzip'})
        except Exception as e:
            return hata(f'Kayıt okunamadı: {e}')

    @app.get('/api/recordings/{kid}/frame')
    async def kayit_karesi(kid: str, t: float):
        d = kayit_dizini(kid)
        j = await arka(kare, d, t) if d else None
        return Response(j, media_type='image/jpeg', headers={'Cache-Control': 'max-age=3600'}) if j else Response(status_code=404)

    @app.get('/api/recordings/{kid}/download')
    async def indir(kid: str):
        d = kayit_dizini(kid)
        if d is None:
            return hata('Kayıt bulunamadı')

        def oku():
            p = subprocess.Popen(['tar', '-C', str(d.parent), '--exclude=inceleme_v1.json.gz', '-cf', '-', d.name], stdout=subprocess.PIPE)
            try:
                while True:
                    b = p.stdout.read(1 << 18)
                    if not b:
                        break
                    yield b
            finally:
                p.stdout.close()
                p.terminate()
                p.wait()
        return StreamingResponse(oku(), media_type='application/x-tar', headers={'Content-Disposition': f'attachment; filename="{d.name}.tar"'})

    @app.post('/api/recordings/{kid}/rename')
    async def adlandir(kid: str, b: Dict[str, Any]):
        d, ad = kayit_dizini(kid), str(b.get('name') or '').strip()[:60]
        if d is None or not ad:
            return hata('Kayıt bulunamadı' if d is None else 'Ad boş olamaz')
        _bilgi_yaz(d, name=ad)
        return {'ok': True}

    @app.delete('/api/recordings/{kid}')
    async def sil(kid: str):
        d = kayit_dizini(kid)
        if d is None or str(d) == node()._rec_dir:
            return hata('Kayıt bulunamadı')
        await arka(shutil.rmtree, d)
        _liste_cache.pop(str(d), None)
        return {'ok': True}

    @app.get('/api/nodes')
    async def nodes():
        return {'ok': True, 'nodes': await arka(node_durumlari)}

    @app.get('/api/guc')
    async def guc_listesi():
        return {'ok': True, 'kayitlar': await arka(guc_oku, (node()._guc[1] or {}).get('dosya'))}

    @app.post('/api/guc')
    async def guc_ac(b: Dict[str, Any]):
        ac = bool(b.get('active'))
        try:
            await arka(node().guc_kaydi, ac)
        except Exception as e:
            return hata(e)
        node().olay('Voltaj kaydı başladı' if ac else 'Voltaj kaydı tamamlandı')
        return {'ok': True}

    @app.get('/api/guc/{ad}')
    async def guc_indir(ad: str):
        if not GUC_AD.fullmatch(ad) or not (GUC / ad).is_file():
            return JSONResponse({'ok': False, 'error': 'Kayıt yok'}, 404)
        return Response(await arka((GUC / ad).read_bytes), media_type='text/csv',
                        headers={'Content-Disposition': f'attachment; filename="{ad}"'})

    @app.delete('/api/guc/{ad}')
    async def guc_sil(ad: str):
        if not GUC_AD.fullmatch(ad) or not (GUC / ad).is_file():
            return hata('Kayıt yok')
        t, d = node()._guc
        if d.get('dosya') == ad and time.time() - t < 5:
            return hata('Bu kayıt sürüyor. Önce durdurun.')
        await arka((GUC / ad).unlink)
        return {'ok': True}

    @app.post('/api/restart')
    async def yeniden(b: Dict[str, Any], request: Request):
        n, hedef = node(), b.get('target')
        if n.gorev_var():
            return hata('Görev varken yeniden başlatılamaz')
        if abs(n.arac_hizi()) > .05:
            return hata('Araç hareket ederken yeniden başlatılamaz')
        if n._rec_dir:
            return hata('Kayıt sürüyor. Önce kaydı durdurun.')
        try:
            if hedef == 'node':
                x = next((k for k in NODES if k['id'] == b.get('id')), None)
                if x is None:
                    return hata('Bilinmeyen node')
                n.olay(f"{x['title']} yeniden başlatılıyor")
                if x['tur'] == 'birim':
                    await arka(yardimci, '/birim/' + x['birim'])
                    _basla[x['id']] = time.time()
                else:
                    _basla[x['id']] = time.time()
                    await arka(tek_node, x)
            elif hedef in ('system', 'pi'):
                n.olay('Tüm sistem yeniden başlatılıyor' if hedef == 'system' else 'Raspberry Pi yeniden başlatılıyor')
                await arka(yardimci, '/sistem' if hedef == 'system' else '/pi')
            else:
                return hata('Bilinmeyen hedef')
            return {'ok': True}
        except Exception as e:
            _basla.pop(b.get('id'), None)
            n.olay(f'Yeniden başlatılamadı: {e}')
            return hata(e)
