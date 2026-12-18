# MK-mini (Ackermann) uyarlaması

`mk-mini` dalı, Pathfinder yığınını Yuhesen MK-mini şasesine ve ESP32 micro-ROS
firmware'ine (`mkmini-esp32`) uyarlar. Başlangıç noktası `otonom/oak-engel` dalıdır.

## Araç

| | |
|---|---|
| Gövde | 900 × 600 × 310 mm |
| Aks mesafesi / iz | 600 mm / 518 mm |
| Teker çapı | 240 mm |
| En küçük dönüş yarıçapı | 1,6 m (kılavuz), direksiyon ±27° |
| Azami hız | 2,7 m/s (ilk denemelerde 0,35 m/s) |

`base_link` **arka aksın ortasıdır**, teker merkezi yüksekliğinde (yerden 0,12 m).
ESP odometrisi bu noktayı verir. Gövde x ekseninde −0,15 ile +0,75 m arasındadır.
Arka çıkıntı 0,15 m varsayıldı, ölçülünce `rover.urdf` ve footprint'ler düzeltilmeli.

**Geçici değerler:** GNSS anteni ve IMU konumu (`rover.urdf`) henüz ölçülmedi.

## Sürüş zinciri

```
RPP controller -> cmd_vel_nav -> velocity_smoother -> /cmd_vel ┐
web joystick -> /cmd_vel_joy ───────────────────────────────────┤ twist_mux -> /cmd_vel_out -> ESP32 (CAN)
web STOP -> /cmd_vel_stop (+ mkmini_aux -> mkmini/estop) ───────┘
```

Kamera yok (kör sürüş). `collision_monitor`, OAK ve RTAB-Map kapalıdır.
Açmak için `OAK=1 HARITA=1 ./rover_launch.sh` kullanılır. Önce `oak.launch.py` içindeki
kamera konumu, `ground_z` (−0,12) ve `body_box` (−0,15, 0,75, −0,30, 0,30) yeni `base_link`'e göre güncellenmeli.

## Nav2

- Planner: **SmacPlannerHybrid**, Reeds-Shepp (ileri ve geri), `minimum_turning_radius: 1.6`,
  `reverse_penalty: 3.0`. Planner mümkünse ileri gider.
- Controller: **Regulated Pure Pursuit**, `use_rotate_to_heading: false`, `allow_reversing: true`.
- Yerinde dönüş yoktur: davranış ağaçlarındaki `Spin` yerine 0,3 m `BackUp` kullanılır.
- velocity_smoother: ileri 0,35 m/s, geri 0,2 m/s, açısal 0,35 rad/s.
  `scale_velocities: true` ayarı direksiyon eğriliğini korur.
- `geo_map` 0,2 m × 400 m ile çalışır (eskiden 0,5 m × 1000 m). Hücre sayısı aynı kalır,
  Hybrid-A* daha düzgün yol çıkarır.

## Konum

- BNO055 çıkarıldı. Dönüş hızı OAK-D'nin jiroskopundan gelir (`localization_filter` → `/oak/yaw_rate`).
- EKF (odom ve map): `odom_esp` üzerinden vx ve vy (=0, Ackermann kısıtı); vyaw jiroskoptan. Odometri dönüşü (`/odom_yaw_rate`) jiroskop varken düşük güvenle girer, jiroskop susarsa devreye girer.
  Map EKF ayrıca GPS konumunu ve GPS yönünü kullanır. Yön girdisi `imu0` olmalıdır, çünkü
  robot_localization girdileri 0'dan başlayarak sırayla okur.
- `heading_core.WHEEL_YAW_SCALE = 1.0`. Eskiden paletli aracın kaymasını düzeltmek için 1/1,32 idi.

## mkmini_aux

Açılışta sinyal (varsayılan 4 = otomatik), park lambası ve vites komutunu gönderir.
Durumu 2 sn'de bir ve ESP yeniden bağlandığında yeniden yayınlar.
Web STOP basılıyken `mkmini/estop` true kalır, STOP kalkınca false olur.

```
ros2 launch rover_bringup rover.launch.py turn_signal:=4 clearance_light:=false gear:=0 stop_to_estop:=true
```

## Web paneli

- Üst bar: araç durumu (hazır / kumanda / acil stop / yanıt yok) ve batarya.
- Sürüş sekmesi: mod, vites, hız, direksiyon, batarya, acil stop, arıza seviyesi, kumanda durumu.
- Işık düğmeleri: sol, dörtlü, sağ, otomatik, kapalı, araca bırak; park lambası (`POST /api/lights`).
- Hazırlık listesinde MK-mini zorunludur. Engel taraması ve IMU artık zorunlu değildir.

Kumanda her zaman önceliklidir. SWA yukarıdayken ROS komutları uygulanmaz.
