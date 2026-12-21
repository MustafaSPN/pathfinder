#!/bin/bash
# Rover yardimci servisini kurar (bir kez): sudo bash ~/ros2_ws/tools/yardimci_kur.sh
# - Pi acilinca rover sistemi kendiliginden baslar.
# - Web paneli sistemi ve Pi'yi yeniden baslatabilir. 'pi' kullanicisina yalniz "systemctl reboot" izni verilir.
# Kaldirmak: sudo bash ~/ros2_ws/tools/yardimci_kur.sh kaldir
set -e
[ "$(id -u)" = 0 ] || { echo "sudo ile calistirin"; exit 1; }
SERVIS=/etc/systemd/system/rover-yardimci.service
IZIN=/etc/sudoers.d/rover-reboot

if [ "$1" = "kaldir" ]; then
    systemctl disable --now rover-yardimci.service || true
    rm -f "$SERVIS" "$IZIN"; systemctl daemon-reload; echo "Kaldirildi."; exit 0
fi

cat > "$SERVIS" <<'EOF'
[Unit]
Description=Pathfinder rover yardimcisi (acilista baslatma, web'den yeniden baslatma)
After=docker.service network.target
Wants=docker.service

[Service]
User=pi
ExecStart=/usr/bin/python3 /home/pi/ros2_ws/tools/rover_yardimci.py
Restart=always
RestartSec=5
# tmux (rover sistemi) bu servisle birlikte kapanmasin
KillMode=process

[Install]
WantedBy=multi-user.target
EOF

GECICI=$(mktemp)
echo 'pi ALL=(root) NOPASSWD: /usr/bin/systemctl reboot' > "$GECICI"
visudo -cf "$GECICI" >/dev/null
install -m 440 -o root -g root "$GECICI" "$IZIN"
rm -f "$GECICI"

systemctl daemon-reload
systemctl enable --now rover-yardimci.service
sleep 1
systemctl is-active --quiet rover-yardimci.service && echo "Kuruldu ve calisiyor."
