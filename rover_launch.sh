#!/bin/bash

# --- AYARLAR ---
SESSION="rover_mission"
CONTAINER="ros2_humble"
DELAY=5

# RTK duzeltmesi (NTRIP). Hesap ayni anda tek baglantiya izin verir; baska yerde kullanilirken 0.
# Acmak icin: NTRIP=1 ./rover_launch.sh   (2026-12-09: hesap baska yerde kullaniliyor -> varsayilan 0)
NTRIP="${NTRIP:-0}"

# HER PENCERE ICIN GECERLI ROS AYARLARI (BURAYA EKLENDI)
# Bu komut zinciri her pane acildiginda calisacak
# MK-mini (2026-12-16): BNO055 cikarildi -> IMU=0 varsayilan (takiliysa IMU=1 ./rover_launch.sh)
IMU="${IMU:-0}"
ROS_ENV_VARS="export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && export ROS_DOMAIN_ID=0 && export ROS_LOCALHOST_ONLY=0 && export NTRIP=$NTRIP && export IMU=$IMU"

# OAK=1: kamera + engel taramasi + agir algi (yol algisi, kisi takibi; ROAD_PERCEPTION/PERSON_FOLLOWER ile).
OAK="${OAK:-0}"
# KAMERA=1 (varsayilan, 2026-12-17): kamera + oak_scan engel taramasi (Nav2 costmap engel katmani,
# kamera susarsa otonom durur). Agir algi kapali. TARAMA=0: yalniz goruntu (kor surus). Kapatmak icin: KAMERA=0
KAMERA="${KAMERA:-1}"
TARAMA="${TARAMA:-1}"
# Canli harita (RTAB-Map, kamera ister). Acmak icin: HARITA=1 ./rover_launch.sh
HARITA="${HARITA:-0}"
ROAD_PERCEPTION="${ROAD_PERCEPTION:-1}"
PERSON_FOLLOWER="${PERSON_FOLLOWER:-1}"
ROAD_NAV2="${ROAD_NAV2:-0}"

# Her pencerenin ciktisi buraya yazilir (sonradan inceleme icin)
LOGDIR="$HOME/ros2_ws/kayitlar/loglar/$(date +%Y%m%d_%H%M%S)"
pencere_log() { tmux pipe-pane -o "cat >> $LOGDIR/$1.log"; tmux set -p @birim "$1"; }
# Asil komutu pencereye yazar ve saklar: rover_yardimci.py pencereyi ayni komutla yeniden baslatir
calistir() { tmux set -p @komut "$1"; tmux send-keys "$1" C-m; }
# ---------------

# Konteynerdeki rover surecleri (tmux kapansa bile bunlar yasamaya devam eder)
SURECLER="ros2 launch|ros2 run|ros2 bag|micro_ros_agent|uvicorn|kare_kayit[.]py"

calisanlar() {
    docker exec $CONTAINER pgrep -af "$SURECLER" 2>/dev/null | grep -v pgrep
}

durdur() {
    echo "Rover sistemi durduruluyor..."
    docker exec $CONTAINER pkill -INT -f "$SURECLER" 2>/dev/null   # Ctrl+C gibi: dugumler duzgun kapanir
    for _ in 1 2 3 4 5 6 7 8 9 10; do
        [ -z "$(calisanlar)" ] && break
        sleep 1
    done
    if [ -n "$(calisanlar)" ]; then                                 # kapanmayanlar (or. micro-ROS agent)
        docker exec $CONTAINER pkill -TERM -f "$SURECLER" 2>/dev/null
        sleep 3
    fi
    if [ -n "$(calisanlar)" ]; then                                 # son care: zorla kapat
        echo "Zorla kapatiliyor:"; calisanlar
        docker exec $CONTAINER pkill -KILL -f "$SURECLER" 2>/dev/null
        sleep 1
    fi
    tmux kill-session -t $SESSION 2>/dev/null
    if [ -n "$(calisanlar)" ]; then
        echo "UYARI: hala calisan surecler var:"; calisanlar; return 1
    fi
    echo "Durduruldu."
}

case "$1" in
    stop)   durdur; exit $? ;;
    status) if [ -n "$(calisanlar)" ]; then echo "CALISIYOR:"; calisanlar; else echo "KAPALI"; fi; exit 0 ;;
    "")     ;;
    *)      echo "Kullanim: $0 [stop|status]"; exit 1 ;;
esac

# Cift baslatma korumasi: ikinci bir kopya ayni seri portlari (ESP32, GPS) kapmaya calisir
if [ -n "$(calisanlar)" ]; then
    echo "Sistem zaten calisiyor. Once durdurun:  $0 stop"
    calisanlar
    exit 1
fi

# Eski session varsa temizle
tmux kill-session -t $SESSION 2>/dev/null

echo "Rover Sistemleri Baslatiliyor... (MK-mini, IMU=$IMU, OAK=$OAK, KAMERA=$KAMERA, TARAMA=$TARAMA, HARITA=$HARITA, ROAD_PERCEPTION=$ROAD_PERCEPTION, ROAD_NAV2=$ROAD_NAV2, PERSON_FOLLOWER=$PERSON_FOLLOWER, NTRIP=$NTRIP, loglar: $LOGDIR)"
mkdir -p "$LOGDIR"
# Son ayarlar: web'den ve Pi acilisinda yeniden baslatma ayni ayarlarla yapilir (tools/rover_yardimci.py)
for a in NTRIP IMU OAK KAMERA TARAMA HARITA ROAD_PERCEPTION PERSON_FOLLOWER ROAD_NAV2; do echo "$a=${!a}"; done > "$HOME/.rover_son_ayar"

# ---------------------------------------------------------
# 1. PENCERE (SOL UST): Micro-ROS
# ---------------------------------------------------------
tmux new-session -d -s $SESSION
tmux rename-window -t $SESSION:0 'Rover Mission'

pencere_log 1_microros
tmux send-keys "docker exec -it $CONTAINER bash" C-m
sleep $DELAY
# Once kaynak dosyasi, sonra bizim ozel ayarlarimiz
tmux send-keys "cd ~/microros_ws/ && source install/setup.bash && $ROS_ENV_VARS" C-m
calistir "ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 --baudrate 115200"


# ---------------------------------------------------------
# 2. PENCERE (SAG UST): Rover Bringup
# ---------------------------------------------------------
tmux split-window -h 

pencere_log 2_bringup
tmux send-keys "docker exec -it $CONTAINER bash" C-m
sleep $DELAY
# Once kaynak dosyasi, sonra bizim ozel ayarlarimiz
tmux send-keys "cd ~/ros2_ws/ && source install/setup.bash && $ROS_ENV_VARS" C-m
calistir "ros2 launch rover_bringup rover.launch.py"


# ---------------------------------------------------------
# 3. PENCERE (SOL ALT): Navigation
# ---------------------------------------------------------
tmux select-pane -t 0
tmux split-window -v

pencere_log 3_navigation
tmux send-keys "docker exec -it $CONTAINER bash" C-m
sleep $DELAY
# Once kaynak dosyasi, sonra bizim ozel ayarlarimiz
tmux send-keys "cd ~/ros2_ws/ && source install/setup.bash && $ROS_ENV_VARS" C-m
calistir "ros2 launch rover_bringup navigation.launch.py"


# ---------------------------------------------------------
# 4. PENCERE (SAG ALT): Web Backend
# ---------------------------------------------------------
tmux select-pane -t 0
tmux select-pane -R
tmux split-window -v

pencere_log 4_web
tmux send-keys "docker exec -it $CONTAINER bash" C-m
sleep $DELAY
# Once kaynak dosyasi, sonra bizim ozel ayarlarimiz
tmux send-keys "cd ~/ros2_ws/ && source install/setup.bash && $ROS_ENV_VARS" C-m
tmux send-keys "cd apps/pathfinder_webapp/backend/" C-m
# acik tarayici baglantisi (WebSocket/kamera) kapanisi bekletmesin: en fazla 3 sn
calistir "python3 -m uvicorn app:app --host 0.0.0.0 --port 8000 --timeout-graceful-shutdown 3"


# ---------------------------------------------------------
# 5. PENCERE: Canli harita (RTAB-Map: kamera + teker/IMU). Kapatmak icin: HARITA=0 ./rover_launch.sh
#    Her calistirmada yeni veritabani kayitlar/harita/canli_<zaman>.db; GPS/Nav2'ye karismaz.
# ---------------------------------------------------------
tmux split-window -v

pencere_log 5_harita
if [ "$HARITA" = "1" ]; then
    tmux send-keys "docker exec -it $CONTAINER bash" C-m
    sleep $DELAY
    tmux send-keys "cd ~/ros2_ws/ && source install/setup.bash && $ROS_ENV_VARS" C-m
    calistir "ros2 launch rover_bringup rtabmap.launch.py yeni:=true db:=/root/ros2_ws/kayitlar/harita/canli_$(date +%Y%m%d_%H%M%S).db"
fi


# ---------------------------------------------------------
# 6. PENCERE: OAK kamera + oak_scan (engel taramasi, algi kaybi korumasi)
#    OAK=1: tam algi; OAK=0 KAMERA=1: kamera + engel taramasi (TARAMA=0: yalniz goruntu)
# ---------------------------------------------------------
if [ "$OAK" = "1" ]; then
    tmux split-window -v
    pencere_log 6_oak
    tmux send-keys "docker exec -it $CONTAINER bash" C-m
    sleep $DELAY
    tmux send-keys "cd ~/ros2_ws/ && source install/setup.bash && $ROS_ENV_VARS" C-m
    RP=false; [ "$ROAD_PERCEPTION" = "1" ] && RP=true
    PF=false; [ "$PERSON_FOLLOWER" = "1" ] && PF=true
    RN=false; [ "$ROAD_NAV2" = "1" ] && RN=true
    calistir "ros2 launch rover_bringup oak.launch.py road_perception:=$RP road_nav2:=$RN person_follower:=$PF"
elif [ "$KAMERA" = "1" ]; then
    tmux split-window -v
    pencere_log 6_kamera
    tmux send-keys "docker exec -it $CONTAINER bash" C-m
    sleep $DELAY
    tmux send-keys "cd ~/ros2_ws/ && source install/setup.bash && $ROS_ENV_VARS" C-m
    SC=true; [ "$TARAMA" = "0" ] && SC=false
    calistir "ros2 launch rover_bringup oak.launch.py scan:=$SC road_perception:=false person_follower:=false"
fi


# ---------------------------------------------------------
# BITIRIS
# ---------------------------------------------------------
tmux select-layout tiled
tmux set -g mouse on

tmux select-pane -t 0
tmux attach-session -t $SESSION