#!/bin/bash
# Swegeo RTD100: calisan alicidan 2026-12-17'de okunan ayarlari yeni (ayni model) aliciya yukler.
#   okunan: COMCONFIG -> COM1..4 115200 N 8 1, arayuz AUTO
#           LOGLIST   -> COM1: GPGGA ONTIME 1, BESTPOSA ONTIME 0.2, HEADINGA ONTIME 0.2
# Docker icinde calistirin; GPS surucusunu (swegeo_node) durdurur. Sonra: NTRIP=1 ./rover_launch.sh
# Kullanim: bash gnss_ayar_yukle.sh [port]
P="${1:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}"
pkill -f swegeo_node; sleep 2
BAUD=""
for b in 115200 9600 38400 57600 230400 460800; do
  stty -F "$P" $b raw -echo
  if timeout 3 cat "$P" | grep -a -q -E '^\$G|^#[A-Z]+A,|<OK'; then BAUD=$b; break; fi
done
[ -z "$BAUD" ] && { echo "HATA: alicidan anlamli veri gelmedi (baud bulunamadi)"; exit 1; }
echo "Alici $BAUD baud'da yanit veriyor"
stty -F "$P" $BAUD raw -echo
exec 3<>"$P"; cat <&3 > /tmp/gnss_yukle.txt & CP=$!
gonder(){ printf '%s\r\n' "$1" >&3; sleep 1.5; }
if [ "$BAUD" != 115200 ]; then
  gonder "COM COM1 115200 N 8 1 N OFF"
  kill $CP; exec 3>&-; stty -F "$P" 115200 raw -echo; exec 3<>"$P"; cat <&3 >> /tmp/gnss_yukle.txt & CP=$!
fi
gonder "UNLOGALL COM1"
gonder "LOG COM1 GPGGA ONTIME 1"
gonder "LOG COM1 BESTPOSA ONTIME 0.2"
gonder "LOG COM1 HEADINGA ONTIME 0.2"
# Ana anten solda, ikinci sagda (2026-12-25): ham yon burundan 90 derece sagda -> alici duzeltir
gonder "HEADINGOFFSET -90.0 0.0"
gonder "SAVECONFIG"
gonder "LOG LOGLISTA ONCE"
gonder "LOG COMCONFIGA ONCE"
kill $CP; exec 3>&-
echo "--- alici yanitlari ---"
grep -a -E '^<|^#LOGLISTA|^#COMCONFIGA' /tmp/gnss_yukle.txt | tr -d '\r' | cut -c1-240
