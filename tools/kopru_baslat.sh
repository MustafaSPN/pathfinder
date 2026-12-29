#!/bin/bash
# micro-ROS ajani (ESP32 koprusu), yalniz kablolu ag adresiyle (2026-12-26).
# Ajan FastDDS kullanir; cyclonedds.xml onu baglamaz. Acilista butun ag adreslerini duyurur ve listeyi yenilemez:
# telefon Wi-Fi'i kopunca hiz komutlari silinmis adrese gitti, arac gorev varken kimildamadi.
IP=""
for _ in $(seq 1 20); do
    # konteynerde 'ip' komutu yok
    IP=$(python3 -c "import fcntl,socket,struct;print(socket.inet_ntoa(fcntl.ioctl(socket.socket(socket.AF_INET,socket.SOCK_DGRAM),0x8915,struct.pack('256s',b'eth0'))[20:24]))" 2>/dev/null)
    [ -n "$IP" ] && break
    sleep 0.5
done
if [ -n "$IP" ]; then
    P=/tmp/kopru_fastdds.xml
    cat > $P <<X
<?xml version="1.0" encoding="UTF-8" ?>
<dds><profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors><transport_descriptor>
    <transport_id>kablo</transport_id><type>UDPv4</type>
    <interfaceWhiteList><address>$IP</address></interfaceWhiteList>
  </transport_descriptor></transport_descriptors>
  <participant profile_name="kopru" is_default_profile="true"><rtps>
    <userTransports><transport_id>kablo</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports>
  </rtps></participant>
</profiles></dds>
X
    export FASTRTPS_DEFAULT_PROFILES_FILE=$P
    echo "kopru yalniz kablolu ag: $IP"
else
    echo "UYARI: eth0 adresi yok, kopru butun aglari kullanacak"
fi
exec ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 --baudrate 115200
