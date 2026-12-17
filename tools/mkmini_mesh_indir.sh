#!/bin/bash
# MK-mini resmi gorsel modelini (STL) indirir: Yuhesen YHS-ROBOT-Description deposu.
# Depoda lisans belirtilmedigi icin ag git'e GIRMEZ (.gitignore); her kurulumda bu betikle indirilir.
# Ag yalniz RViz gorseli icindir; Nav2 footprint'i ve carpisma kutusu kilavuz olculerinden gelir.
# Kullanim: ./tools/mkmini_mesh_indir.sh  (sonra: colcon build --packages-select rover_bringup)
set -e
COMMIT=c2d6caf23f5a4c7374db6f54e1f3691a5d49940f   # sabit surum (2026-07-01)
SHA256=20c1d3bae1d02704e9187cce2247d9e7bbefb025e773024d3954927880237fcd
URL="https://raw.githubusercontent.com/YUHESEN-Robot/YHS-ROBOT-Description/$COMMIT/MK-Robot/MK-mini-description-ros2/meshes/MK-mini.STL"
HEDEF="$(cd "$(dirname "$0")/.." && pwd)/src/rover_bringup/meshes/MK-mini.STL"
mkdir -p "$(dirname "$HEDEF")"
if [ -f "$HEDEF" ] && echo "$SHA256  $HEDEF" | sha256sum -c --status; then
    echo "Zaten var: $HEDEF"; exit 0
fi
curl -fsSL -o "$HEDEF.tmp" "$URL"
echo "$SHA256  $HEDEF.tmp" | sha256sum -c --status || { echo "HATA: sha256 uyusmuyor"; rm -f "$HEDEF.tmp"; exit 1; }
mv "$HEDEF.tmp" "$HEDEF"
echo "Indirildi: $HEDEF"
