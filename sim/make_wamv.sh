#!/usr/bin/env bash
# make_wamv.sh — 텀프로젝트 배(URDF)를 만든다. 강의 TP_vrx_lite/make_wamv_term.sh 의 lite 판과 같다
#   선미 좌·우 + 선수 추진기 (6 주차 배치) · 3D 라이다 16 줄 440 샘플 10 Hz 40 m · 카메라 640x360 10 Hz
#
#   bash sim/make_wamv.sh <출력 경로>
#
#   URDF 를 저장소에 넣지 않는 까닭 — xacro 가 ~/vrx_ws 의 절대경로를 박아 넣어 PC 마다 다르다
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:?출력 경로를 준다}"
source /opt/ros/humble/setup.bash
source "${VRX_WS:-$HOME/vrx_ws}/install/setup.bash"
export CA_LIDAR_BEAMS=16 CA_LIDAR_SAMPLES=440 CA_LIDAR_RATE=10 CA_LIDAR_RANGE=40
mkdir -p "$(dirname "$OUT")"
SRC="$(ros2 pkg prefix wamv_gazebo)/share/wamv_gazebo/urdf/wamv_gazebo.urdf.xacro"
xacro "$SRC" \
  yaml_thruster_generation:=true  thruster_xacro_file:="$HERE/wamv_bow_thrusters.xacro" \
  yaml_component_generation:=true component_xacro_file:="$HERE/wamv_term_components.xacro" > "$OUT"
#  카메라만 낮춘다 (wamv_camera 매크로는 1280x720 30 Hz 고정)
sed -i "s|<width>1280</width>|<width>640</width>|; s|<height>720</height>|<height>360</height>|" "$OUT"
sed -i "s|<update_rate>30.0</update_rate>|<update_rate>10.0</update_rate>|" "$OUT"
echo "배 URDF : $OUT ($(wc -l < "$OUT") 줄)"
