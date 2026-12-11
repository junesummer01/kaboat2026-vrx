#!/usr/bin/env bash
# run_all.sh — 월드 · 배 · 인지 노드를 한 번에 띄운다 (WSL Ubuntu 22.04)
#
#   bash run_all.sh            # 가제보 창 + Rviz2 + 인지 노드
#   bash run_all.sh norviz     # Rviz2 없이
#   bash run_all.sh headless   # 가제보 창 없이 (주의 : 카메라·라이다가 안 나올 수 있다)
#
#   그 다음 Windows MATLAB 에서 simulink/TP_auto.slx 를 열고 Run.
#   배는 묶인 채로 기다리다가 Simulink 가 처음 추력을 내는 순간 풀린다 (release_node.py).
#   끝낼 때는 Ctrl+C 또는 bash stop.sh — gz sim 이 남으면 메모리를 끝없이 먹는다.
#
#   전제 : ROS 2 Humble · Gazebo Garden · ~/vrx_ws (osrf/vrx humble 브랜치 빌드)
#          다른 자리에 있으면  VRX_WS=/경로 bash run_all.sh
#  set -u 는 쓰지 않는다 — ROS setup.bash 가 미정의 변수를 건드린다

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OPT="${1:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
export PYTHONNOUSERSITE=1                 # ~/.local 의 NumPy 2 가 cv_bridge 를 깨뜨리는 일을 막는다
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"   # WSLg 에서 외장 GPU 로 그린다
VRX_WS="${VRX_WS:-$HOME/vrx_ws}"
source /opt/ros/humble/setup.bash
source "$VRX_WS/install/setup.bash" || { echo "VRX 워크스페이스가 없음: $VRX_WS"; exit 1; }

WORK="$HOME/capstone_ws/tp_auto"          # 한글 경로를 피한 작업 폴더
LOG="$HERE/logs/wsl"
mkdir -p "$WORK" "$LOG"
cp -f "$HERE/sim/haeyangnuri.sdf" "$WORK/haeyangnuri.sdf"
URDF="$WORK/wamv_tp.urdf"
if [ ! -f "$URDF" ] || [ "$HERE/sim/wamv_term_components.xacro" -nt "$URDF" ]; then
  bash "$HERE/sim/make_wamv.sh" "$URDF" || exit 1
fi

echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID   GZ_PARTITION=$GZ_PARTITION   (MATLAB 쪽 setup.m 의 ros_domain_id 와 같아야 한다)"
bash "$HERE/stop.sh" quiet

GZ="--render-engine-server ogre --render-engine-gui ogre"
if [ "$OPT" = "headless" ]; then ARGS=("headless:=true"); else ARGS=("extra_gz_args:=$GZ"); fi
ros2 launch "$HERE/sim/haeyang.launch.py" world:="$WORK/haeyangnuri" urdf:="$URDF" \
     x:=0 y:=-32 yaw:=1.5708 "${ARGS[@]}" > "$LOG/gazebo.log" 2>&1 &
echo "가제보를 띄우는 중 (로그 logs/wsl/gazebo.log) ..."
for i in $(seq 1 60); do
  ros2 topic list 2>/dev/null | grep -q front_camera_sensor/image_raw && break
  sleep 2
done
ros2 topic list 2>/dev/null | grep -q /wamv/thrusters/bow/thrust || { echo "토픽이 안 보임 — logs/wsl/gazebo.log 확인"; exit 1; }
echo "가제보 준비 완료"

P="$HERE/ros2/tp_perception"
python3 "$P/cloud_node.py"   > "$LOG/cloud_node.log"   2>&1 &
python3 "$P/camera_node.py"  > "$LOG/camera_node.log"  2>&1 &
python3 "$P/release_node.py" > "$LOG/release_node.log" 2>&1 &
python3 "$P/viz_node.py"     > "$LOG/viz_node.log"     2>&1 &
python3 "$P/arc_avoidance.py" > "$LOG/arc_avoidance.log" 2>&1 &
python3 "$P/buoy_fusion_node.py" > "$LOG/buoy_fusion.log" 2>&1 &
echo "노드 실행 : cloud_node · camera_node · release_node · viz_node(Rviz2 마커) · arc_avoidance(대회 아크뱅크 회피) · buoy_fusion(탐색 부표 퓨전)"
if [ "$OPT" != "norviz" ] && [ "$OPT" != "headless" ]; then
  rviz2 -d "$HERE/sim/tp.rviz" > "$LOG/rviz.log" 2>&1 &
fi

cat <<EOF

=====================================================================
 준비 완료.  Windows MATLAB 에서 :
     cd <이 저장소>;  addpath tools;  run_trial          (캐시 정리 · GCS · 기록까지 자동)
     또는  clean_cache;  setup;  open_system('simulink/TP_auto');   → Run
 대화로 도킹 베이 · 돌 부표 정하기 : 다른 터미널에서  bash chat.sh
 배는 Simulink 가 첫 추력을 낼 때 풀린다.
 끝낼 때 : 이 창에서 Ctrl+C  (또는 다른 창에서 bash stop.sh)
=====================================================================
EOF
trap 'bash "$HERE/stop.sh"; exit 0' INT TERM
wait
