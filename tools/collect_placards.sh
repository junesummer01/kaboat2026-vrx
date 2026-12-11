#!/usr/bin/env bash
# collect_placards.sh — 표식 배치를 바꾼 월드 넷을 차례로 띄워 도킹 표식 사진을 모은다 (VLM 비교 실험용)
#
#   bash tools/collect_placards.sh [출력폴더]      기본 ~/capstone_ws/tp_auto/vlm_frames
#
#   배치마다  월드 복사본 생성 → 가제보 → 배를 풀고 자리 8 곳으로 옮기며 사진 15 장씩 → 끔
#   원본 sim/haeyangnuri.sdf 와 run_all.sh 가 쓰는 작업 월드는 건드리지 않는다.
#   다 모은 뒤  python3 ros2/tp_perception/eval_vision.py <출력폴더>  로 비교한다.

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$HOME/capstone_ws/tp_auto/vlm_frames}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
export PYTHONNOUSERSITE=1
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
source /opt/ros/humble/setup.bash
source "${VRX_WS:-$HOME/vrx_ws}/install/setup.bash" || exit 1

URDF="$HOME/capstone_ws/tp_auto/wamv_tp.urdf"
[ -f "$URDF" ] || bash "$HERE/sim/make_wamv.sh" "$URDF" || exit 1
WDIR="$HOME/capstone_ws/tp_auto/vlm_world"      # 파일 이름이 월드 이름(haeyangnuri)과 같아야 해서 폴더를 따로 둔다
LOG="$HERE/logs/wsl"
mkdir -p "$OUT" "$WDIR" "$LOG"

#  태그  서 · 가운데 · 동   (A0 = 지금 월드 그대로)
LAYOUTS=(
  "A0 blue:square green:circle red:triangle"
  "A1 red:circle yellow:triangle green:square"
  "A2 orange:triangle blue:circle red:square"
  "A3 yellow:circle orange:square blue:triangle"
)

for L in "${LAYOUTS[@]}"; do
  set -- $L
  TAG=$1; W=$2; C=$3; E=$4
  if grep -q "\"tag\": \"$TAG\"" "$OUT/frames.jsonl" 2>/dev/null; then echo "$TAG 은 이미 있음 — 건너뜀"; continue; fi
  python3 "$HERE/tools/placard_world.py" "$HERE/sim/haeyangnuri.sdf" "$WDIR/haeyangnuri.sdf" "$W" "$C" "$E" || exit 1
  bash "$HERE/stop.sh" quiet
  ros2 launch "$HERE/sim/haeyang.launch.py" world:="$WDIR/haeyangnuri" urdf:="$URDF" \
       x:=0 y:=-32 yaw:=1.5708 extra_gz_args:="--render-engine-server ogre --render-engine-gui ogre" \
       > "$LOG/vlm_gazebo_$TAG.log" 2>&1 &
  for i in $(seq 1 60); do
    ros2 topic list 2>/dev/null | grep -q front_camera_sensor/image_raw && break
    sleep 2
  done
  sleep 8
  gz topic -t /vrx/release -m gz.msgs.Empty -p ''
  python3 "$HERE/ros2/tp_perception/grab_frames.py" --out "$OUT" --tag "$TAG" --truth "$W,$C,$E"
  rc=$?
  bash "$HERE/stop.sh" quiet
  [ $rc -eq 0 ] || { echo "$TAG 수집 실패"; exit 1; }
done
echo "모음 : $OUT  ($(ls "$OUT"/*.png 2>/dev/null | wc -l) 장)"
