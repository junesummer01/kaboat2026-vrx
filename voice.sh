#!/usr/bin/env bash
# voice.sh — 음성 명령 (출발 · 정지 · 재개 · 목표 변경). run_all.sh 를 띄운 뒤 다른 터미널에서.
#
#   bash voice.sh --mic                     # 마이크로 말하기 (WSLg PulseAudio)
#   bash voice.sh --play 목록.txt           # 음성 파일을 차례로 들려 줌 ('wait 상태' · 'sleep 초' · wav 경로)
#   bash voice.sh --text                    # 음성 없이 글자로 (비교 기준)
#   bash voice.sh --mic --model base        # Whisper 모델 (base 빠름 · small 기본)
#
#   음성 인식은 로컬 Whisper (faster-whisper) — 네트워크 · API 키 · Claude 토큰을 쓰지 않는다.
#   처음 한 번 음성 가상환경을 만든다 :  bash tools/setup_voice.sh
#   출발을 음성으로 하려면 MATLAB 에서  START_MODE = 1; run_trial
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
[ -x "$HOME/capstone_ws/voice_venv/bin/python" ] || { echo "음성 가상환경이 없음 — bash tools/setup_voice.sh"; exit 1; }
mkdir -p "$HERE/logs/wsl"
exec python3 "$HERE/ros2/tp_perception/voice_cmd.py" --log "$HERE/logs/wsl/voice_cmd.jsonl" "$@"
