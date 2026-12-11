#!/usr/bin/env bash
# chat.sh — 미션 대화창 (LLM 으로 도킹 베이 · 돌 부표를 정한다). run_all.sh 를 띄운 뒤 다른 터미널에서.
#
#   bash chat.sh                          # 대화창 (Claude Code 비대화 모드, Claude 계정 로그인 필요)
#   bash chat.sh --model sonnet           # 모델 지정
#   bash chat.sh --backend rule           # LLM 없이 낱말로만 (배선 시험용)
#   bash chat.sh --script cmds.txt        # 파일의 줄을 차례로 입력
#
#   전제 : WSL 에서 `claude` 를 한 번 실행해 Claude 계정(구독)으로 로그인해 둔다.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export PYTHONNOUSERSITE=1
export PATH="$HOME/.local/bin:$PATH"       # claude (Claude Code) 가 설치되는 자리
source /opt/ros/humble/setup.bash
mkdir -p "$HERE/logs/wsl"
exec python3 "$HERE/ros2/tp_perception/mission_chat.py" --log "$HERE/logs/wsl/mission_chat.log" "$@"
