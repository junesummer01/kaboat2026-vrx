#!/usr/bin/env bash
# setup_rl.sh — 부표 선회 강화학습용 가상환경 (~/capstone_ws/rl_venv) 을 만든다. sudo 필요 없음.
#   torch (CPU) · stable-baselines3 · gymnasium · scipy · matplotlib
#   ROS 쪽 파이썬과 섞이지 않게 따로 둔다 (요구조건 : 딥러닝 패키지는 가상환경에)
#   Simulink 주행에는 필요 없음 — 정책은 simulink/orbit_policy.mat 로 들어 있다
set -e
V="$HOME/capstone_ws/rl_venv"
python3 -m pip install -q --user virtualenv
[ -x "$V/bin/python" ] || python3 -m virtualenv -q "$V"
"$V/bin/pip" install -q torch --index-url https://download.pytorch.org/whl/cpu
"$V/bin/pip" install -q stable-baselines3 gymnasium scipy matplotlib numpy
"$V/bin/python" -c "import torch, stable_baselines3; print('torch', torch.__version__, '· sb3', stable_baselines3.__version__)"
echo "준비 완료: $V"
