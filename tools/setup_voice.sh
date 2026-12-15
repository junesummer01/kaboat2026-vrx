#!/usr/bin/env bash
# setup_voice.sh — 음성 명령용 가상환경 (~/capstone_ws/voice_venv) 을 만든다. sudo 필요 없음.
#   faster-whisper (로컬 음성 인식) · edge-tts (시험 음성 합성) · soundfile · numpy
#   ROS 쪽 파이썬과 섞이지 않게 따로 둔다 (요구조건 : 딥러닝 패키지는 가상환경에)
set -e
V="$HOME/capstone_ws/voice_venv"
python3 -m pip install -q --user virtualenv
python3 -m virtualenv -q "$V"
"$V/bin/pip" install -q faster-whisper edge-tts soundfile numpy
"$V/bin/python" -c "from faster_whisper import WhisperModel as W; [W(s, device='cpu', compute_type='int8') for s in ('base', 'small')]; print('Whisper base · small 받음')"
echo "준비 완료: $V"
