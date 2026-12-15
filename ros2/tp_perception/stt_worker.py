#!/usr/bin/env python3
"""stt_worker.py — 로컬 Whisper(faster-whisper) 음성 인식 작업자. 음성 가상환경(voice_venv)의 파이썬으로 돈다.

  ROS 쪽(voice_cmd.py · eval_voice.py)이 자식 프로세스로 띄우고 한 줄씩 주고받는다.
    입력 (stdin)   {"wav": "/경로/파일.wav"}
    출력 (stdout)  {"text": "...", "logprob": 평균 로그확률, "nospeech": 말 없음 확률, "sec": 걸린 시간}
  처음에 {"ready": true, ...} 한 줄을 낸다. 네트워크 · API 키 · Claude 토큰을 쓰지 않는다.

  python stt_worker.py --model small --device cpu
"""
import argparse
import json
import sys
import time

from faster_whisper import WhisperModel

#  명령 낱말을 미리 알려 주면 짧은 한국어 명령을 더 잘 받는다 (Whisper initial_prompt)
HINT = ('출발, 정지, 멈춰, 다시 가, 재개, 네, 아니, 취소, 1번 베이, 2번 베이, 3번 베이, 가운데 베이, 도킹, '
        '빨강, 초록, 파랑, 주황, 노랑, 삼각형, 원, 네모, 부표, 시계방향, 반시계방향.')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='small')
    ap.add_argument('--device', default='cpu')
    ap.add_argument('--compute', default='int8')
    ap.add_argument('--no-hint', action='store_true')
    a = ap.parse_args()
    t0 = time.time()
    try:
        m = WhisperModel(a.model, device=a.device, compute_type=a.compute)
    except Exception as e:  # noqa: BLE001 — GPU 가 안 되면 CPU 로
        sys.stderr.write('[stt] %s 실패 (%s) → cpu\n' % (a.device, e))
        a.device = 'cpu'
        m = WhisperModel(a.model, device='cpu', compute_type='int8')
    print(json.dumps({'ready': True, 'model': a.model, 'device': a.device, 'load_sec': round(time.time() - t0, 1)}),
          flush=True)
    for line in sys.stdin:
        try:
            req = json.loads(line)
            t1 = time.time()
            segs, _ = m.transcribe(req['wav'], language='ko', beam_size=5, vad_filter=False,
                                   initial_prompt=None if a.no_hint else HINT,
                                   condition_on_previous_text=False, temperature=0.0)
            segs = list(segs)
            text = ''.join(s.text for s in segs).strip()
            lp = min((s.avg_logprob for s in segs), default=-9.0)
            ns = max((s.no_speech_prob for s in segs), default=1.0)
            out = {'text': text, 'logprob': round(lp, 3), 'nospeech': round(ns, 3), 'sec': round(time.time() - t1, 3)}
        except Exception as e:  # noqa: BLE001 — 한 파일이 깨져도 작업자는 산다
            out = {'text': '', 'logprob': -9.0, 'nospeech': 1.0, 'sec': 0.0, 'error': str(e)}
        print(json.dumps(out, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
