#!/usr/bin/env python3
"""voice_cmd.py — 음성으로 출발 · 정지 · 재개 · 목표 변경 (F3). 로컬 Whisper + 고정 문법, LLM · 토큰 없음.

  흐름   소리 → (말 구간 자르기) → stt_worker.py (Whisper, 음성 가상환경) → 글자
         → voice_grammar.parse (명령 문법) → voice_grammar.gate (확신도 문턱) → 안전 규칙 → 토픽
  출력   /tp/cmd/run     Vector3 x = 1 출발·재개, 2 정지   (0.5 s 마다 다시 보냄, Simulink 는 마지막 값 유지)
         /tp/cmd/dock    /tp/cmd/loiter                    (mission_chat 과 같은 약속, 음성으로 정했을 때만 보냄)
  안전 규칙
    - 못 알아들음 · 확신 낮음 · 말 없음 · 문법에 없는 말 → 아무것도 안 함, "다시 말해 주세요"
    - 정지 → 확인 없이 바로 (잘못 알아들어도 결과가 멈춤 = 안전한 쪽). 기다리던 확인도 지움
    - 출발 · 재개 · 목표 변경 → 되묻고 10 초 안에 "네" 가 와야 실행. "아니" · 시간 초과 → 취소
    - 이 노드가 죽으면 Simulink 는 마지막 값을 유지 — 멈춘 배는 멈춘 채로 있다
  입력 방식
    --mic            마이크 (WSLg PulseAudio, 설치 없이 libpulse-simple)
    --play FILE      한 줄씩: 'wait <상태이름>' · 'sleep <초>' · '<wav 경로>' (그 파일을 들은 것처럼)
    --text           키보드로 글자를 침 (음성 없이 — 비교 기준)

  쓰는 법 (WSL)   bash voice.sh --mic      /   bash voice.sh --play docs/voice_compare/demo_play.txt
"""
import argparse
import ctypes
import json
import math
import os
import subprocess
import tempfile
import threading
import time
import wave

import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node

import voice_grammar as vg
from percep_common import OUT_QOS

HERE = os.path.dirname(os.path.abspath(__file__))
VENV_PY = os.path.expanduser('~/capstone_ws/voice_venv/bin/python')
STATES = ['Wait', 'Gates', 'WP1Go', 'WP1Hold', 'DockLook', 'DockId', 'DockAlign', 'DockIn', 'DockStay',
          'DockOut', 'SearchGo', 'SearchLook', 'SearchCircle', 'WP2Go', 'WP2Hold', 'Obstacle', 'Goal',
          'Done', 'DockExit', 'DockVia', 'WP2Via', 'ObsEntry', 'ObsDetour', 'ScanGo', 'ScanSpin', 'BuoyGo', 'BuoyOrbit']
CONFIRM_SEC = 10.0


# ---------------------------------------------------------------------- 음성 인식 작업자
class Stt:
    def __init__(self, model='small', device='cpu'):
        self.p = subprocess.Popen([VENV_PY, os.path.join(HERE, 'stt_worker.py'), '--model', model, '--device', device],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        self.info = json.loads(self.p.stdout.readline())
        self.lock = threading.Lock()

    def __call__(self, wav):
        with self.lock:
            self.p.stdin.write(json.dumps({'wav': wav}) + '\n')
            self.p.stdin.flush()
            return json.loads(self.p.stdout.readline())


# ---------------------------------------------------------------------- 마이크 (PulseAudio)
class Mic:
    """libpulse-simple 로 16 kHz 모노 녹음. 에너지로 말 구간을 자른다"""

    class Spec(ctypes.Structure):
        _fields_ = [('format', ctypes.c_int), ('rate', ctypes.c_uint32), ('channels', ctypes.c_uint8)]

    def __init__(self, rate=16000):
        self.pa = ctypes.CDLL('libpulse-simple.so.0')
        self.pa.pa_simple_new.restype = ctypes.c_void_p
        err = ctypes.c_int()
        spec = Mic.Spec(3, rate, 1)                      # PA_SAMPLE_S16LE
        self.s = self.pa.pa_simple_new(None, b'tp_voice', 2, None, b'mic', ctypes.byref(spec), None, None,
                                       ctypes.byref(err))
        if not self.s:
            raise RuntimeError('마이크를 열지 못함 (pulse err %d)' % err.value)
        self.rate = rate

    def frame(self, ms=30):
        n = int(self.rate * ms / 1000) * 2
        buf = ctypes.create_string_buffer(n)
        err = ctypes.c_int()
        self.pa.pa_simple_read(ctypes.c_void_p(self.s), buf, n, ctypes.byref(err))
        return buf.raw

    def utterance(self, start_db=12.0, end_sil=0.7, max_sec=6.0):
        """잡음 바닥보다 start_db 이상 커지면 시작, end_sil 초 조용하면 끝. wav 경로를 낸다"""
        import array
        floor = None
        rec, quiet, on = [], 0.0, False
        while True:
            f = self.frame()
            a = array.array('h', f)
            e = 20 * math.log10(max(1.0, math.sqrt(sum(x * x for x in a) / len(a))))
            floor = e if floor is None else (0.98 * floor + 0.02 * e if not on else floor)
            if not on and e > floor + start_db:
                on, rec = True, [f]
                continue
            if on:
                rec.append(f)
                quiet = quiet + 0.03 if e < floor + start_db / 2 else 0.0
                if quiet > end_sil or len(rec) * 0.03 > max_sec:
                    path = tempfile.mktemp(suffix='.wav', prefix='tp_voice_')
                    with wave.open(path, 'wb') as w:
                        w.setnchannels(1)
                        w.setsampwidth(2)
                        w.setframerate(self.rate)
                        w.writeframes(b''.join(rec))
                    return path


# ---------------------------------------------------------------------- ROS
class VoiceNode(Node):
    def __init__(self):
        super().__init__('voice_cmd')
        self.pub_run = self.create_publisher(Vector3, '/tp/cmd/run', OUT_QOS)
        self.pub_dock = self.create_publisher(Vector3, '/tp/cmd/dock', OUT_QOS)
        self.pub_loi = self.create_publisher(Vector3, '/tp/cmd/loiter', OUT_QOS)
        self.create_subscription(Twist, '/tp/mission/state', self.on_state, 10)
        self.state = None
        self.run = None
        self.dock = None
        self.loiter = None
        self.create_timer(0.5, self.republish)

    def on_state(self, m):
        self.state = int(m.linear.x)

    def state_name(self):
        return STATES[self.state] if self.state is not None and 0 <= self.state < len(STATES) else '-'

    def republish(self):
        if self.run is not None:
            self.pub_run.publish(Vector3(x=float(self.run)))
        if self.dock:
            self.pub_dock.publish(Vector3(x=float(self.dock[0]), y=float(self.dock[1]), z=float(self.dock[2])))
        if self.loiter:
            self.pub_loi.publish(Vector3(x=float(self.loiter[0]), y=float(self.loiter[1]), z=1.0))


# ---------------------------------------------------------------------- 대화 규칙
class Dialog:
    def __init__(self, node, log):
        self.node, self.log = node, log
        self.pending = None          # (cmd, 시각)

    def say(self, s):
        print('배> ' + s, flush=True)

    def execute(self, c):
        n = self.node
        if c['intent'] in ('start', 'resume'):
            n.run = 1
        elif c['intent'] == 'stop':
            n.run = 2
        elif c['intent'] == 'dock':
            n.dock = (c['bay'], 0, 0) if c.get('bay') else (0, c['color'], c['shape'])
        elif c['intent'] == 'loiter':
            n.loiter = (c['sel'], c['cw'])
        n.republish()
        return '[전송] ' + vg.describe(c)

    def hear(self, stt, source, src_file=None):
        raw = vg.parse(stt.get('text', ''))
        cmd, why = vg.gate(stt, raw)
        if self.pending and time.time() - self.pending[1] > CONFIRM_SEC:
            self.say('확인이 없어 취소함: ' + vg.describe(self.pending[0]))
            self.pending = None
        action = None
        if cmd is None:
            action = '무시 (%s)' % why
            self.say('다시 말해 주세요 (%s)' % why)
        elif cmd['intent'] == 'stop':
            self.pending = None
            action = self.execute(cmd)
            self.say('정지합니다. 그 자리에서 위치유지.')
        elif cmd['intent'] == 'yes':
            if self.pending:
                action = self.execute(self.pending[0])
                self.say('실행: ' + vg.describe(self.pending[0]))
                self.pending = None
            else:
                action = '무시 (확인할 명령 없음)'
                self.say('확인할 명령이 없어요.')
        elif cmd['intent'] == 'no':
            action = '취소' if self.pending else '무시 (확인할 명령 없음)'
            self.say('취소했어요.' if self.pending else '취소할 명령이 없어요.')
            self.pending = None
        else:
            self.pending = (cmd, time.time())
            action = '확인 요청'
            self.say('%s — 맞으면 "네" 라고 해 주세요.' % vg.describe(cmd))
        rec = {'time': time.strftime('%H:%M:%S'), 'state': self.node.state_name(), 'source': source,
               'file': src_file, 'text': stt.get('text'), 'logprob': stt.get('logprob'),
               'nospeech': stt.get('nospeech'), 'stt_sec': stt.get('sec'), 'parsed': raw, 'gate': why,
               'action': action, 'run': self.node.run}
        self.log.write(json.dumps(rec, ensure_ascii=False) + '\n')
        self.log.flush()
        print('   [%s] 들음 "%s" (logprob %s, nospeech %s, %.2f s) → %s' % (
            rec['state'], rec['text'], rec['logprob'], rec['nospeech'], stt.get('sec') or 0, action), flush=True)


def spin_quiet(node):
    try:
        rclpy.spin(node)
    except Exception:  # noqa: BLE001
        pass


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--mic', action='store_true')
    g.add_argument('--play', default=None)
    g.add_argument('--text', action='store_true')
    ap.add_argument('--model', default='small')
    ap.add_argument('--device', default='cpu')
    ap.add_argument('--log', default='voice_cmd.jsonl')
    a = ap.parse_args()

    rclpy.init()
    node = VoiceNode()
    threading.Thread(target=spin_quiet, args=(node,), daemon=True).start()
    log = open(a.log, 'a', encoding='utf-8')
    dlg = Dialog(node, log)
    stt = None
    if not a.text:
        print('Whisper %s 불러오는 중 ...' % a.model, flush=True)
        stt = Stt(a.model, a.device)
        print('준비됨 (%s, %s, %.1f s)' % (stt.info['model'], stt.info['device'], stt.info['load_sec']), flush=True)

    try:
        if a.text:
            print('음성 없이 글자로: 출발 · 정지 · 다시 가 · 네 · 아니 · "2번 베이" · "노랑만 돌아" ... (빈 줄 = 끝)')
            while True:
                s = input('나> ').strip()
                if not s:
                    break
                dlg.hear({'text': s, 'logprob': 0.0, 'nospeech': 0.0, 'sec': 0.0}, 'text')
        elif a.mic:
            mic = Mic()
            print('말하세요 (Ctrl+C 로 끝)')
            while True:
                w = mic.utterance()
                dlg.hear(stt(w), 'mic', w)
                os.remove(w)
        else:
            for line in open(a.play, encoding='utf-8'):
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                if line.startswith('wait '):
                    want = line.split(None, 1)[1]
                    print('… 미션 상태 %s 를 기다림' % want, flush=True)
                    while node.state_name() != want:
                        time.sleep(0.2)
                elif line.startswith('sleep '):
                    time.sleep(float(line.split()[1]))
                else:
                    w = os.path.expanduser(line)
                    if not os.path.isabs(w):                  # 상대 경로 = 목록 파일 기준
                        w = os.path.join(os.path.dirname(os.path.abspath(a.play)), w)
                    print('\n(음성 파일) %s' % os.path.basename(w), flush=True)
                    dlg.hear(stt(w), 'play', os.path.basename(w))
            print('재생 목록 끝 — 명령을 계속 보냅니다 (Ctrl+C 로 종료)', flush=True)
            while rclpy.ok():
                time.sleep(1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
