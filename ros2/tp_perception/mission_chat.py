#!/usr/bin/env python3
"""mission_chat.py — LLM 과 대화해 도킹 베이와 로이터링(선회)할 부표를 정한다.

  LLM 은 배를 직접 조종하지 않는다. 대화로 "목표" 만 정하고, 확인을 받은 뒤 토픽으로 넘긴다.
  실제 주행은 Simulink Stateflow 가 한다 (명령이 없으면 setup.m 의 CMD_WAIT 초 뒤 기본 설정대로).

  출력 (2 Hz 로 계속 다시 보냄 — Simulink 가 언제 붙어도 받는다)
    /tp/cmd/dock    geometry_msgs/Vector3  x = 베이 번호 (1 서 · 2 가운데 · 3 동, 0 = 표식으로 찾음)
                                           y = 표식 색 (1 빨강 2 초록 3 파랑 4 주황 5 노랑), z = 표식 모양 (1 삼각 2 원 3 네모)
    /tp/cmd/loiter  geometry_msgs/Vector3  x = 돌 부표 비트 (1 빨강 · 2 초록 · 4 노랑), y = 시계방향 비트, z = 1
  입력 (상황 설명용)
    /tp/mission/state  Twist  linear = (sid, seg, mode)  angular = (aux, bay, dirc)
    /tp/placard        Twist  linear = 서·가운데·동 표식 색,  angular = 모양
    /tp/buoy/red · green · yellow  Vector3  x 북, y 동 (0 0 = 아직 못 찾음)

  LLM 백엔드
    claude  (기본) — Claude Code 비대화 모드 `claude -p`. Claude 계정(Pro 구독) 로그인으로 돌아 추가 비용이 없다.
    rule           — LLM 없이 낱말로만 읽는 시험용 (Claude Code 로그인 없이 배선 확인할 때)

  VLM 표식 읽기 (--vision)
    배가 DockId (표식 보는 자리) 에 들면 그 순간의 카메라 사진 한 장을 VLM(haiku)에 넣어 표식을 읽는다.
    VLM 은 보이는 표식의 색 · 모양 · 화면 위치만 읽고, 베이는 배 자세로 배정한다 (vlm_placard.py).
    표식(색·모양)으로 도킹을 정해 두었으면 VLM 이 찾은 베이 번호를 /tp/cmd/dock 으로 보낸다.
    단 OpenCV(/tp/placard) 가 확실히 다르게 본 경우에는 덮어쓰지 않고 알린다 — 그때는 OpenCV 판정대로 간다.
    대화창에서 "표식" 을 치면 아무 때나 한 번 읽는다.

  쓰는 법 (WSL)
    bash chat.sh                       # 대화창
    bash chat.sh --vision              # 대화창 + VLM 표식 읽기
    bash chat.sh --script cmds.txt     # 파일의 줄을 차례로 입력 (한 줄 = 한 번 말하기)
"""
import argparse
import json
import re
import subprocess
import sys
import threading
import time
import uuid

import math

import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node

import vlm_placard as vp
from percep_common import CAM_IMAGE, CAM_INFO, OUT_QOS, SENSOR_QOS

STATES = ['Wait', 'Gates', 'WP1Go', 'WP1Hold', 'DockLook', 'DockId', 'DockAlign', 'DockIn', 'DockStay',
          'DockOut', 'SearchGo', 'SearchLook', 'SearchCircle', 'WP2Go', 'WP2Hold', 'Obstacle', 'Goal',
          'Done', 'DockExit', 'DockVia', 'WP2Via', 'ObsEntry', 'ObsDetour', 'ScanGo', 'ScanSpin', 'BuoyGo', 'BuoyOrbit']
STATE_KO = {
    'Wait': '출발 대기', 'Gates': '구간1 항로추종', 'WP1Go': '구간2 WP1 접근', 'WP1Hold': '구간2 WP1 위치유지',
    'DockVia': '구간3 도크로 이동', 'DockLook': '구간3 표식 보는 자리로 이동', 'DockId': '구간3 도킹 베이 판단 (명령 대기 가능)',
    'DockAlign': '구간3 베이 앞 정렬', 'DockIn': '구간3 베이 진입', 'DockStay': '구간3 베이 안 정지',
    'DockOut': '구간3 베이에서 나옴', 'DockExit': '구간3 도크 이탈',
    'ScanGo': '구간4 탐색 관측 지점으로 이동', 'ScanSpin': '구간4 제자리 훑기 (부표 찾는 중, 명령 대기 가능)',
    'BuoyGo': '구간4 부표로 이동', 'BuoyOrbit': '구간4 부표 선회 중',
    'SearchGo': '구간4 탐색(좌표)', 'SearchLook': '구간4 색 확인', 'SearchCircle': '구간4 선회',
    'WP2Via': '구간5 WP2 로 이동', 'WP2Go': '구간5 WP2 접근', 'WP2Hold': '구간5 WP2 위치유지',
    'ObsEntry': '구간6 장애물 구간 진입', 'Obstacle': '구간6 장애물 회피', 'ObsDetour': '구간6 우회',
    'Goal': '구간7 종료 게이트', 'Done': '완주'}
COLOR_KO = {0: '모름', 1: '빨강', 2: '초록', 3: '파랑', 4: '주황', 5: '노랑'}
SHAPE_KO = {0: '모름', 1: '삼각형', 2: '원', 3: '네모'}
BAY_KO = {1: '서쪽(1번)', 2: '가운데(2번)', 3: '동쪽(3번)'}
BUOYS = ('red', 'green', 'yellow')
BUOY_KO = {'red': '빨강', 'green': '초록', 'yellow': '노랑'}
BUOY_BIT = {'red': 1, 'green': 2, 'yellow': 4}
VCOLOR_KO = {'red': '빨강', 'green': '초록', 'blue': '파랑', 'orange': '주황', 'yellow': '노랑'}
VSHAPE_KO = {'triangle': '삼각형', 'circle': '원', 'square': '네모'}
ID_VCOLOR = {v: k for k, v in vp.COLOR_ID.items()}
ID_VSHAPE = {v: k for k, v in vp.SHAPE_ID.items()}

SYSTEM = """너는 무인수상정(WAM-V) 자율운항 미션의 지휘 보조다. 사용자(운용자)와 한국어로 대화해
두 가지를 정한다.
 1) 도킹: 세 베이 중 어디에 댈지. 베이 번호(1 서쪽, 2 가운데, 3 동쪽)로 정하거나,
    베이 뒤 표식의 색(빨강 초록 파랑 주황 노랑)과 모양(삼각형 원 네모)으로 정한다.
    표식으로 정하면 배가 카메라로 그 표식이 붙은 베이를 찾는다.
 2) 로이터링: 탐색 구역의 부표 빨강·초록·노랑 중 어느 것을 한 바퀴 돌지, 부표마다 시계/반시계 방향.
    도는 순서는 배가 가까운 것부터 정한다 (순서는 지정할 수 없다고 안내).
    방향을 말하지 않은 부표는 기본 규칙: 빨강·초록 시계, 노랑 반시계.

규칙
- 너는 배를 직접 조종하지 않는다. 목표만 정한다. 속도·경로·다른 구간에 대한 요청은 할 수 없다고 짧게 말한다.
- 명령을 보내기 전에 반드시 정리해서 한 번 확인을 받는다. 확인 질문을 하는 턴에는 apply_* 를 false 로 둔다.
  사용자가 "응/좋아/그래/보내" 등으로 확인한 다음 턴에만 apply_dock / apply_loiter 를 true 로 하고 값을 채운다.
  사용자가 처음부터 "바로 보내" 처럼 확인을 생략하라고 하면 바로 true 로 해도 된다.
- 모호하면 되묻는다. 지금 상황(STATUS)에 나온 표식·부표 정보를 활용해 답한다.
- 이미 지난 구간(예: 도킹이 끝난 뒤의 도킹 명령)은 반영되지 않는다고 알려 준다.
- reply 는 짧고 자연스러운 한국어 1~3 문장.
- 값: dock_bay 1~3 또는 0(표식으로), dock_color 0~5, dock_shape 0~3 (bay 를 쓰면 색·모양은 0).
  loiter_buoys 는 돌 부표 색 목록(red green yellow), loiter_cw 는 그중 시계방향으로 돌 부표 목록.
"""
SYSTEM_VISION = SYSTEM + """- STATUS 에 "VLM 이 읽은 표식" 이 있으면 그것이 가장 믿을 만한 표식 정보다 (카메라 사진을 VLM 이 직접 읽은 것).
  사용자가 표식을 물으면 그것으로 답한다. 표식으로 도킹을 정하면 배가 VLM 판정으로 베이를 고른다.
"""

SCHEMA = {
    'type': 'object',
    'properties': {
        'reply': {'type': 'string'},
        'apply_dock': {'type': 'boolean'},
        'dock_bay': {'type': 'integer', 'minimum': 0, 'maximum': 3},
        'dock_color': {'type': 'integer', 'minimum': 0, 'maximum': 5},
        'dock_shape': {'type': 'integer', 'minimum': 0, 'maximum': 3},
        'apply_loiter': {'type': 'boolean'},
        'loiter_buoys': {'type': 'array', 'items': {'type': 'string', 'enum': list(BUOYS)}},
        'loiter_cw': {'type': 'array', 'items': {'type': 'string', 'enum': list(BUOYS)}},
    },
    'required': ['reply', 'apply_dock', 'apply_loiter'],
    'additionalProperties': False,
}


# ---------------------------------------------------------------------- ROS
class ChatNode(Node):
    def __init__(self, vision=False, vlm_model='haiku', vlm_log=None):
        super().__init__('mission_chat')
        self.pub_dock = self.create_publisher(Vector3, '/tp/cmd/dock', OUT_QOS)
        self.pub_loi = self.create_publisher(Vector3, '/tp/cmd/loiter', OUT_QOS)
        self.create_subscription(Twist, '/tp/mission/state', self.on_state, 10)
        self.create_subscription(Twist, '/tp/placard', self.on_placard, OUT_QOS)
        self.buoy = {c: (0.0, 0.0) for c in BUOYS}
        for c in BUOYS:
            self.create_subscription(Vector3, '/tp/buoy/' + c, lambda m, c=c: self.on_buoy(c, m), OUT_QOS)
        self.state = None
        self.placard = None
        self.dock = None      # (bay, color, shape)
        self.dock_target = None   # (color, shape) — 표식으로 정한 목표. VLM 이 베이 번호로 바꿀 때 쓴다
        self.loiter = None    # (sel, cw)
        self.create_timer(0.5, self.republish)
        #  VLM 표식 읽기
        self.vision, self.vlm_model, self.vlm_log = vision, vlm_model, vlm_log
        self.vlm = None       # 서 · 가운데 · 동 [(color, shape) 이름] — VLM 이 읽은 것
        self.vlm_busy = False
        self.vlm_tries = 0
        self.vlm_lock = threading.Lock()
        if vision:
            import cv2
            from cv_bridge import CvBridge
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import CameraInfo, Image
            self.cv2, self.bridge = cv2, CvBridge()
            self.img = self.cam = self.k = None
            self.create_subscription(Image, CAM_IMAGE, self.on_img, SENSOR_QOS)
            self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
            self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry',
                                     self.on_odom, SENSOR_QOS)
            self.create_timer(1.0, self.vision_tick)

    # -------------------------------------------------------------- VLM
    def on_img(self, m):
        self.img = m

    def on_info(self, m):
        self.k = (float(m.k[0]), float(m.k[2]), int(m.width))

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        #  camera_node 와 같이 카메라는 선체 앞 1.0 m
        self.cam = (m.pose.pose.position.x + math.cos(yaw), m.pose.pose.position.y + math.sin(yaw),
                    math.degrees(yaw))

    def vision_tick(self):
        """표식 보는 자리(DockId)에 들면 한 번 읽는다. 못 읽으면 3 번까지 다시"""
        if self.state is None or self.vlm is not None or self.vlm_busy or self.vlm_tries >= 3:
            return
        if STATES[self.state[0]] == 'DockId':
            self.read_placards_async('DockId 도착')

    def read_placards_async(self, why):
        with self.vlm_lock:
            if self.vlm_busy:
                return False
            self.vlm_busy = True
        threading.Thread(target=self.read_placards, args=(why,), daemon=True).start()
        return True

    def read_placards(self, why):
        try:
            img, cam, k = self.img, self.cam, self.k
            if img is None or cam is None or k is None:
                say('[VLM] 카메라 사진이나 배 자세가 아직 없음')
                return
            bgr = self.bridge.imgmsg_to_cv2(img, desired_encoding='bgr8')
            png = self.cv2.imencode('.png', bgr)[1].tobytes()
            say('[VLM] 표식 읽는 중 (%s) ...' % why)
            r = vp.call(png, model=self.vlm_model)
            ans = vp.assign(r['parsed'], cam, k[0], k[1], k[2])
            self.vlm_tries += 1
            if self.vlm_log:
                stamp = time.strftime('%Y%m%d_%H%M%S')
                f = '%s_%s.png' % (self.vlm_log.rsplit('.', 1)[0], stamp)
                self.cv2.imwrite(f, bgr)
                with open(self.vlm_log, 'a', encoding='utf-8') as lf:
                    lf.write(json.dumps({'time': stamp, 'why': why, 'image': f, 'cam_pose': cam,
                                         'model': self.vlm_model, 'system': vp.SYSTEM, 'prompt': vp.PROMPT,
                                         'output': r.get('output'), 'parsed': r.get('parsed'),
                                         'bays': ans, 'opencv': self.placard, 'sec': r.get('sec'),
                                         'error': r.get('error')}, ensure_ascii=False) + '\n')
            if r.get('error'):
                say('[VLM] 실패: %s' % str(r['error'])[:120])
                return
            if all(c is None for c, _ in ans):
                say('[VLM] 표식을 못 읽음 (%.1f s)' % r['sec'])
                return
            self.vlm = ans
            say('[VLM] 읽은 표식 (서 · 가운데 · 동): %s  (%.1f s)' % (describe_vlm(ans), r['sec']))
            self.resolve()
        finally:
            self.vlm_busy = False

    def resolve(self):
        """표식으로 정한 도킹 목표를 VLM 판정으로 베이 번호로 바꾼다. OpenCV 가 확실히 다르게 봤으면 그대로 둔다"""
        if not self.vision or self.dock_target is None or self.vlm is None:
            return
        tc, ts = ID_VCOLOR.get(self.dock_target[0]), ID_VSHAPE.get(self.dock_target[1])
        j = vp.pick_bay(self.vlm, tc, ts)
        if j is None:
            say('[VLM] 목표 표식(%s)이 안 보임 — OpenCV 로 찾게 둠' % describe_dock((0,) + self.dock_target))
            return
        if self.placard:
            cv = [(ID_VCOLOR.get(c), ID_VSHAPE.get(s)) for c, s in zip(*self.placard)]
            clash = (cv[j][0] is not None and (cv[j][0] != tc or cv[j][1] not in (None, ts))) or \
                any(i != j and cv[i] == (tc, ts) for i in range(3))
            if clash:
                say('[VLM] OpenCV 판정(%s)과 다름 — 덮어쓰지 않고 OpenCV 판정대로 감' % describe_vlm(cv))
                return
        self.dock = (j + 1, 0, 0)
        self.republish()
        say('[전송] 도킹: %s — VLM 이 찾은 %s 베이' % (describe_dock((0,) + self.dock_target), BAY_KO[j + 1]))

    def on_state(self, m):
        self.state = (int(m.linear.x), int(m.linear.y), int(m.linear.z), m.angular.x, int(m.angular.y))

    def on_placard(self, m):
        self.placard = ([int(m.linear.x), int(m.linear.y), int(m.linear.z)],
                        [int(m.angular.x), int(m.angular.y), int(m.angular.z)])

    def on_buoy(self, c, m):
        self.buoy[c] = (m.x, m.y)

    def republish(self):
        if self.dock:
            self.pub_dock.publish(Vector3(x=float(self.dock[0]), y=float(self.dock[1]), z=float(self.dock[2])))
        if self.loiter:
            self.pub_loi.publish(Vector3(x=float(self.loiter[0]), y=float(self.loiter[1]), z=1.0))

    def status(self):
        """LLM 에게 줄 지금 상황 (사람이 읽을 수 있는 짧은 글)."""
        L = []
        if self.state is None:
            L.append('미션 상태: 아직 수신 없음 (Simulink 가 안 돌고 있음)')
        else:
            sid, seg, mode, aux, bay = self.state
            name = STATES[sid] if 0 <= sid < len(STATES) else '?'
            L.append('미션 상태: %s (%s)' % (name, STATE_KO.get(name, '')))
            if name == 'DockId' and self.dock is None:
                L.append('  → 도킹 명령을 기다리는 중')
            if name == 'ScanSpin' and self.loiter is None:
                L.append('  → 로이터링 명령을 기다리는 중')
            if bay > 0:
                L.append('  정한 도킹 베이: %s' % BAY_KO.get(bay, bay))
            past_dock = name in ('DockIn', 'DockStay', 'DockOut', 'DockExit', 'ScanGo', 'ScanSpin', 'BuoyGo',
                                 'BuoyOrbit', 'WP2Via', 'WP2Go', 'WP2Hold', 'ObsEntry', 'Obstacle', 'ObsDetour',
                                 'Goal', 'Done')
            past_loi = name in ('WP2Via', 'WP2Go', 'WP2Hold', 'ObsEntry', 'Obstacle', 'ObsDetour', 'Goal', 'Done')
            if past_dock:
                L.append('  (도킹 구간은 이미 지남 — 도킹 명령은 반영 안 됨)')
            if past_loi:
                L.append('  (로이터링 구간은 이미 지남 — 로이터링 명령은 반영 안 됨)')
        if self.placard:
            col, shp = self.placard
            L.append('카메라가 본 베이 표식 (서·가운데·동): ' + ', '.join(
                '%s %s' % (COLOR_KO.get(c, c), SHAPE_KO.get(s, s)) for c, s in zip(col, shp)))
        else:
            L.append('베이 표식: 아직 못 봄')
        if getattr(self, 'vision', False):          # eval_chat 의 가짜 상태에는 없는 속성
            L.append('VLM 이 읽은 표식 (서·가운데·동): ' + (describe_vlm(self.vlm) if self.vlm else
                                                       '아직 안 읽음 (표식 보는 자리에 가면 읽음)'))
        if getattr(self, 'dock_target', None) and self.dock and self.dock[0]:
            L.append('  도킹 목표 표식: %s → %s 베이' % (describe_dock((0,) + self.dock_target), BAY_KO[self.dock[0]]))
        L.append('찾은 부표 [북, 동] m: ' + ', '.join(
            '%s %s' % (BUOY_KO[c], '(%.1f, %.1f)' % self.buoy[c] if self.buoy[c] != (0.0, 0.0) else '아직 못 찾음')
            for c in BUOYS))
        L.append('보낸 도킹 명령: ' + (describe_dock(self.dock) if self.dock else '없음'))
        L.append('보낸 로이터링 명령: ' + (describe_loiter(self.loiter) if self.loiter else '없음'))
        return '\n'.join(L)


def describe_dock(d):
    bay, col, shp = d
    if bay:
        return '%s 베이' % BAY_KO[bay]
    return '%s %s 표식이 붙은 베이' % (COLOR_KO[col], SHAPE_KO[shp])


def describe_vlm(ans):
    return ', '.join('%s %s' % (VCOLOR_KO.get(c, '?'), VSHAPE_KO.get(s, '?')) if c else '모름' for c, s in ans)


_say_lock = threading.Lock()
_say_log = [None]


def say(s):
    """대화창과 로그에 한 줄 (VLM 스레드에서도 부름)"""
    with _say_lock:
        print(s, flush=True)
        if _say_log[0]:
            _say_log[0].write(s + '\n')
            _say_log[0].flush()


def describe_loiter(lo):
    sel, cw = lo
    if sel == 0:
        return '부표를 돌지 않음'
    return ', '.join('%s(%s)' % (BUOY_KO[c], '시계' if cw & BUOY_BIT[c] else '반시계')
                     for c in BUOYS if sel & BUOY_BIT[c])


# ---------------------------------------------------------------------- LLM 백엔드
class ClaudeCode:
    """Claude Code 비대화 모드. 대화는 --session-id / --resume 으로 이어진다."""

    def __init__(self, model=None, effort='low', system=SYSTEM):
        self.sid = str(uuid.uuid4())
        self.first = True
        self.model, self.effort, self.system = model, effort, system

    def ask(self, text):
        cmd = ['claude', '-p', '--output-format', 'json', '--json-schema', json.dumps(SCHEMA),
               '--tools', '', '--disable-slash-commands', '--effort', self.effort]
        if self.model:
            cmd += ['--model', self.model]
        if self.first:
            cmd += ['--session-id', self.sid, '--system-prompt', self.system]
        else:
            cmd += ['--resume', self.sid]
        r = subprocess.run(cmd, input=text, capture_output=True, text=True, timeout=180, cwd='/tmp')
        try:
            out = json.loads(r.stdout)
        except json.JSONDecodeError:
            raise RuntimeError('claude 응답을 읽지 못함: %s %s' % (r.stdout[-300:], r.stderr[-300:]))
        if out.get('is_error'):
            raise RuntimeError('claude 오류: %s' % out.get('result'))
        self.first = False
        so = out.get('structured_output')
        if so is None:
            so = json.loads(out.get('result', '{}'))
        return so


class RuleBased:
    """LLM 없는 비교 기준 — 낱말 사전으로만 읽는다. 확인 절차 없이 바로 적용.
    도킹: 베이 번호 · 위치 낱말(서/왼쪽 · 가운데/중앙 · 동/오른쪽) · 표식 색·모양
    로이터링: 색 낱말, 방향 낱말(시계/우현 · 반시계/좌현). 한 문장에 둘 다 있어도 됨"""

    COLS = {'빨강': 1, '빨간': 1, '초록': 2, '파랑': 3, '파란': 3, '주황': 4, '노랑': 5, '노란': 5}
    SHPS = {'삼각': 1, '원형': 2, '동그라미': 2, '네모': 3, '사각': 3}
    POS = {'서쪽': 1, '왼쪽': 1, '가운데': 2, '중앙': 2, '동쪽': 3, '오른쪽': 3}

    def ask(self, text):
        t = text.split('USER:', 1)[-1]
        o = {'reply': '', 'apply_dock': False, 'apply_loiter': False}
        if '부표' in t and ('도킹' in t or '베이' in t):          # 둘 다 있으면 "부표" 앞뒤로 나눔
            i = t.index('부표')
            td, tl = t[:i], t[i:]
        elif '부표' in t:
            td, tl = '', t
        else:
            td, tl = t, ''
        if '도킹' in td or '베이' in td:
            m = re.search(r'베이\s*([123])|([123])\s*번', td)
            o['apply_dock'] = True
            o['dock_bay'] = int(m.group(1) or m.group(2)) if m else next(
                (v for k, v in self.POS.items() if k in td), 0)
            if not o['dock_bay']:
                o['dock_color'] = next((v for k, v in self.COLS.items() if k in td), 0)
                o['dock_shape'] = next((v for k, v in self.SHPS.items() if k in td), 0)
        if tl:
            sel = [c for c, ks in (('red', ('빨강', '빨간')), ('green', ('초록',)), ('yellow', ('노랑', '노란')))
                   if any(k in tl for k in ks)]
            o['apply_loiter'] = True
            o['loiter_buoys'] = sel or list(BUOYS)
            if '반시계' in tl or '좌현' in tl:
                o['loiter_cw'] = []
            elif '시계' in tl or '우현' in tl:
                o['loiter_cw'] = list(o['loiter_buoys'])
            else:
                o['loiter_cw'] = [c for c in o['loiter_buoys'] if c != 'yellow']
        o['reply'] = '(규칙 해석) 도킹 %s / 부표 %s' % (o['apply_dock'], o['apply_loiter'])
        return o


# ---------------------------------------------------------------------- 대화
def to_command(o):
    """LLM(또는 규칙) 출력 → (도킹 명령, 로이터링 명령, 알림). 값이 틀리면 그 명령은 None."""
    dock = loiter = None
    note = []
    if o.get('apply_dock'):
        bay = int(o.get('dock_bay') or 0)
        col = int(o.get('dock_color') or 0)
        shp = int(o.get('dock_shape') or 0)
        if 1 <= bay <= 3:
            dock = (bay, 0, 0)
        elif 1 <= col <= 5:
            dock = (0, col, shp if 0 <= shp <= 3 else 0)
        else:
            note.append('[무시] 도킹 값이 올바르지 않음: %s' % o)
    if o.get('apply_loiter'):
        bs = [b for b in o.get('loiter_buoys', []) if b in BUOYS]
        sel = sum(BUOY_BIT[b] for b in set(bs))
        cw = sum(BUOY_BIT[b] for b in set(o.get('loiter_cw', [])) if b in BUOYS) & sel
        loiter = (sel, cw)
    return dock, loiter, note


def apply(node, o, log):
    dock, loiter, msgs = to_command(o)
    if dock:
        node.dock = dock
        node.dock_target = None if dock[0] else (dock[1], dock[2])
        msgs.append('[전송] 도킹: ' + describe_dock(dock))
    if loiter:
        node.loiter = loiter
        msgs.append('[전송] 로이터링: ' + describe_loiter(loiter))
    for s in msgs:
        say(s)
    if dock or loiter:
        node.republish()
    if dock and node.dock_target:
        node.resolve()          # VLM 이 이미 읽었으면 바로 베이 번호로


def spin_quiet(node):
    try:
        rclpy.spin(node)
    except Exception:  # noqa: BLE001 — 끝낼 때 (Ctrl+C · 파이프 끊김) 나는 종료 예외는 조용히
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--backend', choices=['claude', 'rule'], default='claude')
    ap.add_argument('--model', default=None, help='claude 모델 별칭 (기본: Claude Code 기본값)')
    ap.add_argument('--effort', default='low')
    ap.add_argument('--script', default=None, help='한 줄씩 입력할 파일')
    ap.add_argument('--wait-sid', default=None,
                    help='스크립트 모드: "줄번호:상태이름,..." — 그 줄은 미션이 그 상태가 될 때까지 기다렸다 보낸다')
    ap.add_argument('--log', default='mission_chat.log')
    ap.add_argument('--vision', action='store_true', help='표식 보는 자리에서 VLM 으로 표식을 읽는다')
    ap.add_argument('--vlm-model', default='haiku', help='표식 읽기 모델 (기본 haiku — 사용량이 가장 적음)')
    a = ap.parse_args()

    rclpy.init()
    vlm_log = a.log.rsplit('.', 1)[0] + '_vlm.jsonl' if a.vision else None
    node = ChatNode(a.vision, a.vlm_model, vlm_log)
    threading.Thread(target=spin_quiet, args=(node,), daemon=True).start()
    llm = ClaudeCode(a.model, a.effort, SYSTEM_VISION if a.vision else SYSTEM) if a.backend == 'claude' \
        else RuleBased()
    log = open(a.log, 'a', encoding='utf-8')
    _say_log[0] = log
    log.write('\n=== %s  backend=%s  vision=%s ===\n' % (time.strftime('%Y-%m-%d %H:%M:%S'), a.backend, a.vision))

    waits = {}
    if a.wait_sid:
        for it in a.wait_sid.split(','):
            k, v = it.split(':')
            waits[int(k)] = v
    lines = open(a.script, encoding='utf-8').read().splitlines() if a.script else None

    print('미션 대화창 — 도킹 베이와 돌 부표를 말로 정합니다. "상태" 로 지금 상황, 빈 줄/Ctrl+D 로 끝.')
    i = 0
    while True:
        if lines is not None:
            if i >= len(lines):
                break
            want = waits.get(i + 1)
            while want and (node.state is None or STATES[node.state[0]] != want):
                time.sleep(0.5)
            text = lines[i].strip()
            i += 1
            if not text:
                continue
            print('\n나> ' + text, flush=True)
        else:
            try:
                text = input('\n나> ').strip()
            except EOFError:
                break
            if not text:
                break
        log.write('나> %s\n' % text)
        if text in ('상태', 'status'):
            s = node.status()
            print(s)
            log.write(s + '\n')
            continue
        if text in ('표식', 'placard'):
            if not a.vision:
                say('[VLM] --vision 으로 켜야 함')
            elif node.read_placards_async('직접 요청'):
                while node.vlm_busy:
                    time.sleep(0.2)
            continue
        prompt = 'STATUS (지금 상황, 자동으로 붙음):\n%s\n\nUSER: %s' % (node.status(), text)
        t0 = time.time()
        try:
            o = llm.ask(prompt)
        except Exception as e:  # noqa: BLE001 — 대화창은 죽지 않고 알린다
            print('[오류] %s' % e)
            log.write('[오류] %s\n' % e)
            continue
        print('LLM> %s  (%.1f s)' % (o.get('reply', ''), time.time() - t0), flush=True)
        log.write('LLM> %s\n' % json.dumps(o, ensure_ascii=False))
        apply(node, o, log)
        log.flush()

    if lines is not None:      # 스크립트가 끝나도 명령은 계속 보낸다 (미션이 끝날 때까지)
        print('스크립트 끝 — 명령을 계속 보냅니다 (Ctrl+C 로 종료)')
        try:
            while rclpy.ok():
                time.sleep(1)
        except KeyboardInterrupt:
            pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
