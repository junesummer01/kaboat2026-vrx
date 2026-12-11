#!/usr/bin/env python3
"""vlm_placard.py — VLM(Claude) 으로 도킹 표식을 읽는다. eval_vision.py 와 mission_chat.py 가 같이 쓴다.

  VLM 은 "무엇이 화면 어디에 있는가" 만 읽는다 — 보이는 표식마다 색 · 모양 · 화면 가로 위치 x (0~1).
  어느 베이인지는 배 자세로 계산한다 (camera_node.placard 와 같은 규칙: 예상 방위에 가장 가까운 베이).
  호출은 Claude Code 비대화 모드 `claude -p` (Pro 구독 로그인, API 키 없음). 기본 모델 haiku — 사용량이 가장 적다.
"""
import base64
import json
import math
import subprocess
import time

COLORS = ['red', 'green', 'blue', 'orange', 'yellow']
SHAPES = ['triangle', 'circle', 'square']
COLOR_ID = {'red': 1, 'green': 2, 'blue': 3, 'orange': 4, 'yellow': 5}
SHAPE_ID = {'triangle': 1, 'circle': 2, 'square': 3}
PL_XY = [(-8.6, 29.6), (0.0, 29.6), (8.6, 29.6)]     # 표식 자리 (월드 ENU x 동, y 북) — camera_node 와 같음
GATE_DEG = 10.0      # 예상 방위와 이보다 어긋나면 버린다 (VLM 의 위치가 OpenCV 보다 거칠어 7 → 10)

SYSTEM = (
    "You read docking placards for an autonomous boat. The image is the boat's forward camera. "
    "Placards are white boards on the dock, each with one colored shape. "
    "Colors: red, green, blue, orange, yellow. Shapes: triangle, circle, square. "
    "Buoys and dock walls are not placards. List every placard you can see from left to right. "
    "For each give its color, its shape and x = the horizontal position of the shape's center as a fraction "
    "of the image width (0 = left edge, 0.5 = middle, 1 = right edge). "
    "Include a board cut off at the image edge only if you can clearly read both its color and shape. "
    "Never guess.")
PROMPT = "List the placards in this image."
SCHEMA = {'type': 'object', 'additionalProperties': False, 'required': ['placards'],
          'properties': {'placards': {'type': 'array', 'items': {
              'type': 'object', 'additionalProperties': False, 'required': ['color', 'shape', 'x'],
              'properties': {'color': {'type': 'string', 'enum': COLORS},
                             'shape': {'type': 'string', 'enum': SHAPES},
                             'x': {'type': 'number'}}}}}}


def call(png_bytes, system=SYSTEM, prompt=PROMPT, schema=SCHEMA, model='haiku', effort='low', timeout=120):
    """사진 한 장 → dict(sec, output, parsed, error, tokens_in, tokens_out). 세션을 남기지 않는 한 번짜리 호출"""
    msg = {'type': 'user', 'message': {'role': 'user', 'content': [
        {'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/png',
                                     'data': base64.b64encode(png_bytes).decode()}},
        {'type': 'text', 'text': prompt}]}}
    cmd = ['claude', '-p', '--input-format', 'stream-json', '--output-format', 'stream-json', '--verbose',
           '--tools', '', '--disable-slash-commands', '--no-session-persistence', '--effort', effort,
           '--model', model, '--system-prompt', system, '--json-schema', json.dumps(schema)]
    t0 = time.time()
    try:
        p = subprocess.run(cmd, input=json.dumps(msg) + '\n', capture_output=True, text=True, cwd='/tmp',
                           timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as e:
        return {'sec': round(time.time() - t0, 2), 'output': None, 'parsed': None, 'error': str(e)}
    dt = round(time.time() - t0, 2)
    res = None
    for line in p.stdout.splitlines():
        try:
            o = json.loads(line)
        except ValueError:
            continue
        if o.get('type') == 'result':
            res = o
    if res is None or res.get('is_error'):
        err = (res or {}).get('result') or (p.stderr or p.stdout)[-400:]
        return {'sec': dt, 'output': None, 'parsed': None, 'error': err}
    out = res.get('structured_output')
    if out is None:
        try:
            out = json.loads(res.get('result', ''))
        except ValueError:
            out = None
    u = res.get('usage') or {}
    return {'sec': dt, 'output': res.get('result'), 'parsed': out, 'error': None,
            'tokens_in': u.get('input_tokens', 0) + u.get('cache_creation_input_tokens', 0)
            + u.get('cache_read_input_tokens', 0), 'tokens_out': u.get('output_tokens', 0)}


def expected_bearings(cam_pose):
    """카메라 자세 (x 동, y 북, yaw [deg] ENU) 에서 본 세 표식의 화면 방위 [deg, 우현 +]"""
    x, y, yaw = cam_pose
    out = []
    for px, py in PL_XY:
        rel = math.degrees(math.atan2(py - y, px - x)) - yaw
        out.append(-((rel + 180) % 360 - 180))
    return out


def assign(parsed, cam_pose, fx, cx, width):
    """VLM 이 읽은 [색, 모양, x] → 서 · 가운데 · 동 [(color, shape) 또는 (None, None)]"""
    ans = [(None, None)] * 3
    if not parsed:
        return ans
    exp = expected_bearings(cam_pose)
    best = [1e9] * 3
    for p in parsed.get('placards', []):
        try:
            u = float(p['x']) * width
        except (KeyError, TypeError, ValueError):
            continue
        brg = math.degrees(math.atan2(u - cx, fx))
        d = [abs(brg - e) for e in exp]
        k = min(range(3), key=lambda i: d[i])
        if d[k] <= GATE_DEG and d[k] < best[k]:
            ans[k], best[k] = (p.get('color'), p.get('shape')), d[k]
    return ans


def pick_bay(ans, tc, ts):
    """build_tp_auto.m 의 pick_bay(pl, tc, ts, 1) 과 같다. ans 는 이름 (color, shape). 0..2 또는 None"""
    for j, (c, s) in enumerate(ans):
        if c == tc and s == ts:
            return j
    same = [j for j, (c, s) in enumerate(ans) if c == tc]
    if len(same) == 1 and ans[same[0]][1] is None:
        return same[0]
    return None
