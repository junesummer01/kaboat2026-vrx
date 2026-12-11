#!/usr/bin/env python3
"""eval_vision.py — 도킹 표식 판정 : OpenCV 규칙(camera_node) 과 VLM(Claude) 을 같은 사진으로 비교한다

  python3 eval_vision.py <사진폴더> [--out docs/vlm_compare] [--model haiku] [--only A0] [--modes bays,list]

  사진폴더 = tools/collect_placards.sh 가 만든 곳 (frames.jsonl + png)
  자리 하나 (배치 × 자리) 마다
    OpenCV 한 장  camera_node.CameraNode.placard 를 그대로 불러 가운데 사진 한 장으로 판정
    OpenCV 투표   같은 자리의 사진 15 장을 차례로 넣어 camera_node 와 같은 다수결 (실제 주행 방식)
    VLM bays      가운데 사진 한 장 → VLM 이 서 · 가운데 · 동 베이까지 직접 판정
    VLM list      같은 사진 → VLM 은 보이는 표식과 화면 위치만 읽고, 베이는 배 자세로 배정 (vlm_placard.py,
                  mission_chat --vision 이 실제 주행에서 쓰는 방식)
    VLM 호출은 claude -p (Pro 로그인, API 키 없음). log_<방식>.jsonl 이 이미 있으면 다시 부르지 않고 재채점만 한다
  채점
    표식 단위   화면에 들어온 표식 : 정답 / 잘못 / 모름,  화면 밖 표식 : '모름' 이 정답
    베이 선택   배치의 표식 셋을 하나씩 목표로 두고 DockId 처럼 색·모양이 둘 다 맞는 베이를 고름
                정답 베이 / 잘못된 베이 (위험) / 못 고름 (기본 베이로 넘어감)
  출력  results.csv · log_bays.jsonl · log_list.jsonl (프롬프트–출력 전부) · summary.md · frames/ (VLM 에 넣은 사진)
"""
import argparse
import collections
import csv
import json
import math
import os
import types

import cv2

import camera_node
import vlm_placard as vp
from percep_common import COLOR_ID

COLORS, SHAPES = vp.COLORS, vp.SHAPES
SHAPE_ID = {'triangle': 1, 'circle': 2, 'square': 3}
ID_COLOR = {v: k for k, v in COLOR_ID.items()}
ID_SHAPE = {v: k for k, v in SHAPE_ID.items()}
BAYS = ['west', 'center', 'east']
BAY_KO = {'west': '서', 'center': '가운데', 'east': '동'}
PL_XY = vp.PL_XY
POSE_KO = {'look': '표식 보는 자리 (16 m)', 'near': '가까움 (11 m)', 'far': '멂 (25 m)',
           'west': '서쪽으로 비켜 섬', 'east': '동쪽으로 비켜 섬', 'yaw_r': '선수 오른쪽 18°',
           'yaw_l': '선수 왼쪽 18°', 'far_w': '멂 · 서쪽 · 비스듬히 (23 m)'}

SYSTEM = (
    "You read docking placards for an autonomous boat. The image is the boat's forward camera. "
    "Ahead is a dock with three bays side by side: west, center and east (west is on the left when the "
    "boat faces the dock). Each bay has a white board with one colored shape on it. "
    "Colors: red, green, blue, orange, yellow. Shapes: triangle, circle, square. "
    "Other objects (buoys, dock walls) are not placards. "
    "The boat may be off to one side or turned, so the leftmost board you see is not always the west bay: "
    "use the dock structure. If a bay's board is outside the image or you cannot tell, answer unknown "
    "for that bay. Never guess.")
PROMPT = "Read the three bay placards in this image."
_ITEM = {'type': 'object', 'additionalProperties': False, 'required': ['color', 'shape'],
         'properties': {'color': {'type': 'string', 'enum': COLORS + ['unknown']},
                        'shape': {'type': 'string', 'enum': SHAPES + ['unknown']}}}
SCHEMA = {'type': 'object', 'additionalProperties': False, 'required': BAYS,
          'properties': {b: _ITEM for b in BAYS}}

#  'list' 방식 — VLM 은 보이는 표식과 화면 가로 위치만 읽고, 베이 배정은 배 자세로 계산 (vlm_placard.py, 실제 주행과 같은 것)
MODES = {'bays': (SYSTEM, PROMPT, SCHEMA), 'list': (vp.SYSTEM, vp.PROMPT, vp.SCHEMA)}


def parse(mode, out, meta):
    if out is None:
        return [(None, None)] * 3
    if mode == 'list':
        return vp.assign(out, meta['cam_pose'] or meta['cmd_pose'], meta['fx'], meta['cx'], meta['width'])
    ans = []
    for b in BAYS:
        c, sh = out.get(b, {}).get('color'), out.get(b, {}).get('shape')
        ans.append((None, None) if c in (None, 'unknown') or sh in (None, 'unknown') else (c, sh))
    return ans


# ---------------------------------------------------------------- OpenCV (camera_node 그대로)
def cv_state(meta, window):
    s = types.SimpleNamespace(
        pl_band=[0.18, 0.47], pl_area=[25, 3000], pl_split=16.0, pl_xy=PL_XY,
        pl_gate_deg=7.0, pl_max_range=22.0, pl_window=window, pl_min_votes=10,
        fx=meta['fx'], cx=meta['cx'], pose=None,
        votes=[collections.deque(maxlen=window) for _ in range(3)],
        pub_pl=types.SimpleNamespace(publish=lambda m: None))
    return s


def cv_judge(s, meta, img):
    p = meta['cam_pose']
    s.pose = (p[0], p[1], math.radians(p[2])) if p else None
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    h, w = img.shape[:2]
    _, _, (col, shp) = camera_node.CameraNode.placard(s, hsv, h, w)
    return [(ID_COLOR.get(int(c)), ID_SHAPE.get(int(sh))) if c > 0 else (None, None) for c, sh in zip(col, shp)]


def cv_single(meta, img):
    s = cv_state(meta, 1)
    s.pl_min_votes = 1                        # 한 장이므로 투표 없이 그 장의 판정을 그대로
    return cv_judge(s, meta, img)


# ---------------------------------------------------------------- VLM
def vlm_call(path, mode, model, effort):
    system, prompt, schema = MODES[mode]
    return vp.call(open(path, 'rb').read(), system, prompt, schema, model, effort)


# ---------------------------------------------------------------- 채점
def visibility(meta):
    """표식마다 'in' (화면 안) / 'out' (화면 밖). 판이 반 넘게 들어오면 'in'"""
    x, y, yaw = meta['cam_pose'] or meta['cmd_pose']
    hfov = 2 * math.degrees(math.atan(meta['width'] / 2.0 / meta['fx']))
    out = []
    for px, py in PL_XY:
        rel = math.degrees(math.atan2(py - y, px - x)) - yaw
        rel = (rel + 180) % 360 - 180
        out.append('in' if abs(rel) < hfov / 2.0 else 'out')
    return out


def score_placards(ans, truth, vis):
    r = collections.Counter()
    for (c, s), (tc, ts), v in zip(ans, truth, vis):
        if v == 'out':                       # 판 가운데가 화면 밖. 끝에 걸린 것을 맞게 읽은 것은 문제 삼지 않는다
            r['out_ok' if c is None or (c, s) == (tc, ts) else 'out_wrong'] += 1
        elif c is None or (c == tc and s is None):
            r['miss'] += 1                   # 답 없음, 또는 색은 맞고 모양을 모름
        elif (c, s) == (tc, ts):
            r['ok'] += 1
        else:
            r['wrong'] += 1
            r['wrong_color' if c != tc else 'wrong_shape'] += 1
    return r


def score_bays(ans, truth):
    r = collections.Counter()
    for k, (tc, ts) in enumerate(truth):
        j = vp.pick_bay(ans, tc, ts)
        r['bay_none' if j is None else ('bay_ok' if j == k else 'bay_wrong')] += 1
    return r


def fmt(ans):
    return ' / '.join('%s %s' % (c, s or '?') if c else '?' for c, s in ans)


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('frames')
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                  '..', '..', 'docs', 'vlm_compare'))
    ap.add_argument('--model', default='haiku')
    ap.add_argument('--effort', default='low')
    ap.add_argument('--only', default='')
    ap.add_argument('--modes', default='bays,list', help='VLM 방식. 빈 문자열 = OpenCV 만 (Claude 호출 없음)')
    ap.add_argument('--fresh', action='store_true', help='저장된 출력이 있어도 Claude 를 다시 부름')
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    os.makedirs(os.path.join(out, 'frames'), exist_ok=True)
    modes = [m for m in a.modes.split(',') if m]
    #  방식마다 log_<방식>.jsonl 이 있으면 그 출력으로 다시 채점만 한다 (Pro 사용량 아끼기)
    saved, logs = {}, {}
    for mode in modes:
        f = os.path.join(out, 'log_%s.jsonl' % mode)
        if os.path.exists(f) and not a.fresh:
            saved[mode] = {json.loads(l)['image']: json.loads(l) for l in open(f, encoding='utf-8')}
        else:
            logs[mode] = open(f, 'w', encoding='utf-8')
    print('다시 씀 :', list(saved) or '-', '  새로 부름 :', list(logs) or '-')

    groups = collections.OrderedDict()
    for line in open(os.path.join(a.frames, 'frames.jsonl'), encoding='utf-8'):
        m = json.loads(line)
        if a.only and m['tag'] not in a.only.split(','):
            continue
        groups.setdefault((m['tag'], m['pose_id']), []).append(m)

    rows = []
    for (tag, pid), ms in groups.items():
        ms.sort(key=lambda m: m['frame'])
        mid = ms[len(ms) // 2]
        truth = [tuple(t) for t in mid['truth']]
        vis = visibility(mid)
        img = cv2.imread(os.path.join(a.frames, mid['file']))
        cv2.imwrite(os.path.join(out, 'frames', mid['file']), img)

        res = {'cv1': cv_single(mid, img)}
        s = cv_state(mid, 40)
        for m in ms:
            res['cvv'] = cv_judge(s, m, cv2.imread(os.path.join(a.frames, m['file'])))
        secs = {}
        key = 'frames/' + mid['file']
        for mode in modes:
            if mode in saved:
                o = saved[mode][key]
            else:
                o = vlm_call(os.path.join(a.frames, mid['file']), mode, a.model, a.effort)
                system, prompt, _ = MODES[mode]
                o = dict({'image': key, 'layout': tag, 'pose': mid['pose_name'], 'mode': mode, 'model': a.model,
                          'cam_pose': mid['cam_pose'], 'system': system, 'prompt': prompt}, **o)
                logs[mode].write(json.dumps(o, ensure_ascii=False) + '\n')
                logs[mode].flush()
            res['vlm_' + mode] = parse(mode, o['parsed'], mid)
            secs['vlm_' + mode] = o['sec']
        for meth, ans in res.items():
            rp, rb = score_placards(ans, truth, vis), score_bays(ans, truth)
            row = {'layout': tag, 'pose': mid['pose_name'], 'method': meth, 'answer': fmt(ans),
                   'truth': fmt(truth), 'visible': ''.join('o' if v == 'in' else '-' for v in vis),
                   'sec': secs.get(meth, '')}
            for k in ('ok', 'wrong', 'miss', 'out_ok', 'out_wrong', 'wrong_color', 'wrong_shape',
                      'bay_ok', 'bay_wrong', 'bay_none'):
                row[k] = rp[k] + rb[k]
            rows.append(row)
        line = '  '.join('%s[%s]' % (k, fmt(v)) for k, v in res.items())
        print('%s %-6s %s  정답[%s] %s' % (tag, mid['pose_name'], vis, fmt(truth), line), flush=True)
    for f in logs.values():
        f.close()

    keys = list(rows[0].keys())
    with open(os.path.join(out, 'results.csv'), 'w', newline='', encoding='utf-8-sig') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    write_summary(out, rows, a)
    print('저장 :', out)


def write_summary(out, rows, a):
    names = {'cv1': 'OpenCV 한 장', 'cvv': 'OpenCV 투표 (15 장)',
             'vlm_bays': 'VLM 베이까지 판정 (한 장)', 'vlm_list': 'VLM 읽기 + 자세로 배정 (한 장)'}
    meths = [m for m in names if any(r['method'] == m for r in rows)]

    def tot(sel):
        t = collections.Counter()
        for r in sel:
            for k in ('ok', 'wrong', 'miss', 'out_ok', 'out_wrong', 'bay_ok', 'bay_wrong', 'bay_none',
                      'wrong_color', 'wrong_shape'):
                t[k] += r[k]
        return t

    def pct(n, d):
        return '%.0f %%' % (100.0 * n / d) if d else '-'

    L = ['# 도킹 표식 판정 — OpenCV 규칙 vs VLM', '',
         '- 사진 %d 자리 (표식 배치 %d 가지 × 배 자리 %d 곳), 자리마다 같은 사진으로 비교' % (
             len({(r['layout'], r['pose']) for r in rows}), len({r['layout'] for r in rows}),
             len({r['pose'] for r in rows})),
         '- OpenCV 는 `camera_node.py` 의 판정 함수를 그대로 씀 (배 자세를 앎). VLM 은 사진만 봄',
         '- 표식 정확도 = 화면 안 표식 중 색·모양이 둘 다 맞은 비율. 잘못 = 틀린 답을 냄. 모름 = 답하지 않음',
         '- 베이 선택 = 배치의 표식 셋을 하나씩 목표로 줬을 때 그 베이를 고른 비율. 잘못 고른 베이는 A4 점수를 잃음',
         '', '## 전체', '',
         '| 방식 | 표식 정답 | 표식 잘못 | 표식 모름 | 화면 밖을 지어냄 | 베이 정답 | 베이 잘못 (위험) | 못 고름 | 사진당 시간 |',
         '|---|---|---|---|---|---|---|---|---|']
    for m in meths:
        sel = [r for r in rows if r['method'] == m]
        t = tot(sel)
        n_in = t['ok'] + t['wrong'] + t['miss']
        n_b = t['bay_ok'] + t['bay_wrong'] + t['bay_none']
        secs = [float(r['sec']) for r in sel if r['sec'] not in ('', None)]
        L.append('| %s | %d/%d (%s) | %d | %d | %d | %d/%d (%s) | %d | %d | %s |' % (
            names[m], t['ok'], n_in, pct(t['ok'], n_in), t['wrong'], t['miss'], t['out_wrong'],
            t['bay_ok'], n_b, pct(t['bay_ok'], n_b), t['bay_wrong'], t['bay_none'],
            '%.1f s' % (sum(secs) / len(secs)) if secs else '즉시'))
    L += ['', '## 배 자리별 표식 정확도', '', '| 자리 | ' + ' | '.join(names[m] for m in meths) + ' |',
          '|---|' + '---|' * len(meths)]
    for pose in POSE_KO:
        if not any(r['pose'] == pose for r in rows):
            continue
        cells = []
        for m in meths:
            t = tot([r for r in rows if r['method'] == m and r['pose'] == pose])
            n_in = t['ok'] + t['wrong'] + t['miss']
            cells.append('%d/%d (잘못 %d)' % (t['ok'], n_in, t['wrong']))
        L.append('| %s | %s |' % (POSE_KO[pose], ' | '.join(cells)))
    L += ['', '## 배치별 베이 선택', '', '| 배치 (서 / 가운데 / 동) | ' + ' | '.join(names[m] for m in meths) + ' |',
          '|---|' + '---|' * len(meths)]
    for lay in sorted({r['layout'] for r in rows}):
        sel = [r for r in rows if r['layout'] == lay]
        cells = []
        for m in meths:
            t = tot([r for r in sel if r['method'] == m])
            cells.append('%d/%d (잘못 %d)' % (t['bay_ok'], t['bay_ok'] + t['bay_wrong'] + t['bay_none'], t['bay_wrong']))
        L.append('| %s %s | %s |' % (lay, sel[0]['truth'], ' | '.join(cells)))
    L += ['', '## 틀린 사례', '']
    for r in rows:
        if r['wrong'] or r['out_wrong'] or r['bay_wrong']:
            L.append('- %s · %s · %s : 답 `%s` / 정답 `%s` (화면 안 %s)' % (
                r['layout'], POSE_KO.get(r['pose'], r['pose']), names[r['method']], r['answer'], r['truth'],
                r['visible']))
    open(os.path.join(out, 'summary.md'), 'w', encoding='utf-8').write('\n'.join(L) + '\n')


if __name__ == '__main__':
    main()
