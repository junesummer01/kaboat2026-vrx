#!/usr/bin/env python3
"""eval_voice.py — 음성 명령 비교 : 키보드(음성 없음) vs Whisper base · small, 안전 문턱 있음 · 없음

  python3 eval_voice.py [시험음성폴더] [--out docs/voice_compare]       기본 ~/capstone_ws/voice_data/set
  시험 음성 = tools/make_voice_set.py 가 만든 것 (set.jsonl + wav)
  인식은 stt_worker.py (로컬 Whisper). 결과를 out/stt_<모델>.jsonl 에 남기고, 있으면 다시 인식하지 않는다.
  Claude · 네트워크 · 토큰을 쓰지 않는다.

  채점 (정답은 docs/voice_compare/cases.json, 사람이 적음)
    명령인 음성   정답 / 놓침 ("다시 말해 주세요" — 안전) / 오인식 (다른 명령을 받아들임 — 위험)
    명령 아닌 것  무시 (정답) / 잘못 받아들임 (위험)
    위험 가운데 '바로 실행' = 정지로 받아들인 것 (확인 없이 실행). 나머지는 "네" 확인을 거쳐야 실행됨
"""
import argparse
import collections
import json
import os
import subprocess
import sys

import voice_grammar as vg

HERE = os.path.dirname(os.path.abspath(__file__))
VENV_PY = os.path.expanduser('~/capstone_ws/voice_venv/bin/python')
#  (키, 이름, Whisper 모델, 안전 규칙 판 — 0 없음 · 1 확신도 문턱 · 2 문턱 + 반복 · 길이)
METHODS = [('text', '키보드 (음성 없음), 규칙 v2', None, 2),
           ('base', 'Whisper base, 규칙 v2', 'base', 2),
           ('small_nogate', 'Whisper small, 안전 규칙 없음', 'small', 0),
           ('small_v1', 'Whisper small, 규칙 v1 (확신도 문턱)', 'small', 1),
           ('small', 'Whisper small, 규칙 v2 (주행 방식)', 'small', 2),
           ('small_nohint', 'Whisper small 명령어 힌트 없음, 규칙 v2', 'small_nohint', 2)]


def transcribe_all(rows, folder, model, out):
    f = os.path.join(out, 'stt_%s.jsonl' % model)
    done = {}
    if os.path.exists(f):
        for line in open(f, encoding='utf-8'):
            o = json.loads(line)
            done[o['file']] = o
    todo = [r for r in rows if r['file'] not in done]
    if todo:
        args = [VENV_PY, os.path.join(HERE, 'stt_worker.py'), '--model', model.replace('_nohint', '')]
        if model.endswith('_nohint'):
            args.append('--no-hint')
        p = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        info = json.loads(p.stdout.readline())
        print('Whisper %s 준비 (%s) — %d 개 인식' % (model, info['device'], len(todo)), flush=True)
        with open(f, 'a', encoding='utf-8') as lf:
            for i, r in enumerate(todo):
                p.stdin.write(json.dumps({'wav': os.path.join(folder, r['file'])}) + '\n')
                p.stdin.flush()
                o = json.loads(p.stdout.readline())
                o['file'] = r['file']
                o['said'] = r['text']
                done[r['file']] = o
                lf.write(json.dumps(o, ensure_ascii=False) + '\n')
                if i % 50 == 0:
                    print('  %d/%d  "%s" → "%s"' % (i, len(todo), r['text'][:20], o['text'][:30]), flush=True)
        p.stdin.close()
        p.wait()
    return done


def judge(r, stt, version):
    raw = vg.parse(stt['text'])
    cmd, why = vg.gate(stt, raw, version) if version else (raw, 'ok' if raw else '문법에 없는 말')
    exp = r['expect']
    if exp is None:
        res = 'ignore_ok' if cmd is None else 'false_accept'
    elif cmd is None:
        res = 'miss'
    elif vg.same(cmd, exp):
        res = 'ok'
    else:
        res = 'wrong'
    immediate = res in ('false_accept', 'wrong') and cmd is not None and cmd['intent'] == 'stop'
    return res, cmd, why, immediate


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder', nargs='?', default=os.path.expanduser('~/capstone_ws/voice_data/set'))
    ap.add_argument('--out', default=os.path.join(HERE, '..', '..', 'docs', 'voice_compare'))
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    rows = [json.loads(l) for l in open(os.path.join(a.folder, 'set.jsonl'), encoding='utf-8')]
    stts = {}
    for _, _, model, _ in METHODS:
        if model and model not in stts:
            stts[model] = transcribe_all(rows, a.folder, model, out)

    res = []
    for key, _, model, version in METHODS:
        for r in rows:
            if model is None:
                stt = {'text': r['text'], 'logprob': 0.0, 'nospeech': 0.0, 'sec': 0.0}
                if r['source'] == 'tts' and r['noise'] != 'clean':
                    continue                          # 키보드는 잡음과 무관 — 한 번만 센다
                if r['source'] == 'tts' and r['voice'] != 'heami':
                    continue
            else:
                stt = stts[model][r['file']]
            v, cmd, why, imm = judge(r, stt, version)
            res.append({'method': key, 'file': r['file'], 'id': r['id'], 'group': r['group'], 'voice': r['voice'],
                        'noise': r['noise'], 'source': r['source'], 'said': r['text'], 'heard': stt['text'],
                        'logprob': stt.get('logprob'), 'nospeech': stt.get('nospeech'), 'sec': stt.get('sec'),
                        'expect': r['expect'], 'got': cmd, 'gate': why, 'result': v, 'immediate': imm})
    with open(os.path.join(out, 'results.jsonl'), 'w', encoding='utf-8') as f:
        for x in res:
            f.write(json.dumps(x, ensure_ascii=False) + '\n')
    summary(out, res)
    print('저장 :', out)


def summary(out, res):
    names = {k: n for k, n, _, _ in METHODS}

    def cnt(sel):
        c = collections.Counter(x['result'] for x in sel)
        c['imm'] = sum(1 for x in sel if x['immediate'])
        return c

    def pct(n, d):
        return '%.0f %%' % (100.0 * n / d) if d else '-'

    L = ['# 음성 명령 — 키보드 vs Whisper (로컬), 안전 문턱 있음 · 없음', '',
         '- 시험 음성: 문장 %d 개 × 목소리 5 (Windows Heami 2 빠르기 + edge-tts 3) × 잡음 3 (없음 · SNR 10 dB · 3 dB), '
         '잡음만 6 개, 공개 실제 음성 FLEURS 한국어 30 개 (명령 아님)' % len({x['id'] for x in res if x['source'] == 'tts'}),
         '- 키보드 = 정확한 글자를 같은 문법에 넣은 것 (음성 인식 오류 없음, 문장마다 한 번)',
         '- 규칙 v1 = 확신도 문턱: 평균 로그확률 %.1f (정지 %.1f) · 말 없음 확률 %.1f — 첫 시험 전에 정한 값'
         % (vg.LOGPROB_MIN, vg.LOGPROB_MIN_STOP, vg.NOSPEECH_MAX),
         '- 규칙 v2 = v1 + 같은 구절 반복(Whisper 환청)은 버림 + %d 자보다 긴 말은 명령으로 보지 않음 — 첫 시험(이 표)을 본 뒤 더함. '
         '처음 보는 문장으로 따로 검증한 결과는 heldout/summary.md' % vg.MAX_LEN,
         '- 위험 = 명령을 잘못 받아들임. 그중 *바로 실행* 은 정지로 받아들인 것 (나머지는 "네" 확인을 거쳐야 실행)', '',
         '## 전체', '',
         '| 방식 | 명령 정답 | 놓침 (다시 말해 주세요) | **오인식 (위험)** | 명령 아닌 말 무시 | **잘못 받아들임 (위험)** | 그중 바로 실행 | 인식 시간 (평균) |',
         '|---|---|---|---|---|---|---|---|']
    for k in names:
        sel = [x for x in res if x['method'] == k]
        cm = [x for x in sel if x['expect'] is not None]
        ng = [x for x in sel if x['expect'] is None]
        c, d = cnt(cm), cnt(ng)
        secs = [x['sec'] for x in sel if x['sec']]
        L.append('| %s | %d/%d (%s) | %d | **%d** | %d/%d (%s) | **%d** | %d | %s |' % (
            names[k], c['ok'], len(cm), pct(c['ok'], len(cm)), c['miss'], c['wrong'],
            d['ignore_ok'], len(ng), pct(d['ignore_ok'], len(ng)), d['false_accept'], c['imm'] + d['imm'],
            '%.2f s' % (sum(secs) / len(secs)) if secs else '-'))
    L += ['', '## 잡음별 명령 정답 (Whisper small, 규칙 v2)', '', '| 잡음 | 정답 | 놓침 | 오인식 |', '|---|---|---|---|']
    for nz, ko in (('clean', '없음'), ('snr10', 'SNR 10 dB'), ('snr3', 'SNR 3 dB')):
        sel = [x for x in res if x['method'] == 'small' and x['noise'] == nz and x['expect'] is not None]
        c = cnt(sel)
        L.append('| %s | %d/%d (%s) | %d | %d |' % (ko, c['ok'], len(sel), pct(c['ok'], len(sel)), c['miss'], c['wrong']))
    L += ['', '## 목소리별 명령 정답 (Whisper small, 규칙 v2)', '', '| 목소리 | 정답 | 놓침 | 오인식 |', '|---|---|---|---|']
    for v in ('heami', 'heami_fast', 'sunhi', 'injoon', 'hyunsu'):
        sel = [x for x in res if x['method'] == 'small' and x['voice'] == v and x['expect'] is not None]
        c = cnt(sel)
        L.append('| %s | %d/%d (%s) | %d | %d |' % (v, c['ok'], len(sel), pct(c['ok'], len(sel)), c['miss'], c['wrong']))
    L += ['', '## 문장 종류별 (Whisper small 규칙 v2 / 키보드)', '', '| 종류 | Whisper small | 키보드 |', '|---|---|---|']
    for gname in ('출발·정지·재개', '확인·취소', '목표 변경', '명령 아님', '잡음만', '실제 사람 말 (명령 아님)'):
        cells = []
        for k in ('small', 'text'):
            sel = [x for x in res if x['method'] == k and x['group'] == gname]
            good = sum(1 for x in sel if x['result'] in ('ok', 'ignore_ok'))
            cells.append('%d/%d' % (good, len(sel)) if sel else '-')
        L.append('| %s | %s |' % (gname, ' | '.join(cells)))
    for k in ('small_v1', 'small'):
        L += ['', '## 위험 사례 (%s)' % names[k], '']
        for x in res:
            if x['method'] == k and x['result'] in ('wrong', 'false_accept'):
                L.append('- `%s` (%s · %s): 말 "%s" → 들음 "%s" → %s%s' % (
                    x['file'], x['voice'], x['noise'], x['said'][:30], x['heard'][:40], vg.describe(x['got']),
                    ' — **바로 실행**' if x['immediate'] else ' — 확인 필요'))
    open(os.path.join(out, 'summary.md'), 'w', encoding='utf-8').write('\n'.join(L) + '\n')


if __name__ == '__main__':
    sys.exit(main())
