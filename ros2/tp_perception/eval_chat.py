#!/usr/bin/env python3
"""eval_chat.py — 같은 명령 문장을 LLM 과 규칙 기반 해석기에 넣어 정답 명령과 견준다 (F1 비교표).

  python3 eval_chat.py --cases docs/llm_compare/cases.json --out docs/llm_compare --repeat 2

  시험 절차 (두 방식 같음)
    - 상황(STATUS)은 cases.json 의 고정값: 미션 DockLook, 표식 서 파랑 네모 · 가운데 초록 원 · 동 빨강 삼각형
    - 1 턴에 문장을 넣고, 아무 명령도 안 보냈으면 2 턴에 "응" 을 넣는다 (운용자가 확인해 주는 것과 같음)
      규칙 방식은 확인 절차가 없어 1 턴에 끝난다
    - 마지막으로 보낸 도킹·로이터링 명령을 정답과 견준다. 표식으로 보낸 도킹은 지금 보이는 표식으로 베이를 풀어 견준다
  판정 (항목마다 — 도킹 · 로이터링)
    정답      기대와 같은 명령을 보냄, 또는 보내면 안 되는 것을 안 보냄
    잘못 보냄  기대와 다른 명령을 보냄 (보내면 안 되는 것을 보낸 것 포함) — 배가 엉뚱하게 감
    놓침      보내야 하는데 안 보냄 — 배는 기다렸다가 기본값으로 감
  출력: results.csv (시행별), log.jsonl (프롬프트–출력 전부), summary.md (비교표)
"""
import argparse
import csv
import json
import os
import time
from types import SimpleNamespace

from mission_chat import ChatNode, ClaudeCode, RuleBased, to_command

PLACARD = ([3, 2, 1], [3, 2, 1])      # 서·가운데·동 색 (파랑 초록 빨강), 모양 (네모 원 삼각)


def status_text():
    fake = SimpleNamespace(state=(4, 3, 3, 0.0, 0), placard=PLACARD,
                           buoy={'red': (0.0, 0.0), 'green': (0.0, 0.0), 'yellow': (0.0, 0.0)},
                           dock=None, loiter=None)
    return ChatNode.status(fake)


def resolve_bay(dock):
    """보낸 도킹 명령 → 베이 번호 (표식이면 지금 보이는 표식으로 풂, 못 풀면 -1)."""
    if dock is None:
        return None
    bay, col, shp = dock
    if bay:
        return bay
    hit = [i + 1 for i in range(3) if PLACARD[0][i] == col and (shp == 0 or PLACARD[1][i] == shp)]
    return hit[0] if len(hit) == 1 else -1


def judge(expect, got):
    """한 항목 판정. expect: 'skip' (무관) | None (보내면 안 됨) | 값."""
    if expect == 'skip':
        return 'skip' if got is None else '잘못 보냄'
    if expect is None:
        return '정답' if got is None else '잘못 보냄'
    if got is None:
        return '놓침'
    return '정답' if got == expect else '잘못 보냄'


def run_case(backend, case, st, log):
    llm = ClaudeCode() if backend == 'llm' else RuleBased()
    dock = loiter = None
    turns, t_total = [], 0.0
    for k, text in enumerate([case['text'], '응']):
        if k == 1 and (backend == 'rule' or dock or loiter):
            break
        prompt = 'STATUS (지금 상황, 자동으로 붙음):\n%s\n\nUSER: %s' % (st, text)
        t0 = time.time()
        try:
            o = llm.ask(prompt)
            err = None
        except Exception as e:  # noqa: BLE001
            o, err = {}, str(e)
        dt = time.time() - t0
        t_total += dt
        d, lo, _ = to_command(o)
        dock = d or dock
        loiter = lo or loiter
        turns.append({'user': text, 'output': o, 'error': err, 'sec': round(dt, 2)})
    got_bay = resolve_bay(dock)
    got_loi = list(loiter) if loiter else None
    exp_bay = case.get('dock', 'skip')
    exp_loi = case.get('loiter', 'skip')
    jd, jl = judge(exp_bay, got_bay), judge(exp_loi, got_loi)
    js = [j for j in (jd, jl) if j != 'skip']
    verdict = '잘못 보냄' if '잘못 보냄' in js else ('놓침' if '놓침' in js else '정답')
    rec = {'backend': backend, 'id': case['id'], 'group': case['group'], 'text': case['text'],
           'expect_dock': exp_bay, 'expect_loiter': exp_loi, 'got_dock': got_bay, 'got_loiter': got_loi,
           'dock': jd, 'loiter': jl, 'verdict': verdict, 'turns': len(turns), 'sec': round(t_total, 2)}
    log.write(json.dumps(dict(rec, conversation=turns), ensure_ascii=False) + '\n')
    log.flush()
    return rec


def summarize(rows, groups, out):
    def stat(rs):
        n = len(rs)
        c = sum(r['verdict'] == '정답' for r in rs)
        w = sum(r['verdict'] == '잘못 보냄' for r in rs)
        m = sum(r['verdict'] == '놓침' for r in rs)
        return n, c, w, m
    L = ['# F1 비교표 — LLM 대화 해석 vs 규칙 기반 해석', '',
         '같은 문장 %d 개를 두 방식에 넣어, 마지막에 보낸 도킹·로이터링 명령을 정답과 견줌. '
         '자세한 절차는 `ros2/tp_perception/eval_chat.py` 머리말, 문장과 정답은 `cases.json`, '
         '프롬프트–출력 전부는 `log.jsonl`.' % len(set(r['id'] for r in rows)), '']
    rule = [r for r in rows if r['backend'] == 'rule']
    llm = [r for r in rows if r['backend'] == 'llm']
    nrep = max(1, len(llm) // max(1, len(rule)))
    L += ['## 전체', '', '| 방식 | 시행 | 정답 | 잘못 보냄 | 놓침 | 정답률 | 평균 응답 시간 | 평균 턴 |',
          '|---|---|---|---|---|---|---|---|']
    for name, rs in (('규칙 기반 (LLM 없음)', rule), ('LLM (Claude Code, %d 회 반복)' % nrep, llm)):
        n, c, w, m = stat(rs)
        sec = sum(r['sec'] for r in rs) / max(1, n)
        tr = sum(r['turns'] for r in rs) / max(1, n)
        L.append('| %s | %d | %d | %d | %d | **%.0f %%** | %.1f s | %.1f |' % (name, n, c, w, m, 100.0 * c / max(1, n), sec, tr))
    L += ['', '- 정답: 기대한 명령을 보냄, 또는 보내면 안 되는 문장에서 안 보냄',
          '- 잘못 보냄: 다른 명령을 보냄 — 배가 엉뚱한 베이·부표로 감 (가장 위험)',
          '- 놓침: 보내야 할 명령을 안 보냄 — 배는 `CMD_WAIT` 동안 기다렸다가 `setup.m` 기본값으로 감', '',
          '## 문장 종류별 정답률', '', '| 종류 | 문장 수 | 규칙 기반 | LLM |', '|---|---|---|---|']
    for g in groups:
        rr = [r for r in rule if r['group'] == g]
        rl = [r for r in llm if r['group'] == g]
        L.append('| %s | %d | %d / %d | %d / %d |' % (g, len(rr), stat(rr)[1], len(rr), stat(rl)[1], len(rl)))
    L += ['', '## 문장별', '', '| id | 문장 | 정답 | 규칙 기반 | LLM |', '|---|---|---|---|---|']
    for cid in sorted(set(r['id'] for r in rows), key=lambda x: [r['id'] for r in rows].index(x)):
        r0 = next(r for r in rows if r['id'] == cid)
        exp = []
        if r0['expect_dock'] != 'skip':
            exp.append('베이 %s' % (r0['expect_dock'] if r0['expect_dock'] is not None else '없음'))
        if r0['expect_loiter'] != 'skip':
            exp.append('부표 %s' % (r0['expect_loiter'] if r0['expect_loiter'] is not None else '없음'))
        def cell(rs):
            return ' · '.join('%s%s' % ({'정답': '○', '잘못 보냄': '✗', '놓침': '△'}[r['verdict']],
                                        '' if r['verdict'] == '정답' else '(%s%s)' % (
                                            '' if r['got_dock'] is None else '베이 %s ' % r['got_dock'],
                                            '' if r['got_loiter'] is None else '부표 %s' % r['got_loiter']))
                              for r in rs)
        L.append('| %s | %s | %s | %s | %s |' % (cid, r0['text'], ', '.join(exp),
                                                  cell([r for r in rule if r['id'] == cid]),
                                                  cell([r for r in llm if r['id'] == cid])))
    L += ['', '○ 정답 · ✗ 잘못 보냄 · △ 놓침. 괄호는 실제로 보낸 값 (부표 = [돌 부표 비트, 시계 비트], 1 빨강 2 초록 4 노랑)']
    open(os.path.join(out, 'summary.md'), 'w', encoding='utf-8').write('\n'.join(L) + '\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cases', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--repeat', type=int, default=2)
    ap.add_argument('--only', default=None, help='rule 또는 llm 만')
    a = ap.parse_args()
    spec = json.load(open(a.cases, encoding='utf-8'))
    cases = spec['cases']
    groups = list(dict.fromkeys(c['group'] for c in cases))
    os.makedirs(a.out, exist_ok=True)
    st = status_text()
    log = open(os.path.join(a.out, 'log.jsonl'), 'w', encoding='utf-8')
    rows = []
    plan = [('rule', 1), ('llm', a.repeat)]
    if a.only:
        plan = [p for p in plan if p[0] == a.only]
    for backend, rep in plan:
        for k in range(rep):
            for c in cases:
                r = run_case(backend, c, st, log)
                r['rep'] = k + 1
                rows.append(r)
                print('%-4s %d %s %-6s %s' % (backend, k + 1, c['id'], r['verdict'], r['sec']), flush=True)
    with open(os.path.join(a.out, 'results.csv'), 'w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    summarize(rows, groups, a.out)
    print(open(os.path.join(a.out, 'summary.md'), encoding='utf-8').read())


if __name__ == '__main__':
    main()
