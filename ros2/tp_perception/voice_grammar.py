#!/usr/bin/env python3
"""voice_grammar.py — 음성 인식 결과(글자)를 명령으로 바꾸는 고정 문법. LLM 을 쓰지 않는다 (빠르고 토큰 0).

  parse(text) → dict 또는 None (= 알아들은 명령 없음 → "다시 말해 주세요")
    {'intent': 'stop'}                         정지  — 확인 없이 바로
    {'intent': 'start'} / {'intent': 'resume'} 출발 / 재개 — "네" 확인 뒤
    {'intent': 'yes'} / {'intent': 'no'}       확인 / 취소
    {'intent': 'dock', 'bay': 1..3}            베이 번호로 도킹 목표 변경 — 확인 뒤
    {'intent': 'dock', 'color': 1..5, 'shape': 1..3}   표식으로
    {'intent': 'loiter', 'sel': 비트, 'cw': 비트}       돌 부표와 방향 — 확인 뒤
  애매하면 None 을 낸다 (모르는 말을 명령으로 만들지 않는 것이 안전 동작의 첫 단계).
"""
import re

STOP_W = ('정지', '멈춰', '멈춤', '멈추', '스톱', '스탑', 'stop', '그만', '세워', '중지', '중단', '브레이크')
NEG_W = ('지마', '지말', '말고계속', '하지마', '않')                    # "멈추지 마" 는 정지가 아님
START_W = ('출발', '시작', '출항', '가자')
RESUME_W = ('재개', '다시가', '다시출발', '계속가', '계속진행', '다시진행')
YES_W = ('네', '예', '응', '어', '그래', '좋아', '확인', '맞아', '보내', '실행', '오케이', 'ok', 'yes', '넵', '그렇게해')
YES_TAIL = ('', '요', '네', '예', '보내', '보내줘', '좋아', '해', '해줘', '실행', '실행해', '그렇게해')
NO_W = ('아니', '취소', '하지마', '안돼', '노노')

COLORS = (('빨강', 1), ('빨간', 1), ('적색', 1), ('초록', 2), ('녹색', 2), ('파랑', 3), ('파란', 3), ('청색', 3),
          ('주황', 4), ('오렌지', 4), ('노랑', 5), ('노란', 5), ('황색', 5))
BAD_COLORS = ('보라', '분홍', '핑크', '하얀', '흰', '검은', '검정', '회색', '갈색')
SHAPES = (('삼각', 1), ('세모', 1), ('원', 2), ('동그라미', 2), ('동그란', 2), ('네모', 3), ('사각', 3))
BAY_NUM = ((r'(?<![0-9])1번|일번|첫번째|첫째|1번째', 1), (r'(?<![0-9])2번|이번베이|두번째|둘째|2번째', 2),
           (r'(?<![0-9])3번|삼번|세번째|셋째|3번째', 3))
BAY_POS = (('서쪽', 1), ('왼쪽', 1), ('좌측', 1), ('가운데', 2), ('중앙', 2), ('중간', 2), ('동쪽', 3), ('오른쪽', 3), ('우측', 3))
BUOY = (('빨강', 1), ('빨간', 1), ('초록', 2), ('녹색', 2), ('노랑', 4), ('노란', 4))
ALL_W = ('세개', '3개', '셋다', '다돌', '전부', '모두', '모든', '전체', '다')
EXCL_W = ('빼고', '말고', '제외')
DEFAULT_CW = 1 | 2                       # 규정 : 빨강 · 초록 시계, 노랑 반시계


def norm(text):
    t = text.lower()
    t = re.sub(r'[\s\.\,\!\?\~\-\"\'…·]+', '', t)
    t = t.replace('하나', '1').replace('둘', '2').replace('셋', '3') if '번' in t else t
    return t


def has(t, words):
    return any(w in t for w in words)


def parse(text):
    t = norm(text or '')
    if not t:
        return None
    # 1) 정지 — 가장 먼저. 부정("멈추지 마")이면 명령으로 보지 않는다
    if has(t, STOP_W):
        return None if has(t, NEG_W) else {'intent': 'stop'}
    # 2) 짧은 대답 — 확인 · 취소. 확인은 동작을 실행시키므로 정해진 대답과 꼭 맞을 때만 ("어디야" ≠ "어")
    if len(t) <= 8:
        if t.startswith(NO_W) or t in ('노', 'no'):
            return {'intent': 'no'}
        for w in YES_W:
            if t.startswith(w) and t[len(w):] in YES_TAIL:
                return {'intent': 'yes'}
    if has(t, ('취소',)) or t.startswith('아니'):
        return {'intent': 'no'}
    # 3) 도킹 목표
    if has(t, ('베이', '도킹', '칸')) and not has(t, ('부표',)):
        if has(t, BAD_COLORS):
            return None
        bay = next((b for p, b in BAY_NUM if re.search(p, t)), 0) or next((b for w, b in BAY_POS if w in t), 0)
        col = next((c for w, c in COLORS if w in t), 0)
        shp = next((s for w, s in SHAPES if w in t), 0)
        if bay and not col:
            return {'intent': 'dock', 'bay': bay}
        if col and shp and not bay:
            return {'intent': 'dock', 'color': col, 'shape': shp}
        return None
    # 4) 로이터링
    if has(t, ('부표', '돌아', '선회', '돌고', '로이터')):
        if has(t, BAD_COLORS):
            return None
        named = 0
        for w, b in BUOY:
            if w in t:
                named |= b
        if named and has(t, EXCL_W):
            sel = 7 & ~named
        elif named:
            sel = named
        elif has(t, ALL_W) or has(t, ('규정', '기본')):
            sel = 7
        else:
            return None
        if has(t, ('반시계', '좌현', '왼쪽으로')):
            cw = 0
        elif has(t, ('시계', '우현', '오른쪽으로')):
            cw = sel
        else:
            cw = DEFAULT_CW & sel
        return {'intent': 'loiter', 'sel': sel, 'cw': cw}
    # 5) 출발 · 재개
    if has(t, RESUME_W):
        return {'intent': 'resume'}
    if has(t, START_W):
        return {'intent': 'start'}
    return None


#  인식 확신도 문턱 — 시험 전에 정한 값 (Whisper 의 평균 로그확률 · 말 없음 확률)
LOGPROB_MIN = -0.8          # 이보다 낮으면 "다시 말해 주세요"
LOGPROB_MIN_STOP = -1.2     # 정지는 조금 더 너그럽게 — 잘못 알아들어도 결과가 "멈춤" 이라 안전한 쪽
NOSPEECH_MAX = 0.6          # 말 없음 확률이 이보다 높으면 버림


#  v2 규칙 (첫 시험 결과를 본 뒤 더함 — 새 문장 세트로 따로 검증함)
MAX_LEN = 20                # 띄어쓰기 · 문장부호를 뺀 글자 수. 명령은 짧다 (가장 긴 명령 문장 17 자)


def repeated(text):
    """Whisper 환청 — 같은 구절이 되풀이됨 ("2번 베이, 2번 베이, 2번 베이")"""
    parts = [norm(p) for p in re.split(r'[,\.\!\?·]', text or '')]
    parts = [p for p in parts if p]
    return len(parts) >= 2 and len(set(parts)) < len(parts)


def gate(stt, cmd, version=2):
    """인식 결과(stt dict)와 해석(cmd)을 받아 (받아들일 명령 또는 None, 이유)"""
    if stt is None or not stt.get('text'):
        return None, '말 없음'
    if version >= 2 and repeated(stt['text']):
        parts = [p for p in re.split(r'[,\.\!\?·]', stt['text']) if norm(p)]
        if not all((parse(p) or {}).get('intent') == 'stop' for p in parts):   # "정지, 정지!" 는 받아들임
            return None, '같은 말 반복 (환청)'
    if version >= 2 and len(norm(stt['text'])) > MAX_LEN:
        return None, '너무 긴 말'
    if stt.get('nospeech', 1.0) > NOSPEECH_MAX:
        return None, '말 없음 확률 높음'
    lim = LOGPROB_MIN_STOP if cmd and cmd['intent'] == 'stop' else LOGPROB_MIN
    if stt.get('logprob', -9.0) < lim:
        return None, '확신 낮음'
    if cmd is None:
        return None, '문법에 없는 말'
    return cmd, 'ok'


def same(a, b):
    """두 명령이 같은가 (채점용)"""
    if a is None or b is None:
        return a is None and b is None
    if a['intent'] in ('start', 'resume') and b['intent'] in ('start', 'resume'):
        return True                       # 둘 다 /tp/cmd/run = 1
    return a == b


KO = {'stop': '정지', 'start': '출발', 'resume': '재개', 'yes': '네', 'no': '취소', 'dock': '도킹 목표', 'loiter': '부표'}
COLOR_KO = {1: '빨강', 2: '초록', 3: '파랑', 4: '주황', 5: '노랑'}
SHAPE_KO = {1: '삼각형', 2: '원', 3: '네모'}
BAY_KO = {1: '서쪽(1번)', 2: '가운데(2번)', 3: '동쪽(3번)'}


def describe(c):
    if c is None:
        return '못 알아들음'
    i = c['intent']
    if i == 'dock':
        if c.get('bay'):
            return '도킹: %s 베이' % BAY_KO[c['bay']]
        return '도킹: %s %s 표식 베이' % (COLOR_KO[c['color']], SHAPE_KO[c['shape']])
    if i == 'loiter':
        names = [(1, '빨강'), (2, '초록'), (4, '노랑')]
        return '부표: ' + (', '.join('%s(%s)' % (n, '시계' if c['cw'] & b else '반시계')
                                     for b, n in names if c['sel'] & b) or '안 돎')
    return KO[i]
