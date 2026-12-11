#!/usr/bin/env python3
"""placard_world.py — 도킹 표식 배치만 바꾼 월드 복사본을 만든다 (VLM 비교 실험용)

  python3 tools/placard_world.py <원본.sdf> <출력.sdf> blue:square green:circle red:triangle
    인자 3 개 = 서 · 가운데 · 동 베이.  색 red green blue orange yellow,  모양 triangle circle square

  원본 sim/haeyangnuri.sdf 는 건드리지 않는다. 표식판(plate0~2)은 그대로 두고 그 위 도형(sym*)만 바꾼다.
"""
import re
import sys

RGB = {'red': (0.85, 0.12, 0.1), 'green': (0.05, 0.55, 0.2), 'blue': (0.08, 0.18, 0.8),
       'orange': (0.95, 0.45, 0.05), 'yellow': (0.95, 0.85, 0.1)}
BAY_X = (-8.6, 0.0, 8.6)
Y, Z = 29.32, 3.0


def mat(c):
    r, g, b = RGB[c]
    s = '%.2f %.2f %.2f 1.0' % (r, g, b)
    return '<material><ambient>%s</ambient><diffuse>%s</diffuse></material>' % (s, s)


def symbol(k, color, shape):
    x = BAY_X[k]
    if shape == 'square':
        return ['<visual name="sym%d_0"><pose>%.1f %.2f %.1f 0 0 0</pose><geometry><box><size>1.0 0.04 1.0'
                '</size></box></geometry>%s</visual>' % (k, x, Y, Z, mat(color))]
    if shape == 'circle':
        return ['<visual name="sym%d_0"><pose>%.1f %.2f %.1f 1.5707963 0 0</pose><geometry><cylinder>'
                '<radius>0.52</radius><length>0.04</length></cylinder></geometry>%s</visual>'
                % (k, x, Y, Z, mat(color))]
    if shape == 'triangle':                       # 원본과 같이 막대 10 개를 쌓는다 (밑변 1.15 m · 높이 1.0 m)
        out = []
        for i in range(10):
            w = 1.092 - 0.115 * i
            out.append('<visual name="sym%d_%d"><pose>%.1f %.2f %.3f 0 0 0</pose><geometry><box><size>'
                       '%.3f 0.04 0.100</size></box></geometry>%s</visual>'
                       % (k, i, x, Y, Z - 0.45 + 0.1 * i, w, mat(color)))
        return out
    raise SystemExit('모양을 모름: ' + shape)


def main():
    if len(sys.argv) != 6:
        raise SystemExit(__doc__)
    src, dst, bays = sys.argv[1], sys.argv[2], sys.argv[3:]
    text = open(src, encoding='utf-8').read()
    text, n = re.subn(r'<visual name="sym\d_\d+">.*?</visual>', '', text, flags=re.S)
    if n == 0:
        raise SystemExit('원본에서 표식 도형(sym*)을 찾지 못함')
    for k, spec in enumerate(bays):
        color, shape = spec.split(':')
        if color not in RGB:
            raise SystemExit('색을 모름: ' + color)
        anchor = re.search(r'(<visual name="plate%d">.*?</visual>)' % k, text, flags=re.S)
        text = text[:anchor.end()] + ''.join(symbol(k, color, shape)) + text[anchor.end():]
    open(dst, 'w', encoding='utf-8').write(text)
    print('%s  ←  %s (도형 %d 개 교체)' % (dst, ' '.join(bays), n))


if __name__ == '__main__':
    main()
