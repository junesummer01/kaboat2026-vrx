#!/usr/bin/env python3
"""orbit_logs.py — Gazebo 전 구간 주행 기록에서 부표 선회(BuoyOrbit)만 뽑아 고전 vs 학습 정책을 채점한다.

  python rl/orbit_logs.py docs/results/run_A.mat ... -- docs/results/run_B.mat ...
     '--' 앞 = 고전(ORBIT_CTRL 0) 기록, 뒤 = 학습 정책(ORBIT_CTRL 1) 기록
  → docs/rl_compare/gazebo.md

  거리는 실제 부표(setup.m SEARCH_NEC) 기준. 정책이 고전으로 넘긴 경우(선회 중 횡속도 명령이 0 이 됨)도 센다.
"""
import os, sys
import numpy as np
import scipy.io as sio

TAGS = ['x_n', 'y_n', 'psi', 'u', 'v', 'r', 'FL', 'FR', 'FB', 'psi_ref', 'u_ref', 'v_ref', 'x_cmd', 'y_cmd',
        'mode', 'seg', 'sid', 'valid', 'aux', 'bay', 'gate_v', 'obs_d', 'X', 'Y', 'N', 'spd', 'srch_c']
C = {n: i + 1 for i, n in enumerate(TAGS)}
BUOY = np.array([[28.0, -31.0], [23.0, -57.0], [7.0, -42.0]])
NAME = ['빨강', '초록', '노랑']
R = 5.0


def orbits(f):
    S = sio.loadmat(f, squeeze_me=True, struct_as_record=False)['S']
    D = S.D
    on = (D[:, C['sid']] == 26).astype(int)
    e = np.diff(np.r_[0, on, 0]); s0 = np.where(e == 1)[0]; s1 = np.where(e == -1)[0]
    out = []
    for a, b in zip(s0, s1):
        d = D[a:b]
        mx, my = d[:, C['x_n']].mean(), d[:, C['y_n']].mean()
        k = int(np.argmin(np.hypot(BUOY[:, 0] - mx, BUOY[:, 1] - my)))
        r = np.hypot(d[:, C['x_n']] - BUOY[k, 0], d[:, C['y_n']] - BUOY[k, 1])
        ang = np.unwrap(np.arctan2(d[:, C['y_n']] - BUOY[k, 1], d[:, C['x_n']] - BUOY[k, 0]))
        q = len(r) // 4
        sway = np.abs(d[:, C['v_ref']]) > 1e-6
        out.append({'file': os.path.basename(f), 'buoy': NAME[k], 'dir': int(d[0, C['aux']]),
                    'time': d[-1, 0] - d[0, 0], 'turn': np.degrees(ang[-1] - ang[0]),
                    'r_mean': r.mean(), 'r_min': r.min(), 'r_max': r.max(),
                    'rms_tail': np.sqrt(np.mean((r[q:] - R) ** 2)),
                    'rl_frac': sway.mean(), 'fallback': bool(sway[:5].any() and not sway[-20:].any()),
                    'energy': np.sum(np.abs(d[:, [C['FL'], C['FR'], C['FB']]])) * 0.05 / 1000})
    return out, getattr(S, 't_done', np.nan) - getattr(S, 't_start', np.nan)


def main():
    a = sys.argv[1:]
    i = a.index('--')
    groups = [('고전 (벡터장)', a[:i]), ('학습 정책 (PPO v2)', a[i + 1:])]
    L = ['# 부표 선회 — Gazebo 전 구간 주행 기록 (실제 부표 기준)', '',
         '| 방식 | 선회 수 | 1 회전 · 방향 맞음 | 한 바퀴 시간 | 반경 평균 | 최소 거리 | 최대 거리 | 정상 반경 오차 RMS | 추력 사용 [kN·s] | 주행 시간 |',
         '|---|---|---|---|---|---|---|---|---|---|']
    det = ['', '## 선회마다', '', '| 기록 | 방식 | 부표 | 방향 | 시간 | 회전 | 반경 평균 · 최소 · 최대 | RMS | 정책 사용 비율 |',
           '|---|---|---|---|---|---|---|---|---|']
    for name, files in groups:
        O = []; T = []
        for f in files:
            o, t = orbits(f); O += o; T.append(t)
        if not O:
            continue
        m = lambda k: np.mean([o[k] for o in O])
        good = sum(1 for o in O if abs(o['turn']) >= 360 and np.sign(o['turn']) == o['dir'])
        L.append('| %s | %d (%d 회 주행) | %d/%d | %.1f s | %.2f m | %.2f m | %.2f m | %.2f m | %.1f | %s |' % (
            name, len(O), len(files), good, len(O), m('time'), m('r_mean'), min(o['r_min'] for o in O),
            max(o['r_max'] for o in O), m('rms_tail'), m('energy'), ' · '.join('%.0f s' % t for t in T)))
        for o in O:
            det.append('| %s | %s | %s | %s | %.1f s | %+.0f° | %.2f · %.2f · %.2f m | %.2f m | %.0f %% |' % (
                o['file'], name, o['buoy'], '시계' if o['dir'] > 0 else '반시계', o['time'], o['turn'],
                o['r_mean'], o['r_min'], o['r_max'], o['rms_tail'], 100 * o['rl_frac']))
    out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'docs', 'rl_compare')
    os.makedirs(out, exist_ok=True)
    open(os.path.join(out, 'gazebo.md'), 'w', encoding='utf-8').write('\n'.join(L + det) + '\n')
    print('\n'.join(L + det))


if __name__ == '__main__':
    main()
