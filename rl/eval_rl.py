#!/usr/bin/env python3
"""eval_rl.py — 부표 선회: 학습 정책 vs 고전 유도 (대리 모델, 처음 보는 무작위 배 500 척).

  ~/capstone_ws/rl_venv/bin/python rl/eval_rl.py
  → docs/rl_compare/ : curve.png (학습 곡선), summary.md, results.csv, tuned_classical.txt

  고전 (지금)      : setup.m 의 K_LOITER = 0.6, U_LOITER = 1.2
  고전 (다시 맞춤)  : K_LOI · U_LOI 를 격자로 골라 맞춤 — 맞춤은 다른 배(시드 20000~)로, 채점은 시험 배로
  RL               : 시드 3 개 각각 + 내보낸 정책 (Simulink 와 같은 식, numpy)
"""
import csv, itertools, json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from orbit_env import run_classical, run_policy, R  # noqa: E402

ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, 'docs', 'rl_compare')
N_TEST = 500
TEST0, TUNE0 = 50_000, 20_000


def score(ms):
    a = lambda k: np.array([m[k] for m in ms], dtype=float)
    ok = a('ok') > 0
    return {'n': len(ms), 'ok': ok.mean(), 'hit': a('hit').mean(),
            'time': a('time')[ok].mean() if ok.any() else np.nan,
            'time_p95': np.percentile(a('time')[ok], 95) if ok.any() else np.nan,
            'r_mean': a('r_mean').mean(), 'r_min': a('r_min').min(), 'r_min_mean': a('r_min').mean(),
            'rms_tail': a('rms_tail').mean(), 'energy': a('energy').mean()}


def cost(s):
    """맞춤 기준 = 학습 보상과 같은 뜻 : 완료 · 접촉 없음 · 빠름 · 반경 오차 작음"""
    return (1 - s['ok']) * 200 + s['hit'] * 500 + s['time'] + 10 * s['rms_tail']


def tune():
    best = None
    for k, u in itertools.product([0.3, 0.45, 0.6, 0.8, 1.0, 1.3, 1.6, 2.0], [1.0, 1.2, 1.4, 1.6, 1.8]):
        s = score([run_classical(np.random.default_rng(TUNE0 + i), k_loi=k, u_loi=u) for i in range(100)])
        if best is None or cost(s) < best[0]:
            best = (cost(s), k, u, s)
    return best


def load_np_policy(path):
    W = np.load(path)
    def fn(o):
        h = np.tanh(W['W0'] @ o + W['b0'])
        h = np.tanh(W['W1'] @ h + W['b1'])
        return W['W2'] @ h + W['b2']
    return fn


def main():
    os.makedirs(OUT, exist_ok=True)
    rows = {}
    test = lambda fn: score([fn(np.random.default_rng(TEST0 + i)) for i in range(N_TEST)])
    rows['고전 (지금 Simulink, K_LOI 0.6 · U 1.2)'] = test(lambda rng: run_classical(rng))
    tp = os.path.join(OUT, 'tuned_classical.txt')
    if os.path.exists(tp):
        k, u = json.load(open(tp))
    else:
        _, k, u, _ = tune()
        json.dump([k, u], open(tp, 'w'))
    rows['고전 다시 맞춤 (K_LOI %.2f · U %.1f)' % (k, u)] = test(lambda rng: run_classical(rng, k_loi=k, u_loi=u))
    from stable_baselines3 import PPO
    for rd, tag in (('runs_v1', 'v1 (접촉만 벌함)'), ('runs', 'v2 (안전 여유 항)')):
        if not os.path.isdir(os.path.join(HERE, rd)):
            continue
        for sd in sorted(d for d in os.listdir(os.path.join(HERE, rd)) if d.startswith('seed')):
            p = os.path.join(HERE, rd, sd, 'model.zip')
            if os.path.exists(p):
                mdl = PPO.load(p, device='cpu')
                rows['RL %s %s' % (tag, sd)] = test(lambda rng: run_policy(lambda o: mdl.predict(o, deterministic=True)[0], rng))
    npz = os.path.join(ROOT, 'simulink', 'orbit_policy.npz')
    if os.path.exists(npz):
        rows['RL 내보낸 정책 (Simulink 식, numpy)'] = test(lambda rng: run_policy(load_np_policy(npz), rng))
    # 흔들지 않은 배 (Gazebo 와 같은 공칭 값) — 출발 경우·방향별
    nom = {}
    for name, fn in [('고전 (지금)', lambda rng, kd, d: run_classical(rng, False, kd, d)),
                     ('고전 다시 맞춤', lambda rng, kd, d: run_classical(rng, False, kd, d, k, u))]:
        nom[name] = score([fn(np.random.default_rng(TEST0 + i), kd, d) for i in range(20) for kd in (0, 1) for d in (1, -1)])
    if os.path.exists(npz):
        f = load_np_policy(npz)
        nom['RL 내보낸 정책'] = score([run_policy(f, np.random.default_rng(TEST0 + i), False, kd, d)
                                   for i in range(20) for kd in (0, 1) for d in (1, -1)])
    write(rows, nom)
    plot_curves(rows)


def write(rows, nom):
    with open(os.path.join(OUT, 'results.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f); keys = list(next(iter(rows.values())).keys())
        w.writerow(['method'] + keys)
        for n, s in list(rows.items()) + [('공칭: ' + n, s) for n, s in nom.items()]:
            w.writerow([n] + [round(float(s[k]), 4) for k in keys])
    L = ['# 부표 선회 — 학습 정책(PPO) vs 고전 유도 (대리 모델)', '',
         '- 시험 배 %d 척: 질량·관성 0.8~1.6 배, 감쇠 0.7~1.3 배, 추력 0.85~1.1 배, 지연 0~0.1 s, 해류 0~0.15 m/s, '
         '퓨전 중심 오차 0~0.7 m (선회 중 1 m 까지 움직임), 측정 잡음. 출발은 기록에서 본 두 경우 (달려 들어옴 · 멈춘 채) — '
         '학습 · 맞춤에 쓰지 않은 시드' % N_TEST,
         '- 반경 목표 %.1f m, 접촉 = 실제 부표에서 2.5 m 안. 완료 = 추정 중심 기준 2π + 0.35 rad (Stateflow 와 같음)' % R,
         '- 정상 반경 오차 = 선회 뒤쪽 3/4 의 실제 부표 기준 (반경 - 5 m) RMS', '',
         '| 방식 | 완료 | 접촉 | 한 바퀴 시간 (평균 · 95 %) | 반경 평균 | 최소 거리 (가장 가까움 · 평균) | 정상 반경 오차 RMS | 추력 사용 [kN·s] |',
         '|---|---|---|---|---|---|---|---|']
    for n, s in rows.items():
        L.append('| %s | %.1f %% | %.1f %% | %.1f · %.1f s | %.2f m | %.2f · %.2f m | %.2f m | %.1f |' % (
            n, 100 * s['ok'], 100 * s['hit'], s['time'], s['time_p95'], s['r_mean'], s['r_min'], s['r_min_mean'],
            s['rms_tail'], s['energy']))
    L += ['', '## 흔들지 않은 배 (Gazebo 공칭 값, 출발 2 경우 × 방향 2 × 20)', '',
          '| 방식 | 완료 | 접촉 | 한 바퀴 시간 | 반경 평균 | 최소 거리 | 정상 반경 오차 RMS |', '|---|---|---|---|---|---|---|']
    for n, s in nom.items():
        L.append('| %s | %.0f %% | %.0f %% | %.1f s | %.2f m | %.2f m | %.2f m |' % (
            n, 100 * s['ok'], 100 * s['hit'], s['time'], s['r_mean'], s['r_min'], s['rms_tail']))
    open(os.path.join(OUT, 'summary.md'), 'w', encoding='utf-8').write('\n'.join(L) + '\n')
    print('\n'.join(L))


def plot_curves(rows):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    runs = [(rd, sd) for rd in ('runs_v1', 'runs') if os.path.isdir(os.path.join(HERE, rd))
            for sd in sorted(d for d in os.listdir(os.path.join(HERE, rd)) if d.startswith('seed'))]
    fig, ax = plt.subplots(1, 4, figsize=(20, 4))
    cl = rows['고전 (지금 Simulink, K_LOI 0.6 · U 1.2)']
    tn = [v for n, v in rows.items() if n.startswith('고전 다시')][0]
    for rd, sd in runs:
        p = os.path.join(HERE, rd, sd, 'curve.csv')
        if not os.path.exists(p):
            continue
        d = np.genfromtxt(p, delimiter=',', names=True)
        x = d['steps'] / 1e6
        v1 = rd == 'runs_v1'
        kw = dict(label=('v1 ' if v1 else 'v2 ') + sd, alpha=0.35 if v1 else 1.0, ls='-' if not v1 else '--')
        if not v1:
            ax[0].plot(x, d['ep_reward'], **kw)
        ax[1].plot(x, np.where(d['ok'] > 0.5, d['time'], np.nan), **kw)
        ax[2].plot(x, d['rms_tail'], **kw)
        ax[3].plot(x, d['r_min'], **kw)
    ax[3].axhline(2.5, color='r', lw=1, label='contact 2.5 m')
    for a, key in zip(ax[1:], ['time', 'rms_tail', 'r_min_mean']):
        a.axhline(cl[key], color='k', ls='--', label='classical (now)')
        a.axhline(tn[key], color='gray', ls=':', label='classical (re-tuned)')
    ax[0].set_title('mean episode reward (training)'); ax[1].set_title('orbit time [s] (eval, 64 boats)')
    ax[2].set_title('steady radius error RMS [m] (eval)'); ax[3].set_title('closest distance to buoy [m] (eval mean)')
    ax[0].set_title('mean episode reward (training, v2)')
    for a in ax:
        a.set_xlabel('environment steps [M] (1 step = 0.2 s)'); a.grid(alpha=.3); a.legend(fontsize=8)
    ax[2].set_ylim(0, 3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, 'curve.png'), dpi=120)


if __name__ == '__main__':
    main()
