#!/usr/bin/env python3
"""train.py — 부표 선회 정책을 PPO 로 학습한다 (CPU, stable-baselines3).

  ~/capstone_ws/rl_venv/bin/python rl/train.py --seed 0 --steps 3000000
  → rl/runs/seed<N>/ : model.zip, curve.csv (학습 곡선: 걸음 수, 평균 보상, 평가 지표)

평가는 고정된 무작위 배 64 척(시드 고정)에서 결정적 정책으로 한다. 같은 배들로 고전 제어도 채점하므로
학습 곡선에 고전 기준선을 같이 그릴 수 있다.
"""
import argparse, csv, os, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from orbit_env import OrbitEnv, run_policy, run_classical  # noqa: E402

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

N_EVAL = 64


def evaluate(fn):
    ms = [fn(np.random.default_rng(10_000 + i)) for i in range(N_EVAL)]
    return {k: float(np.mean([m[k] for m in ms])) for k in ms[0]}


class CurveCB(BaseCallback):
    def __init__(self, path, every):
        super().__init__()
        self.path, self.every, self.next = path, every, 0
        self.f = open(path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['steps', 'ep_reward', 'ok', 'hit', 'time', 'r_mean', 'r_min', 'rms_tail', 'energy', 'wall_s'])
        self.t0 = time.time()

    def _on_step(self):
        if self.num_timesteps >= self.next:
            self.next += self.every
            buf = self.model.ep_info_buffer
            rew = float(np.mean([e['r'] for e in buf])) if buf else float('nan')
            pol = lambda o: self.model.predict(o, deterministic=True)[0]
            m = evaluate(lambda rng: run_policy(pol, rng))
            self.w.writerow([self.num_timesteps, rew, m['ok'], m['hit'], m['time'], m['r_mean'], m['r_min'],
                             m['rms_tail'], m['energy'], round(time.time() - self.t0)])
            self.f.flush()
            print('%8d  보상 %7.1f  완료 %.2f  접촉 %.2f  시간 %5.1f s  반경 평균 %.2f 최소 %.2f  RMS %.2f' %
                  (self.num_timesteps, rew, m['ok'], m['hit'], m['time'], m['r_mean'], m['r_min'], m['rms_tail']),
                  flush=True)
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--steps', type=int, default=3_000_000)
    ap.add_argument('--envs', type=int, default=16)
    ap.add_argument('--every', type=int, default=100_000)
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'runs'))
    ap.add_argument('--v1', action='store_true', help='안전 여유 항 없는 첫 보상 (rl/runs_v1)')
    a = ap.parse_args()
    out = os.path.join(a.out, 'seed%d' % a.seed)
    os.makedirs(out, exist_ok=True)
    if a.seed == 0 and not os.path.exists(os.path.join(a.out, 'classical_eval.txt')):
        m = evaluate(lambda rng: run_classical(rng))
        open(os.path.join(a.out, 'classical_eval.txt'), 'w').write(repr(m) + '\n')
        print('고전 기준 (같은 평가 배 64 척):', {k: round(v, 2) for k, v in m.items()}, flush=True)
    env = make_vec_env(OrbitEnv, n_envs=a.envs, seed=a.seed, vec_env_cls=SubprocVecEnv, env_kwargs=dict(safe=not a.v1))
    model = PPO('MlpPolicy', env, seed=a.seed, n_steps=256, batch_size=1024, n_epochs=10, gamma=0.99,
                gae_lambda=0.95, learning_rate=3e-4, ent_coef=0.0, clip_range=0.2,
                policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[64, 64])), verbose=0, device='cpu')
    model.learn(total_timesteps=a.steps, callback=CurveCB(os.path.join(out, 'curve.csv'), a.every))
    model.save(os.path.join(out, 'model.zip'))
    print('저장:', out)


if __name__ == '__main__':
    main()
