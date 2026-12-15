#!/usr/bin/env python3
"""export_policy.py — 학습한 PPO 정책(결정적 평균 행동)을 Simulink 가 읽는 가중치 벡터로 내보낸다.

  ~/capstone_ws/rl_venv/bin/python rl/export_policy.py rl/runs/seed0/model.zip
  → simulink/orbit_policy.mat (w: 4995×1 — setup.m 이 ORBIT_W 로 읽음), simulink/orbit_policy.npz (같은 값, 시험용)

  w = [W0(:); b0; W1(:); b1; W2(:); b2]   (열 우선, W0 64×9 · W1 64×64 · W2 3×64)
  a = W2*tanh(W1*tanh(W0*obs + b0) + b1) + b2,  그 뒤 [-1, 1] 로 자름 — Simulink OrbitPol 블록과 같은 식
"""
import os, sys
import numpy as np
from scipy.io import savemat

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from orbit_env import OrbitEnv  # noqa: E402


def main():
    from stable_baselines3 import PPO
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'runs', 'seed0', 'model.zip')
    mdl = PPO.load(src, device='cpu')
    net = mdl.policy.mlp_extractor.policy_net
    L = [net[0], net[2], mdl.policy.action_net]
    P = {}
    for i, l in enumerate(L):
        P['W%d' % i] = l.weight.detach().numpy().astype(np.float64)
        P['b%d' % i] = l.bias.detach().numpy().astype(np.float64)
    assert P['W0'].shape == (64, 9) and P['W1'].shape == (64, 64) and P['W2'].shape == (3, 64)
    # 같은지 확인: SB3 결정적 행동 vs 직접 계산
    env = OrbitEnv(seed=1)
    o, _ = env.reset()
    for _ in range(50):
        a_sb3 = mdl.predict(o, deterministic=True)[0]
        h = np.tanh(P['W0'] @ o + P['b0']); h = np.tanh(P['W1'] @ h + P['b1'])
        a_np = np.clip(P['W2'] @ h + P['b2'], -1, 1)
        assert np.allclose(a_sb3, a_np, atol=1e-5), (a_sb3, a_np)
        o, *_ = env.step(a_sb3)
    w = np.concatenate([P['W0'].ravel('F'), P['b0'], P['W1'].ravel('F'), P['b1'], P['W2'].ravel('F'), P['b2']])
    out = os.path.join(os.path.dirname(HERE), 'simulink')
    savemat(os.path.join(out, 'orbit_policy.mat'), {'w': w.reshape(-1, 1), 'src': os.path.relpath(src, os.path.dirname(HERE))})
    np.savez(os.path.join(out, 'orbit_policy.npz'), **P)
    print('내보냄: %d 개 가중치 ← %s' % (w.size, src))


if __name__ == '__main__':
    main()
