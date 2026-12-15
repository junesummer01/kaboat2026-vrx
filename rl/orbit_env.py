#!/usr/bin/env python3
"""orbit_env.py — 부표 선회(구간 4 BuoyOrbit) 학습 환경과 고전 제어 기준.

  배      : WAM-V 3 자유도 (질량·감쇠는 sim/wamv_term_components.xacro 값, 무작위로 ±흔듦)
  안쪽 고리: Simulink Control · Allocation 과 같은 식 (선수각 PD · 전후 PI · 횡 PI · 3 추진기 배분)
  정책    : 0.2 s 마다 [선수각 보정, 전후 속도 명령, 횡 속도 명령] 을 낸다 → 안쪽 고리가 추력으로 바꾼다
  고전    : Simulink Guidance mode 5 벡터장 (접선 + atan(K_LOI*(rho - R)))

좌표는 NED (x 북, y 동, psi 북에서 시계, r 시계 +). 시계/반시계는 dirc = +1/-1.
관측은 dirc 로 좌우를 뒤집어 한 정책이 두 방향을 다 돈다.
"""
import math
import numpy as np

try:
    import gymnasium as gym
    from gymnasium import spaces
except ImportError:                      # 평가·내보내기만 할 때
    gym = None

# ---- setup.m 과 같은 값 -------------------------------------------------------
TS = 0.05
R = 5.0                                  # SEARCH_R
SEARCH_ANGLE = 2 * math.pi + 0.35
U_LOITER, K_LOI = 1.2, 0.6
HP, HD = 900.0, 700.0
SP, SI, SAW = 350.0, 60.0, 1 / 350.0
YP, YI, YAW = 300.0, 50.0, 1 / 300.0
XU_FF, XUU_FF, YV_FF, YVV_FF = 100.0, 150.0, 100.0, 100.0
F_MAX, F_BOW = 800.0, 400.0
B_HALF, L_BOW = 1.027135, 0.75
# ---- 배 (xacro) --------------------------------------------------------------
MASS, IZZ = 180.0, 446.0
XU, XUU, YV, YVV, NR, NRR = 100.0, 150.0, 100.0, 100.0, 800.0, 800.0

# ---- 정책 행동 범위 -----------------------------------------------------------
DPSI_MAX = math.radians(80)              # 접선 방향에서 ± 보정
U_MIN, U_MAX = 0.3, 1.8                  # 전후 속도 명령 [m/s]
V_MAX = 0.5                              # 횡 속도 명령 [m/s]
DECIM = 4                                # 정책 주기 = 4 * 0.05 = 0.2 s
T_MAX = 90.0
R_HIT = 2.5                              # 이보다 가까우면 부표 접촉으로 봄 (선체 반폭 1.2 + 부표 + 여유)
R_SAFE, R_STOP = 3.8, 3.0               # v2 학습 보상의 안전 여유 (채점의 접촉은 R_HIT 그대로)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def act_to_cmd(a):
    """정책 출력 [-1, 1]^3 → (선수각 보정, u_ref, v_ref). Simulink 쪽 식과 같아야 한다"""
    a = np.clip(a, -1, 1)
    return a[0] * DPSI_MAX, U_MIN + (a[1] + 1) / 2 * (U_MAX - U_MIN), a[2] * V_MAX


def observe(x, y, psi, u, v, r, cx, cy, dirc, prev):
    """관측 9 개 — Simulink 정책 블록과 같은 식 (rl/export_policy.py 가 같은 순서로 적는다)"""
    a = math.atan2(y - cy, x - cx)
    rho = math.hypot(x - cx, y - cy)
    psi_t = a + dirc * math.pi / 2                       # 접선 방향
    e = dirc * wrap(psi - psi_t)                          # 배 선수각 - 접선 (뒤집음)
    return np.array([np.clip((rho - R) / 5.0, -2, 3), math.sin(e), math.cos(e),
                     u / 1.5, dirc * v / 0.5, dirc * r / 0.5,
                     prev[0], prev[1], prev[2]], dtype=np.float32)


class Boat:
    """3 자유도 배 + Simulink 안쪽 고리"""

    def __init__(self, rng, randomize=True):
        k = (lambda lo, hi: rng.uniform(lo, hi)) if randomize else (lambda lo, hi: 1.0)
        self.m_u = MASS * k(0.8, 1.6)                     # 부가질량 몫 (기록 맞춤에서 실질 질량이 더 크게 나옴)
        self.m_v = MASS * k(0.8, 1.6)
        self.iz = IZZ * k(0.8, 1.6)
        self.du = k(0.7, 1.3); self.dv = k(0.7, 1.3); self.dr = k(0.7, 1.3)
        self.kt = k(0.85, 1.1)                            # 추력 비율
        self.kn = k(0.85, 1.15)                           # 선미 추진기 모멘트 팔
        self.cur = (rng.uniform(0, 0.15) if randomize else 0.0, rng.uniform(-math.pi, math.pi))
        self.lag = int(rng.integers(0, 3)) if randomize else 0
        self.Iu = 0.0; self.Iv = 0.0
        self.fq = [(0.0, 0.0, 0.0)] * (self.lag + 1)

    def ctrl(self, psi_ref, u_ref, v_ref, psi, u, v, r, sway):
        """Simulink Ctrl + Alloc"""
        e = wrap(psi_ref - psi)
        N = HP * e - HD * r
        eu = u_ref - u
        Xc = XU_FF * u_ref + XUU_FF * abs(u_ref) * u_ref + SP * eu + SI * self.Iu
        X = min(max(Xc, -1.2 * F_MAX), 1.8 * F_MAX)
        self.Iu += TS * (eu + SAW * (X - Xc))
        Y = 0.0
        if sway:
            ev = v_ref - v
            Yc = YV_FF * v_ref + YVV_FF * abs(v_ref) * v_ref + YP * ev + YI * self.Iv
            Y = min(max(Yc, -F_BOW), F_BOW)
            self.Iv += TS * (ev + YAW * (Y - Yc))
        else:
            self.Iv = 0.0
        FB = min(max(Y, -F_BOW), F_BOW)
        M = min(max(N - L_BOW * FB, -2 * B_HALF * F_MAX), 2 * B_HALF * F_MAX)
        dF = M / (2 * B_HALF)
        Xm = 2 * (F_MAX - abs(dF))
        Xs = min(max(X, -Xm), Xm)
        return Xs / 2 + dF, Xs / 2 - dF, FB

    def step(self, s, F):
        """s = [x, y, psi, u, v, r] (u, v 는 물에 대한 속도), F = (FL, FR, FB)"""
        self.fq.append(F)
        FL, FR, FB = self.fq.pop(0)
        x, y, psi, u, v, r = s
        X = self.kt * (FL + FR); Y = self.kt * FB
        N = self.kt * ((FL - FR) * B_HALF * self.kn + L_BOW * FB)
        du = (X - self.du * (XU + XUU * abs(u)) * u) / self.m_u + v * r
        dv = (Y - self.dv * (YV + YVV * abs(v)) * v) / self.m_v - u * r
        dr = (N - self.dr * (NR + NRR * abs(r)) * r) / self.iz
        c, sn = math.cos(psi), math.sin(psi)
        vc, ac = self.cur
        xd = c * u - sn * v + vc * math.cos(ac)
        yd = sn * u + c * v + vc * math.sin(ac)
        return np.array([x + TS * xd, y + TS * yd, wrap(psi + TS * r), u + TS * du, v + TS * dv, r + TS * dr])


def start_state(rng, kind=None):
    """BuoyOrbit 에 들어설 때 — 기록에서 본 두 경우 (부표 기준 좌표, 부표 = 원점)"""
    kind = kind if kind is not None else int(rng.integers(0, 2))
    if kind == 0:   # BuoyGo 에서 달려 들어옴: 13~15 m, 부표 쪽으로, 약 1 m/s
        rho = rng.uniform(12.5, 15.0); b = rng.uniform(-math.pi, math.pi)
        x, y = rho * math.cos(b), rho * math.sin(b)
        psi = wrap(b + math.pi + rng.uniform(-0.4, 0.4))
        return np.array([x, y, psi, rng.uniform(0.8, 1.2), rng.uniform(-0.3, 0.1), rng.uniform(-0.05, 0.2)])
    # ScanSpin 뒤: 9~14 m, 아무 방향, 거의 멈춤 · 제자리 회전 중
    rho = rng.uniform(9.0, 14.0); b = rng.uniform(-math.pi, math.pi)
    x, y = rho * math.cos(b), rho * math.sin(b)
    return np.array([x, y, rng.uniform(-math.pi, math.pi), rng.uniform(-0.2, 0.1), rng.uniform(-0.05, 0.05),
                     rng.uniform(0.0, 0.3)])


def classical(s, cx, cy, dirc, k_loi=K_LOI, u_loi=U_LOITER):
    """Simulink Guidance mode 5 (지금 쓰는 고전 유도)"""
    x, y, psi = s[0], s[1], s[2]
    a = math.atan2(y - cy, x - cx); rho = math.hypot(x - cx, y - cy)
    psi_ref = wrap(a + dirc * (math.pi / 2 + math.atan(k_loi * (rho - R))))
    e = wrap(psi_ref - psi)
    return psi_ref, u_loi * max(0.2, math.cos(e)), 0.0


class Episode:
    """한 번의 선회. 정책·고전 공용. 채점 지표도 여기서 모은다"""

    def __init__(self, rng, randomize=True, kind=None, dirc=None, noise=True):
        self.rng = rng
        self.boat = Boat(rng, randomize)
        self.s = start_state(rng, kind)
        self.dirc = dirc if dirc is not None else (1 if rng.random() < 0.5 else -1)
        # 퓨전 중심 추정: 처음 오차 0~0.7 m, 선회 중 최대 약 1 m 까지 천천히 움직임
        e0 = rng.uniform(0, 0.7) if randomize else 0.0; a0 = rng.uniform(-math.pi, math.pi)
        self.c = np.array([e0 * math.cos(a0), e0 * math.sin(a0)])
        self.cv = rng.normal(0, 0.012, 2) if randomize else np.zeros(2)
        self.noise = noise and randomize
        self.t = 0.0; self.ang = 0.0
        self.angp = math.atan2(self.s[1], self.s[0])
        self.prev = np.zeros(3, dtype=np.float32)
        self.rho_log = []; self.energy = 0.0; self.done = False; self.hit = False; self.ok = False

    def meas(self):
        s = self.s.copy()
        if self.noise:
            s[0:2] += self.rng.normal(0, 0.08, 2); s[2] += self.rng.normal(0, 0.01)
            s[3:5] += self.rng.normal(0, 0.03, 2); s[5] += self.rng.normal(0, 0.01)
        return s

    def obs(self):
        m = self.meas()
        return observe(m[0], m[1], m[2], m[3], m[4], m[5], self.c[0], self.c[1], self.dirc, self.prev), m

    def advance(self, cmd_fn, sway):
        """DECIM 걸음 진행. cmd_fn(meas) → (psi_ref, u_ref, v_ref). 보상 성분을 돌려준다"""
        dang = 0.0; rerr = 0.0
        for _ in range(DECIM):
            m = self.meas()
            psi_ref, u_ref, v_ref = cmd_fn(m)
            F = self.boat.ctrl(psi_ref, u_ref, v_ref, m[2], m[3], m[4], m[5], sway)
            self.energy += TS * (abs(F[0]) + abs(F[1]) + abs(F[2])) / 1000.0
            self.s = self.boat.step(self.s, F)
            if np.linalg.norm(self.c) < 1.1:
                self.c = self.c + self.cv * TS * 4
            self.t += TS
            # 채점은 실제 부표(원점) 기준, 진행각은 차트처럼 추정 중심 기준
            rho_true = math.hypot(self.s[0], self.s[1])
            a = math.atan2(self.s[1] - self.c[1], self.s[0] - self.c[0])
            d = wrap(a - self.angp); self.angp = a
            self.ang += d; dang += self.dirc * d
            self.rho_log.append(rho_true)
            rerr += TS * (rho_true - R) ** 2
            if rho_true < R_HIT:
                self.hit = True; self.done = True; break
            if self.dirc * self.ang > SEARCH_ANGLE:
                self.ok = True; self.done = True; break
            if self.t >= T_MAX:
                self.done = True; break
        return dang, rerr

    def metrics(self):
        r = np.array(self.rho_log)
        k = len(r) // 4
        return {'ok': self.ok, 'hit': self.hit, 'time': self.t, 'r_mean': float(r.mean()),
                'r_min': float(r.min()), 'r_max': float(r.max()),
                'rms_tail': float(np.sqrt(np.mean((r[k:] - R) ** 2))),     # 들어온 뒤 (뒤쪽 3/4) 반경 오차
                'energy': self.energy}


if gym is not None:
    class OrbitEnv(gym.Env):
        """정책 학습용. 보상 = 정해진 방향 진행각 - 반경 오차 - 행동 변화 + 완료 보너스 - 접촉"""
        metadata = {}

        def __init__(self, seed=None, randomize=True, w_r=0.08, w_da=0.05, safe=True):
            # safe (v2) : 부표에서 R_SAFE 안으로 들어가면 거리 제곱 벌점, R_STOP 안이면 접촉으로 보고 끝냄
            #             v1 (safe=False) 은 2.5 m 접촉만 벌했다 — 최소 거리 여유가 얇아 v2 를 만들었다
            self.observation_space = spaces.Box(-5, 5, (9,), np.float32)
            self.action_space = spaces.Box(-1, 1, (3,), np.float32)
            self.rng = np.random.default_rng(seed)
            self.randomize = randomize; self.w_r = w_r; self.w_da = w_da; self.safe = safe

        def reset(self, seed=None, options=None):
            if seed is not None:
                self.rng = np.random.default_rng(seed)
            self.ep = Episode(self.rng, self.randomize)
            o, _ = self.ep.obs()
            return o, {}

        def step(self, action):
            ep = self.ep
            action = np.clip(np.asarray(action, dtype=np.float32), -1, 1)
            dpsi, u_ref, v_ref = act_to_cmd(action)

            def cmd(m):
                a = math.atan2(m[1] - ep.c[1], m[0] - ep.c[0])
                return wrap(a + ep.dirc * math.pi / 2 + ep.dirc * dpsi), u_ref, ep.dirc * v_ref

            dang, rerr = ep.advance(cmd, sway=True)
            rew = 2.0 * dang - self.w_r * rerr - self.w_da * float(np.sum((action - ep.prev) ** 2))
            ep.prev = action
            if self.safe and not ep.done:
                rmin = min(ep.rho_log[-DECIM:])
                rew -= 2.0 * max(0.0, R_SAFE - rmin) ** 2
                if rmin < R_STOP:
                    ep.hit = True; ep.done = True; rew -= 20.0
            if ep.hit:
                rew -= 30.0
            if ep.ok:
                rew += 10.0
            o, _ = ep.obs()
            return o, rew, ep.done and (ep.ok or ep.hit), ep.done and not (ep.ok or ep.hit), {}


def run_classical(rng, randomize=True, kind=None, dirc=None, k_loi=K_LOI, u_loi=U_LOITER):
    ep = Episode(rng, randomize, kind, dirc)
    while not ep.done:
        ep.advance(lambda m: classical(m, ep.c[0], ep.c[1], ep.dirc, k_loi, u_loi), sway=False)
    return ep.metrics()


def run_policy(fn, rng, randomize=True, kind=None, dirc=None):
    """fn(obs) → action (결정적)"""
    ep = Episode(rng, randomize, kind, dirc)
    while not ep.done:
        o, _ = ep.obs()
        a = np.clip(fn(o), -1, 1)
        dpsi, u_ref, v_ref = act_to_cmd(a)
        ep.advance(lambda m: (wrap(math.atan2(m[1] - ep.c[1], m[0] - ep.c[0]) + ep.dirc * (math.pi / 2 + dpsi)),
                              u_ref, ep.dirc * v_ref), sway=True)
        ep.prev = a.astype(np.float32)
    return ep.metrics()


if __name__ == '__main__':
    # 기준 확인: 흔들지 않은 배 + 고전 유도 → Gazebo 기록 (정상 반경 약 6.15 m, 한 바퀴 약 42 s) 과 비교
    rng = np.random.default_rng(0)
    for kind in (0, 1):
        ms = [run_classical(rng, randomize=False, kind=kind, dirc=d) for d in (1, -1) for _ in range(3)]
        print('start kind', kind, {k: round(float(np.mean([m[k] for m in ms])), 2) for k in ms[0]})
