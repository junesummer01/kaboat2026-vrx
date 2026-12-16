%% setup.m — 자율운항 모델(TP_auto.slx) 의 모든 설정값
%
%   모델 InitFcn(tp_auto_init) 이 Run 마다 이 파일을 돌린다. 값은 여기서만 고친다.
%   처음 한 번은 명령창에서  setup  을 쳐도 된다 (경로를 올리고 모델이 없으면 만든다).
%
%   좌표 규약 (과목 공통) — NED. 북이 x_n, 동이 y_n, psi 는 북에서 시계방향 +.
%   월드(가제보 ENU) 좌표와의 관계 :  x_n = y_world(북),  y_n = x_world(동)
%   아래 지점표는 요구조건 문서 3 장의 값을 [북 동] 으로 옮겨 적은 것이다.

here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here, 'simulink'), fullfile(here, 'tools'));

%% 1. 시간
Ts      = 0.05;          % 제어·통신 주기 [s] (20 Hz — GPS 가 약 20 Hz)
T_end   = 900;           % 최대 실행 시간 [s] (규정 제한시간 15 분)
T_wait  = 3.0;           % 센서가 들어온 뒤 출발까지 기다리는 시간 [s]
%  음성 명령 (voice.sh → /tp/cmd/run  Vector3 x = 1 출발·재개, 2 정지)
%    정지 : 어느 구간이든 그 자리 · 그 선수각으로 위치유지, 임무 시계도 멈춤.  재개 : 멈춘 상태에서 이어 감
if ~exist('START_MODE', 'var'), START_MODE = 0; end   % 0 = T_wait 뒤 바로 출발, 1 = "출발" 명령을 기다림

%% 2. 월드 원점 (요구조건 7-6 절)
lat0 = 35.1862095;   lon0 = 128.5665903;
d_gps = 0.85;            % GPS 안테나가 선체 중심 뒤로 [m]

%% 3. 코스 지점표 — [북 동] [m]
GATE_NE = [-26.0  0.0;   % 항로추종 게이트 중심 6 쌍 (빨강 = 동, 초록 = 서)
           -20.5  2.6;
           -15.0  2.6;
            -9.5  0.0;
            -4.0 -2.6;
             1.5 -2.6];
WP1_NE  = [10.0   0.0];  % 위치유지 1 부표 (판정 : 이 점에서 5 m 안)
WP2_NE  = [-14.0 -20.0]; % 위치유지 2 부표
%  실제로 서는 자리 — 부표 바로 위에 서면 선체가 부표를 민다 (2026-12-03 첫 시행에서 WP2 부표에 걸림)
%  부표에서 3 m 떨어진 자리에 선다. 다음 구간으로 가는 길이 부표를 가로지르지 않는 쪽으로 잡았다
WP1_HOLD = WP1_NE + [-3.0 0];    % 부표 남쪽 3 m — 게이트에서 곧장 들어와 부표 옆을 스치지 않는다
%   (12-03 2차 시행 : 동쪽 3 m 에 서려다 부표 2.5 m 옆을 스치며 쌍동선 두 선체 사이에 부표가 끼었다)
WP2_HOLD = WP2_NE + [0 -3.0];    % 부표 서쪽 3 m — 장애물 진입구(서쪽)에 가깝다
WP2_VIA  = [-4.0 -24.0];        % 노랑 부표에서 WP2 로 갈 때 장애물 구간 북동 모서리(북 -8 · 동 -30)를 비켜 가는 경유점
%   (12-03 3차 시행 : 노랑에서 곧장 가다 경계 모서리에 걸림)
%  도킹 — 베이 중심 동 -8.6 · 0 · +8.6, 입구 북 22.5, 뒷벽 안쪽 북 29.5
BAY_E      = [-8.6 0.0 8.6];      % 서 · 가운데 · 동
DOCK_LOOK  = [18.0 0.0];          % 표식을 보는 자리 (북향, 표식까지 약 11.5 m)
%   (12-16 : 13.5 m 에서는 선체가 WP1 부표(북 10)에 닿아 선수가 서쪽으로 틀어지고 동쪽 표식이 화면 밖으로 나감 → 4.5 m 앞으로. 16 · 17 · 18 m 모두 세 표식 판독 · 정답 베이)
DOCK_VIA   = [10.0 6.0];          % WP1 에서 표식 자리로 갈 때 부표(10, 0)를 동쪽으로 6 m 비켜 가는 경유점
DOCK_STAGE_N = 17.0;              % 옆걸음 시작 북 위치 (입구 5.5 m 앞)
DOCK_IN_N    = 26.0;              % 베이 안 정지 북 위치 (입구에서 3.5 m 안)
DOCK_PSI     = -pi/2;             % 옆걸음 중 선수각 — 서향. 우현(+v)이 북쪽이 된다
DOCK_HOLD_T  = 5.0;               % 베이 안 정지 유지 [s]
DOCK_EXIT    = [17.0 -17.0];      % 도크를 나와 서쪽으로 빠지는 점 — 도크 남서 모서리(북 22.5 · 동 -13.2)를 비켜 간다
%  지정 표식 (경기 당일 바뀜). 색 1 빨강 2 초록 3 파랑 4 주황 5 노랑 / 모양 1 삼각형 2 원형 3 네모
DOCK_TARGET_COLOR = 1;            % 빨강
DOCK_TARGET_SHAPE = 1;            % 삼각형
%  탐색 부표 — [북 동 색]  색 번호는 표식과 같은 약속 (1 빨강 2 초록 5 노랑). 이 차례로 돈다
SEARCH_NEC = [28.0 -31.0 1;
              23.0 -57.0 2;
               7.0 -42.0 5];
SEARCH_R     = 5.0;               % 선회 반경 [m]
SEARCH_LOOK  = 11.0;              % 색을 확인하는 거리 [m]
SEARCH_ANGLE = 2*pi + 0.35;       % 이만큼 돌면 1 회전 완료 [rad]
ORBIT_CLR    = 4.0;               % 선회를 끝낼 때 다음 목표까지 직선이 이 부표를 비켜 갈 거리 [m] (Stateflow orbit_exit)
%  부표 위치를 모르고 찾는 방식 (buoy_fusion_node.py 가 카메라·라이다로 위치를 낸다)
SEARCH_MODE  = 1;                 % 0 = 위 SEARCH_NEC 좌표 사용, 1 = 구역만 알고 퓨전으로 찾음
SEARCH_AREA  = [0 34 -64 -22];    % 탐색 구역 [북최소 북최대 동최소 동최대] — 이 밖의 색 물체는 버린다
SEARCH_SCAN  = [18 -43;           % 제자리 한 바퀴 훑는 관측 지점 [북 동] — 첫째에서 못 찾은 색이 있으면 다음 지점
                28 -50];
SEARCH_SPIN  = deg2rad(15);       % 훑을 때 선회 속도 [rad/s]
%  대화 명령 (mission_chat.py — LLM 과 대화해 도킹 베이 · 돌 부표를 정한다)
%    /tp/cmd/dock   Vector3  x = 베이 번호 1 서 2 가운데 3 동 (0 = 표식으로),  y = 표식 색,  z = 표식 모양
%    /tp/cmd/loiter Vector3  x = 돌 부표 비트 (1 빨강 2 초록 4 노랑),  y = 시계방향 비트,  z = 1 (유효)
CMD_MODE     = 1;                 % 0 = 명령 안 기다리고 위 설정대로, 1 = 명령을 기다림
CMD_WAIT     = 60;                % 명령을 이만큼 기다리고 없으면 위 설정대로 [s]
%  장애물 구간 — 미리 짠 경로 없이 최종점만 준다 (사용자 지시 2026-12-03).
%    진입 게이트(동 -30 · 빨강 북 -10 · 초록 북 -20)를 지나 구간 안 2 m 까지는 접근 모드,
%    그 뒤로는 대회 아크뱅크 회피 노드(arc_avoidance.py)가 라이다만 보고 종료 게이트 중심으로 간다.
OBS_ENTRY = [-15.0 -32.0];      % 진입 게이트 안쪽 2 m (구간 안)
OBS_GOAL  = [-39.0 -70.0];      % 최종점 — 종료 게이트 중심 (빨강 북 -34 · 초록 북 -44)
GOAL_END  = [-39.0 -76.0];      % 게이트 너머 정지점
GEOFENCE  = [-46 -8 -70 -30];   % 가상경계선 [북최소 북최대 동최소 동최대] (이탈 = 실격)
OBS_DETOUR = 0;                 % 1 = 막히면 ObsDetour 임시 목표, 0 = 시작·끝만 (아크 노드 지평 12 s 로 해결 시도, E10)

%% 4. 유도 (Guidance)
U_CRUISE = 1.7;          % 순항 속도 [m/s]
U_GATE   = 1.3;          % 게이트 열 속도
U_OBS    = 0.9;          % 장애물 구간 속도
U_APPR   = 0.6;          % 정지 지점 접근 속도
U_LOITER = 1.2;          % 부표 선회 속도
LOS_LA   = 3.0;          % LOS 앞보기 거리 [m] (12-16 : 5 → 3. 게이트 중심 오차 최대 2.0 → 1.6 m, 부표 최소거리 1.94 → 2.51 m, 1 회 주행)
GATE_CAM_GAIN = 0.3;     % 카메라 게이트 방위를 섞는 비율 (0 = 지도만, 1 = 카메라만)
GATE_CAM_MAX  = deg2rad(15);    % 카메라와 지도가 이보다 어긋나면 카메라를 버린다
K_LOITER = 0.6;          % 선회 벡터장 — 반경 오차 1 m 당 꺾는 각 [rad/m]
%  부표 선회 학습 정책 (rl/ — PPO, 대리 모델에서 학습. Guidance/OrbitPol 블록이 0.2 s 마다 계산)
%    정책이 [선수각 보정, 전후 속도, 횡 속도] 를 내고, 아래 5 장의 PD·PI 와 6 장의 배분이 그대로 추력을 만든다.
%    부표에서 2.8 m 안이나 18 m 밖으로 나가면 그 선회의 남은 부분은 위 벡터장(고전)으로 넘긴다.
if ~exist('ORBIT_CTRL', 'var'), ORBIT_CTRL = 1; end   % 1 = 학습 정책, 0 = 벡터장(고전)
ORBIT_W = load(fullfile(here, 'simulink', 'orbit_policy.mat'), 'w');  ORBIT_W = ORBIT_W.w;   % rl/export_policy.py
%  위치 바깥고리 (위치 오차 → 속도 명령)
KP_POS   = 0.35;         % [1/s]
V_POS_MAX  = 0.5;        % 위치유지 중 최대 속도 [m/s]
V_SWAY_MAX = 0.45;       % 옆걸음 최대 횡속도 [m/s] (B3 기준 0.3 초과)
U_SWAY_MAX = 0.15;       % 옆걸음 중 전후 속도 한계 (B3 기준 0.25 이하)
HOLD_R     = 1.5;        % 서는 자리(WP*_HOLD)에서 이 안이면 '들어옴' [m] — 부표까지는 4.5 m 이내
HOLD_U     = 0.15;       % 정지로 볼 속력 [m/s] (1 초 평균)
HOLD_T     = 6.0;        % 정지 유지 시간 [s] (규정 5 s — 여유)
APPR_R     = 3.0;        % 접근 → 위치유지로 넘기는 반경 [m] (선회 반경보다 커야 목표점을 맴돌지 않는다)
OBS_SLOW_D = [2.5 6.0];  % 라이다 최근접 거리가 이 사이면 속도를 줄인다 [m]
GEO_MARGIN = 2.0;        % 장애물 구간에서 가상경계선 안쪽 이만큼을 넘는 방향은 Simulink 가 경계 안으로 꺾는다 [m]

%% 5. 제어 (Control) — 대회 모델(kaboat2026)의 선수각 PD · 속도 PI 구조
%   선수각  N = HEADING_P*wrap(psi_ref - psi) - HEADING_D*r
%   전후    X = 저항 앞먹임 + P*e_u + I*int(e_u)   (back-calculation 안티와인드업)
%   횡      Y = 저항 앞먹임 + P*e_v + I*int(e_v)
HEADING_P = 900;   HEADING_D = 700;   % 12-03 4차 시행 후 두 배 (선수각 RMS 19.9 deg) — 감쇠비 ≈ (Nr + D)/(2 sqrt(P Izz)) ≈ 1
SURGE_P = 350;     SURGE_I = 60;    SURGE_KAW = 1/350;
SWAY_P  = 300;     SWAY_I  = 50;    SWAY_KAW  = 1/300;
%   선체 저항 계수 (6 주차 W06_setup.m 과 같은 값) — 앞먹임용
Xu = 100;  Xuu = 150;  Yv = 100;  Yvv = 100;

%% 6. 추력 배분 (Allocation) — 6 주차 배분식
half_beam = 1.027135;    % 선미 좌우 추진기 반폭 [m]
l_bow     = 0.75;        % 선수추진기 앞 거리 [m]
F_max     = 800;         % 선미 추진기 한계 [N] (플러그인 한계 2353 N)
F_bow_max = 400;         % 선수추진기 한계 [N]
alloc_prm = [half_beam; l_bow; F_max; F_bow_max];

%% 6-1. 블록에 넘기는 묶음 (순서가 곧 계약 — Guid · Ctrl 함수 머리와 같다)
gprm = [U_CRUISE U_GATE U_OBS U_APPR U_LOITER LOS_LA GATE_CAM_GAIN GATE_CAM_MAX K_LOITER ...
        KP_POS V_POS_MAX V_SWAY_MAX U_SWAY_MAX OBS_SLOW_D(1) OBS_SLOW_D(2) SEARCH_R ...
        GEOFENCE GEO_MARGIN]';
cprm = [HEADING_P HEADING_D SURGE_P SURGE_I SURGE_KAW SWAY_P SWAY_I SWAY_KAW ...
        Xu Xuu Yv Yvv Ts F_max F_bow_max]';

%% 7. GCS · 플롯
animate       = 1;       % 1 = GCS 창을 띄운다
if strcmp(getenv('TP_NO_GCS'), '1'), animate = 0; end   % 자동 시험(tools/run_trial)용
animate_every = 0.5;     % 다시 그리는 간격 [s]
gcs_window    = 120;     % 오른쪽 그래프의 시간 폭 [s]
gcs_view      = [-60 45 -95 30];   % 지도 범위 [북최소 북최대 동최소 동최대]
basemap_name  = 'satellite';

%% 8. ROS
ros_domain_id = '7';     % run_all.sh 와 같아야 한다

%% 9. 모델이 없으면 만든다 (명령창에서 setup 을 친 경우)
if ~exist(fullfile(here, 'simulink', 'TP_auto.slx'), 'file') && ...
   isempty(getappdata(0, 'TP_building'))
    fprintf('[setup] simulink/TP_auto.slx 가 없어 만든다 (build_tp_auto)\n');
    build_tp_auto();
end
