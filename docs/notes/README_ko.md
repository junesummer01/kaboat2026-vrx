# KABOAT 종합임무 자율운항 — 해양누리공원 VRX (자율운항 캡스톤디자인 텀프로젝트)

WAM-V(선미 2 + 선수 1 추진기)가 출발선에서 종료 게이트까지 일곱 구간을 한 번에 자율로 돈다.
판단·유도·제어·추력배분은 **Simulink + Stateflow 차트 하나**, 인지는 **ROS 2 파이썬**이다.
기준 문서: 강의 저장소 `60-텀프로젝트/텀프로젝트_요구조건.md`.

## 구성

```
run_all.sh / stop.sh          WSL — 월드·배·인지 노드 띄우기 / 끄기
setup.m                       MATLAB — 모든 설정값 (코스 지점표 · 게인 · ROS 도메인)
simulink/
  build_tp_auto.m             TP_auto.slx 를 처음부터 만드는 스크립트 (모델은 손으로 고치지 않는다)
  TP_auto.slx                 자율운항 모델
  tp_auto_init.m / _stop.m    InitFcn(도메인·토픽 확인·RTF 페이싱·GCS) / StopFcn(추력 0·기록·요약)
  gcs_auto.m                  위성지도 GCS + 실시간 제어 플롯 넷 (+ RMS)
  tp_summary.m, gcs_tags.m    주행 요약 · 기록 열 순서
ros2/tp_perception/           인지 노드 (cloud_node · camera_node · release_node · viz_node · arc_avoidance) — README 참고
sim/                          월드(haeyangnuri.sdf) · 런치 · 배 xacro · Rviz2 설정 (강의 제공본 사본)
tools/                        run_trial.m (자동 시행) · plot_run.m (기록 그림)
docs/                         Simulink 화면 캡처 · 대표 시행 기록
```

## 설치 (한 번)

- Windows 11 + WSL2 Ubuntu 22.04, ROS 2 Humble, Gazebo Garden
- VRX `humble` 브랜치를 `~/vrx_ws` 에 빌드 (강의 `30-환경/WSL-VRX-환경구축.md` 5 장). 다른 자리면 `VRX_WS=/경로`
- Windows MATLAB R2024b + Simulink · Stateflow · ROS Toolbox
- 이 저장소를 받는다 — WSL 에서도, Windows 에서도 같은 폴더를 쓴다 (예: `C:\...\repo` = `/mnt/c/.../repo`)

## 실행

| 값 | WSL | MATLAB |
|---|---|---|
| `ROS_DOMAIN_ID` | **7** (`run_all.sh` 기본값) | `setup.m` 의 `ros_domain_id = '7'` |
| `GZ_PARTITION` | **hy1** (`run_all.sh` 기본값) | 필요 없음 |

1. WSL 터미널 — 월드 · 배 · Rviz2 · 인지 노드
   ```bash
   bash run_all.sh
   ```
   `준비 완료` 가 찍히면 다음으로. Rviz2 는 Fixed Frame `world` 로 코스 위의 배와 미션 상태(`/tp/viz`)를 보인다. 배는 묶여 있다가 Simulink 가 첫 추력을 내는 순간 풀린다.
2. Windows MATLAB — 저장소 폴더에서
   ```matlab
   setup
   open_system('simulink/TP_auto')     % → Run
   ```
   InitFcn 이 토픽을 확인하고 RTF 를 4 초 재어 페이싱을 맞춘 뒤 GCS 창을 띄운다.
   완주(Done) 10 초 뒤 스스로 멈추고, 추력 0 · 기록 저장 · 요약 출력.
3. 끝낼 때 — WSL 에서 `Ctrl+C` 또는 `bash stop.sh` (gz sim 이 남으면 메모리를 끝없이 먹는다)

자동 시행(GCS 없이, 반복 시험용): MATLAB 에서 `S = run_trial(900, 0);  plot_run;`

> 주의: `tp_auto_init` 은 MATLAB 의 ROS 네트워크 프로필 DomainID 를 7 로 바꾼다 (MATLAB 전체 설정).
> Simulink ROS 2 블록은 환경변수가 아니라 이 프로필을 보기 때문이다.

## 결과 확인

- 명령창 요약 — 상태 전이 시각(임무 사슬 순서) · WP1/WP2 위치유지 판정 · 옆걸음 도킹 기준 · RMS
- `logs/run_<시각>.mat` (전 신호), `logs/run_<시각>_transitions.csv` (Stateflow 상태 전이 로그)
- `plot_run` → `logs/run_<시각>_track.png` (코스 위 항적), `_plots.png` (명령 대비 실제)

## 시스템 — 무엇이 어디서 도는가

| 자리 | 하는 일 |
|---|---|
| WSL 가제보 | 월드 `haeyangnuri`, WAM-V(3 추진기 · 3D 라이다 · 카메라 · GPS · IMU) |
| WSL `cloud_node` | 점군 수평 보정 → 수면(0.3 m 이하)·자기 선체 제거 → 앞쪽 최근접 거리 |
| WSL `camera_node` | 게이트 쌍 중심 방위 · 탐색 부표 색 · 도크 표식 셋의 색·모양(다수결). 표식은 배 자세로 예상 방위를 계산해 베이에 배정 |
| WSL `arc_avoidance` | 대회(KABOAT2026) 아크뱅크 충돌회피 노드 원본 사본(수정 없음)을 VRX 토픽에 잇는 어댑터. 장애물 모드에서만 켜지며 최종점 하나만 받아 `/vfh/command`(속도, 절대 선수각)를 낸다 |
| WSL `viz_node` | Rviz2 마커 — 코스 지도, Stateflow 상태 이름 · 구간, 목표점과 따라가는 직선, 선수각 명령, 고른 베이, 항적 (보기 전용) |
| MATLAB `Navigation` | GPS 위경도 → 북·동 [m], 오도메트리 → 선수각·속도 (ENU → NED) |
| MATLAB `Perception` | 인지 토픽 넷과 `/vfh/command` 를 받아 0.6 s 넘게 끊기면 "못 봄" 처리 |
| MATLAB `Mission` | **Stateflow 차트 하나** — 23 상태가 일곱 구간을 차례로 돌린다. 베이 선택(`pick_bay`)도 차트 안 |
| MATLAB `Guidance` | 모드별 유도 — LOS(게이트), 아크뱅크 지령 추종 + 가상경계선 가드(장애물), 접근, 위치유지, 옆걸음, 부표 선회 벡터장 |
| MATLAB `Control` | 선수각 PD · 전후속도 PI · 횡속도 PI (대회 kaboat2026 모델의 HEADING_P/D · SURGE_VEL PID 구조) |
| MATLAB `MissionPub` | `/tp/mission/state` · `/tp/mission/target` 발행 (Rviz2 마커용) |
| MATLAB `Allocation` | 선수각 우선 3 추진기 배분 (6 주차 배분식) → `/wamv/thrusters/{left,right,bow}/thrust` |

## 구간별 방식

| 구간 | 방식 |
|---|---|
| 1 항로추종 | 게이트 중심을 잇는 직선을 LOS 로 따라감. 카메라 게이트 방위를 30 % 섞음(지도와 15° 넘게 어긋나면 버림). 게이트 북 좌표를 지나면 다음 게이트 |
| 2·5 위치유지 | 부표에서 3 m 떨어진 자리에 섬(부표 위에 서면 쌍동선 사이에 걸린다). 위치 바깥고리 → 전후·횡 속도 PI, 선수각 유지. 1.5 m 안 · 0.15 m/s 이하 6 s 유지 후 다음 구간 |
| 3 도킹 | 도크 남쪽 13.5 m(북향)에서 표식 판독 → `pick_bay` 가 지정 색·모양 베이 선택 → 그 베이 앞 5.5 m 에서 **서향**으로 선 뒤 우현 옆걸음(선수각 유지, 전후 ±0.15 m/s 제한)으로 진입 → 5 s 정지 → 옆걸음으로 나와 서쪽 경유점 |
| 4 탐색 | 부표 11 m 앞에서 카메라로 색 확인 → 빨강·초록 시계 / 노랑 반시계 방향으로 반경 5 m 벡터장 선회, 누적각 2π+0.35 rad 에서 다음 부표 |
| 6 장애물회피 | **미리 정한 경로 없음.** 진입 게이트를 지나면 최종점(종료 게이트 중심 `OBS_GOAL`) 하나만 대회 아크뱅크 노드에 준다. 노드가 라이다로 원호 후보 21 개의 충돌 여부·여유를 매 주기 평가해 선수각·속도를 고르고, Simulink 가 추종. 가상경계선(경계 로프)은 높이 컷에 걸러져 안 보이므로 어댑터가 로프 위 가상 점을 점군에 덧붙인다. 22 m 벽이 만드는 오목한 구석(국소 최소)은 Stateflow `ObsDetour` 가 푼다 — 최종점 쪽이 막힌 채 경계 4 m 안에 몰리거나 20 s 진척이 없으면 최종점 방향의 수직 방향(경계 안에서 더 멀리 갈 수 있는 쪽)으로 임시 목표를 주고, 최종점 쪽이 열리고 우회 시작 때보다 가까워지면 최종점으로 돌아간다 (Bug-2 식). Simulink 가드가 경계 1 m 안·밖이면 안쪽으로 돌린다 **(12-07 갱신)** 아크 예측을 5 s(4.5 m) → 12 s(10.8 m)로 늘린 뒤로는 구석에 들어가기 전에 그 방향 원호가 버려져 `ObsDetour` 없이 통과한다(E10–E12). 기본은 `OBS_DETOUR = 0` |
| 7 종료 게이트 | 경로 마지막 두 점 — 게이트 중심과 그 너머 6 m |

## 바꿀 수 있는 값

모두 `setup.m` 에 있다. 경기 당일 지정 표식은 `DOCK_TARGET_COLOR` · `DOCK_TARGET_SHAPE` (색 1 빨강 2 초록 3 파랑 4 주황 5 노랑 / 모양 1 삼각형 2 원형 3 네모).
