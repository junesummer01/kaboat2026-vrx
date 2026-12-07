# tp_perception — ROS 2 인지 노드

판단·유도·제어는 하지 않는다. "무엇이 어디에 보이는가"만 토픽으로 내고, 결정은 Simulink(Stateflow)가 한다.
`run_all.sh`가 네 노드를 띄운다. 빌드(colcon)가 필요 없는 단일 파이썬 파일들이다.

| 노드 | 입력 | 출력 | 내용 |
|---|---|---|---|
| `cloud_node.py` | 라이다 점군, IMU | `/tp/points_filtered` (PointCloud2), `/tp/obstacle` (Vector3) | IMU 롤·피치로 점군을 수평으로 돌린 뒤 수면 위 0.3 m 이하와 자기 선체를 걷어 냄. 앞쪽 ±50° 최근접 거리·방위 |
| `camera_node.py` | 전방 카메라, camera_info | `/tp/gate`, `/tp/search` (Vector3), `/tp/placard` (Twist), `/tp/camera_debug` (Image) | 적·녹 게이트 쌍의 중심 방위, 탐색 부표의 색, 도크 표식 셋의 색·모양 (최근 40 장 다수결) |
| `viz_node.py` | 오도메트리, `/tp/mission/*`, `/tp/obstacle`, `setup.m` | TF `world → wamv/wamv/base_link`, `/tp/viz` (MarkerArray) | Rviz2 에 코스 · 미션 상태 · 목표점 · 선수각 명령 · 고른 베이 · 항적 표시 (보기 전용) |
| `release_node.py` | 추진기 토픽 | — | Simulink가 처음 추력을 낼 때 `/vrx/release`를 한 번 부름 |

## 토픽 약속

| 토픽 | x | y | z |
|---|---|---|---|
| `/tp/gate` | 1 = 쌍을 찾음 | 게이트 중심 상대방위 [deg], 우현 + | 두 부표 사이 화면 거리 [px] |
| `/tp/search` | 색 번호 (0 없음 · 1 빨강 · 2 초록 · 5 노랑) | 상대방위 [deg] | 면적 [px] |
| `/tp/obstacle` | 1 = 앞쪽에 점 있음 | 최근접 거리 [m] | 그 방위 [deg] |
| `/tp/placard` | linear = 서·가운데·동 베이 표식의 색 번호 | angular = 같은 차례의 모양 (1 삼각 · 2 원 · 3 네모) | 0 = 아직 모름 |

색 번호는 `setup.m`의 `DOCK_TARGET_COLOR`와 같은 약속이다 (1 빨강 · 2 초록 · 3 파랑 · 4 주황 · 5 노랑).

## 출처

- 색 문턱값과 덩어리 찾기는 강의 제공 `TP_vrx_lite/tp_percep.py`에서 가져왔다
- 모양 판정에는 원형도(4πA/P²)를 더했다. 17 m에서 네모를 원으로 읽던 문제 때문이다
- 수면 필터 기준(0.3 m)과 수평 보정은 2026-12-03 실측 근거가 `cloud_node.py` 머리말에 있다
