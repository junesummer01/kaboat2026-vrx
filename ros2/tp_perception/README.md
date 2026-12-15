# tp_perception — ROS 2 인지 노드

판단·유도·제어는 하지 않는다. "무엇이 어디에 보이는가"만 토픽으로 내고, 결정은 Simulink(Stateflow)가 한다.
`run_all.sh`가 인지 노드들을 띄우고, 대화창 `mission_chat.py`는 `chat.sh`로, 음성 노드 `voice_cmd.py`는 `voice.sh`로 따로 띄운다. 빌드(colcon)가 필요 없는 단일 파이썬 파일들이다.

| 노드 | 입력 | 출력 | 내용 |
|---|---|---|---|
| `cloud_node.py` | 라이다 점군, IMU | `/tp/points_filtered` (PointCloud2), `/tp/obstacle` (Vector3) | IMU 롤·피치로 점군을 수평으로 돌린 뒤 수면 위 0.3 m 이하와 자기 선체를 걷어 냄. 앞쪽 ±50° 최근접 거리·방위 |
| `camera_node.py` | 전방 카메라, camera_info | `/tp/gate`, `/tp/search` (Vector3), `/tp/placard` (Twist), `/tp/camera_debug` (Image) | 적·녹 게이트 쌍의 중심 방위, 탐색 부표의 색, 도크 표식 셋의 색·모양 (최근 40 장 다수결) |
| `viz_node.py` | 오도메트리, `/tp/mission/*`, `/tp/obstacle`, `setup.m` | TF `world → wamv/wamv/base_link`, `/tp/viz` (MarkerArray) | Rviz2 에 코스 · 미션 상태 · 목표점 · 선수각 명령 · 고른 베이 · 항적 표시 (보기 전용) |
| `release_node.py` | 추진기 토픽 | — | Simulink가 처음 추력을 낼 때 `/vrx/release`를 한 번 부름 |
| `buoy_fusion_node.py` | 카메라, `/tp/points_filtered`, 오도메트리, `setup.m` | `/tp/buoy/red` · `green` · `yellow` (Vector3) | 카메라 색 방위와 라이다 2D 덩어리를 짝지어 탐색 부표 위치를 냄. 탐색 구역(`SEARCH_AREA`) 밖은 버림 |
| `mission_chat.py` | `/tp/mission/state`, `/tp/placard`, `/tp/buoy/*`, 사용자 입력 (`--vision`이면 카메라·오도메트리도) | `/tp/cmd/dock`, `/tp/cmd/loiter` (Vector3, 0.5 s마다 다시 보냄) | LLM(`claude -p`)과 대화해 도킹 베이·돌 부표를 정함. 확인을 받은 뒤에만 보냄. `--vision`이면 표식 보는 자리(DockId)에서 사진 한 장을 VLM으로 읽어 표식으로 정한 목표를 베이 번호로 바꿈 |
| `voice_cmd.py` | 마이크(`--mic`) · 음성 파일 목록(`--play`) · 글자(`--text`), `/tp/mission/state` | `/tp/cmd/run`, `/tp/cmd/dock`, `/tp/cmd/loiter` (Vector3, 0.5 s마다 다시 보냄) | 로컬 Whisper(`stt_worker.py`, 음성 가상환경)로 듣고 `voice_grammar.py` 문법으로 명령을 정함. 확신이 낮거나 반복·긴 말·문법 밖이면 버림. 정지는 바로, 나머지는 "네"를 들은 뒤에만 보냄 |

시험 · 실험용 (주행에는 쓰지 않음)

| 파일 | 내용 |
|---|---|
| `vlm_placard.py` | VLM 표식 읽기 공용 모듈 — 프롬프트, `claude -p` 이미지 호출, 배 자세로 베이 배정, `pick_bay` (`mission_chat --vision`도 씀) |
| `eval_chat.py` | 대화 명령 해석 비교 (LLM vs 낱말 규칙) → `docs/llm_compare/` |
| `grab_frames.py` | 배를 정해진 자리 8 곳으로 옮기며 표식 사진을 모음 (`tools/collect_placards.sh`가 부름) |
| `eval_vision.py` | 표식 판정 비교 (OpenCV `camera_node` vs VLM) → `docs/vlm_compare/` |
| `stt_worker.py` | Whisper 작업자 — 음성 가상환경(`~/capstone_ws/voice_venv`)에서 돌며 표준입출력 JSON 줄로 `voice_cmd`·`eval_voice`와 주고받음 |
| `voice_grammar.py` | 음성 명령 고정 문법과 안전 규칙 (`voice_cmd`·`eval_voice` 공용) |
| `eval_voice.py` | 음성 명령 비교 (키보드 vs Whisper, 안전 규칙 있음·없음) → `docs/voice_compare/` |

## 토픽 약속

| 토픽 | x | y | z |
|---|---|---|---|
| `/tp/gate` | 1 = 쌍을 찾음 | 게이트 중심 상대방위 [deg], 우현 + | 두 부표 사이 화면 거리 [px] |
| `/tp/search` | 색 번호 (0 없음 · 1 빨강 · 2 초록 · 5 노랑) | 상대방위 [deg] | 면적 [px] |
| `/tp/obstacle` | 1 = 앞쪽에 점 있음 | 최근접 거리 [m] | 그 방위 [deg] |
| `/tp/placard` | linear = 서·가운데·동 베이 표식의 색 번호 | angular = 같은 차례의 모양 (1 삼각 · 2 원 · 3 네모) | 0 = 아직 모름 |
| `/tp/buoy/<색>` | 북 [m] | 동 [m] | 짝지은 횟수 (`x = y = 0` = 아직 못 찾음) |
| `/tp/cmd/dock` | 베이 1 서 · 2 가운데 · 3 동 (0 = 표식으로) | 표식 색 번호 | 표식 모양 번호 |
| `/tp/cmd/loiter` | 돌 부표 비트 (1 빨강 · 2 초록 · 4 노랑) | 시계방향 비트 | 1 = 유효 |
| `/tp/cmd/run` | 1 = 출발·재개 · 2 = 정지 (0 = 아직 없음) | — | — |

색 번호는 `setup.m`의 `DOCK_TARGET_COLOR`와 같은 약속이다 (1 빨강 · 2 초록 · 3 파랑 · 4 주황 · 5 노랑).

## 출처

- 색 문턱값과 덩어리 찾기는 강의 제공 `TP_vrx_lite/tp_percep.py`에서 가져왔다
- 모양 판정에는 원형도(4πA/P²)를 더했다. 17 m에서 네모를 원으로 읽던 문제 때문이다
- 수면 필터 기준(0.3 m)과 수평 보정은 2026-12-03 실측 근거가 `cloud_node.py` 머리말에 있다
