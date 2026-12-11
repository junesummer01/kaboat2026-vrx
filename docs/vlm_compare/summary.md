# 도킹 표식 판정 — OpenCV 규칙 vs VLM

- 사진 32 자리 (표식 배치 4 가지 × 배 자리 8 곳), 자리마다 같은 사진으로 비교
- OpenCV 는 `camera_node.py` 의 판정 함수를 그대로 씀 (배 자세를 앎). VLM 은 사진만 봄
- 표식 정확도 = 화면 안 표식 중 색·모양이 둘 다 맞은 비율. 잘못 = 틀린 답을 냄. 모름 = 답하지 않음
- 베이 선택 = 배치의 표식 셋을 하나씩 목표로 줬을 때 그 베이를 고른 비율. 잘못 고른 베이는 A4 점수를 잃음

## 전체

| 방식 | 표식 정답 | 표식 잘못 | 표식 모름 | 화면 밖을 지어냄 | 베이 정답 | 베이 잘못 (위험) | 못 고름 | 사진당 시간 |
|---|---|---|---|---|---|---|---|---|
| OpenCV 한 장 | 47/72 (65 %) | 0 | 25 | 0 | 49/96 (51 %) | 0 | 47 | 즉시 |
| OpenCV 투표 (15 장) | 49/72 (68 %) | 0 | 23 | 0 | 50/96 (52 %) | 0 | 46 | 즉시 |
| VLM 베이까지 판정 (한 장) | 53/72 (74 %) | 1 | 18 | 12 | 56/96 (58 %) | 13 | 27 | 5.0 s |
| VLM 읽기 + 자세로 배정 (한 장) | 72/72 (100 %) | 0 | 0 | 0 | 72/96 (75 %) | 0 | 24 | 2.4 s |

## 배 자리별 표식 정확도

| 자리 | OpenCV 한 장 | OpenCV 투표 (15 장) | VLM 베이까지 판정 (한 장) | VLM 읽기 + 자세로 배정 (한 장) |
|---|---|---|---|---|
| 표식 보는 자리 (16 m) | 10/12 (잘못 0) | 10/12 (잘못 0) | 12/12 (잘못 0) | 12/12 (잘못 0) |
| 가까움 (11 m) | 4/4 (잘못 0) | 4/4 (잘못 0) | 4/4 (잘못 0) | 4/4 (잘못 0) |
| 멂 (25 m) | 0/12 (잘못 0) | 0/12 (잘못 0) | 12/12 (잘못 0) | 12/12 (잘못 0) |
| 서쪽으로 비켜 섬 | 8/8 (잘못 0) | 8/8 (잘못 0) | 5/8 (잘못 0) | 8/8 (잘못 0) |
| 동쪽으로 비켜 섬 | 8/8 (잘못 0) | 8/8 (잘못 0) | 4/8 (잘못 0) | 8/8 (잘못 0) |
| 선수 오른쪽 18° | 7/8 (잘못 0) | 8/8 (잘못 0) | 1/8 (잘못 1) | 8/8 (잘못 0) |
| 선수 왼쪽 18° | 6/8 (잘못 0) | 7/8 (잘못 0) | 3/8 (잘못 0) | 8/8 (잘못 0) |
| 멂 · 서쪽 · 비스듬히 (23 m) | 4/12 (잘못 0) | 4/12 (잘못 0) | 12/12 (잘못 0) | 12/12 (잘못 0) |

## 배치별 베이 선택

| 배치 (서 / 가운데 / 동) | OpenCV 한 장 | OpenCV 투표 (15 장) | VLM 베이까지 판정 (한 장) | VLM 읽기 + 자세로 배정 (한 장) |
|---|---|---|---|---|
| A0 blue square / green circle / red triangle | 11/24 (잘못 0) | 11/24 (잘못 0) | 14/24 (잘못 2) | 18/24 (잘못 0) |
| A1 red circle / yellow triangle / green square | 13/24 (잘못 0) | 13/24 (잘못 0) | 14/24 (잘못 5) | 18/24 (잘못 0) |
| A2 orange triangle / blue circle / red square | 13/24 (잘못 0) | 14/24 (잘못 0) | 14/24 (잘못 3) | 18/24 (잘못 0) |
| A3 yellow circle / orange square / blue triangle | 12/24 (잘못 0) | 12/24 (잘못 0) | 14/24 (잘못 3) | 18/24 (잘못 0) |

## 틀린 사례

- A0 · 동쪽으로 비켜 섬 · VLM 베이까지 판정 (한 장) : 답 `green circle / ? / red triangle` / 정답 `blue square / green circle / red triangle` (화면 안 -oo)
- A0 · 선수 오른쪽 18° · VLM 베이까지 판정 (한 장) : 답 `green circle / ? / red triangle` / 정답 `blue square / green circle / red triangle` (화면 안 -oo)
- A1 · 서쪽으로 비켜 섬 · VLM 베이까지 판정 (한 장) : 답 `red circle / ? / yellow triangle` / 정답 `red circle / yellow triangle / green square` (화면 안 oo-)
- A1 · 동쪽으로 비켜 섬 · VLM 베이까지 판정 (한 장) : 답 `yellow triangle / ? / green square` / 정답 `red circle / yellow triangle / green square` (화면 안 -oo)
- A1 · 선수 오른쪽 18° · VLM 베이까지 판정 (한 장) : 답 `yellow triangle / green square / ?` / 정답 `red circle / yellow triangle / green square` (화면 안 -oo)
- A1 · 선수 왼쪽 18° · VLM 베이까지 판정 (한 장) : 답 `red circle / ? / yellow triangle` / 정답 `red circle / yellow triangle / green square` (화면 안 oo-)
- A2 · 서쪽으로 비켜 섬 · VLM 베이까지 판정 (한 장) : 답 `orange triangle / ? / blue circle` / 정답 `orange triangle / blue circle / red square` (화면 안 oo-)
- A2 · 동쪽으로 비켜 섬 · VLM 베이까지 판정 (한 장) : 답 `blue circle / ? / red square` / 정답 `orange triangle / blue circle / red square` (화면 안 -oo)
- A2 · 선수 왼쪽 18° · VLM 베이까지 판정 (한 장) : 답 `orange triangle / ? / blue circle` / 정답 `orange triangle / blue circle / red square` (화면 안 oo-)
- A3 · 서쪽으로 비켜 섬 · VLM 베이까지 판정 (한 장) : 답 `yellow circle / ? / orange square` / 정답 `yellow circle / orange square / blue triangle` (화면 안 oo-)
- A3 · 동쪽으로 비켜 섬 · VLM 베이까지 판정 (한 장) : 답 `orange square / ? / blue triangle` / 정답 `yellow circle / orange square / blue triangle` (화면 안 -oo)
- A3 · 선수 왼쪽 18° · VLM 베이까지 판정 (한 장) : 답 `yellow circle / ? / orange square` / 정답 `yellow circle / orange square / blue triangle` (화면 안 oo-)
