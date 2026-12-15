#!/usr/bin/env bash
# stop.sh — 가제보 · 브리지 · Rviz2 · 인지 노드를 모두 끈다 (gz sim 까지 확실히)
#   bash stop.sh          끄고 남은 것을 보여 준다
#   bash stop.sh check    끄지 않고 떠 있는 것만 본다
#   패턴 첫 글자를 [ ] 로 감싼 까닭 — pkill 이 이 셸의 명령줄을 잡지 않게
PAT='[g]z sim|[v]rx_gz|[v]rx_ros|[r]os_gz_bridge|[p]arameter_bridge|[r]uby .*gz|[m]onitor_sim|[h]aeyang.launch.py|[c]loud_node.py|[c]amera_node.py|[r]elease_node.py|[v]iz_node.py|[a]rc_avoidance.py|[b]uoy_fusion_node.py|[m]ission_chat.py|[v]oice_cmd.py|[s]tt_worker.py|[r]viz2'
show() { pgrep -af "$PAT" | grep -v stop.sh | cut -c1-110; }
if [ "$1" = "check" ]; then show; exit 0; fi
n0=$(pgrep -f "$PAT" | wc -l)
[ "$n0" -eq 0 ] && { [ "$1" = quiet ] || echo "떠 있는 것이 없음"; exit 0; }
pkill -TERM -f "$PAT"; sleep 3
pgrep -f "$PAT" > /dev/null && { pkill -KILL -f "$PAT"; sleep 1; }
n2=$(pgrep -f "$PAT" | wc -l)
if [ "$n2" -eq 0 ]; then echo "정리 완료 ($n0 개 끔)"; else echo "남은 것 $n2 개:"; show; exit 1; fi
