# 통합 셀 시험 명령 (복붙용)

Isaac은 Isaac PC(10.10.0.2), AMR 쪽은 이 PC(10.10.0.4)에서 따로 띄운다. 주문은 사람이 직접 넣는다(자동 주문 없음).
ROS 도메인은 103이다(바꾸려면 `services/set_domain.sh <번호>`).

## 1. Isaac PC (10.10.0.2) — Isaac 띄우기
```bash
cd ~/cn7_build_claude2
git pull --rebase --autostash origin main
isaac/run.sh --build --gui --play
```
Play까지 올라온 것(FPS 로그)을 확인한 뒤 2번을 실행한다.

## 2. 이 PC (10.10.0.4) — AMR 쪽 노드만 띄우기(주문 대기)
```bash
cd ~/project/cn7-map
services/amr/run_cycle.sh --nodes-only --wait
```
`주문 대기 중 (/cell/order)`가 나오면 준비 끝이다. 끝내려면 Ctrl+C.
`--wait`를 빼면 기본 주문 CN7-001이 자동으로 나가니 반드시 붙인다.

## 3. 이 PC, 새 터미널 — 주문 넣기
```bash
cd ~/project/cn7-map
ros_set
export ROS_DOMAIN_ID=103
python3 services/amr/cell_order.py CN7-001
```
같은 번호를 다시 보내도 입고/출고 칸이 비어 있으면 받는다. 한 번에 최대 3건.

## 상태 확인
```bash
ros_set; export ROS_DOMAIN_ID=103
ros2 action list | grep -E "cell/order|amr_task"
ros2 topic list | grep tire_inspection
```

## 시험 후 정리
```bash
# 2번 터미널에서 Ctrl+C (AMR 노드 종료)
# Isaac은 창을 닫고, 다음 시험은 1번부터 다시(주문이 실패·취소되면 셀을 재시작해야 한다)
```
