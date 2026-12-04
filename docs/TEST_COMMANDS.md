# 통합 셀 시험 명령 (복붙용)

Isaac은 Isaac PC(10.10.0.2), AMR 쪽은 이 PC(10.10.0.4)에서 따로 띄운다.
ROS 도메인은 103이다(바꾸려면 `services/set_domain.sh <번호>`).

## 1. Isaac PC (10.10.0.2) — Isaac 띄우기
```bash
cd ~/cobot3_ws/map            # 저장소 폴더(다른 PC는 받은 폴더, 처음 한 번 bash setup.sh)
git pull --rebase --autostash origin main
isaac/run.sh --build --gui --play
```
Play까지 올라온 것(FPS 로그)을 확인한 뒤 2번을 실행한다.

## 2. 이 PC (10.10.0.4) — AMR 쪽 노드만 띄우기
```bash
cd ~/project/cn7-map
services/amr/run_cycle.sh --nodes-only --wait
```
`action 대기 중`이 나오면 준비 끝이다. 3번 action이 끝나면(`/amr_1/state`가 picked 뒤 charging) 노드를 정리하고 자동 종료한다. 중간에 끊을 때만 Ctrl+C. `--wait`를 빼면 action이 자동으로 나가고 한 사이클 뒤 종료한다.

## 3. 이 PC, 새 터미널 — action 보내기
```bash
cd ~/project/cn7-map
ros_set
export ROS_DOMAIN_ID=103
source services/amr/ws/install/setup.bash
python3 services/amr/amr_task.py auto --in-slot 1
```
차 한 대가 bring → discharge로 진행된다(주문 디스패처 없음, 2026-12-03).

## 상태 확인
```bash
ros_set; export ROS_DOMAIN_ID=103
ros2 action list | grep -E "amr_task"
ros2 topic list | grep tire_inspection
```

## 시험 후 정리
```bash
# 2번 터미널에서 Ctrl+C (AMR 노드 종료)
# Isaac은 창을 닫고, 다음 시험은 1번부터 다시
```
