# 통합 셀 시험 명령 (복붙용)

Isaac은 Isaac PC(10.10.0.2), AGV 쪽은 이 PC(10.10.0.4)에서 따로 띄운다.
ROS 도메인은 103이다(바꾸려면 `services/set_domain.sh <번호>`).

## 1. Isaac PC (10.10.0.2) — Isaac 띄우기
```bash
cd ~/cobot3_ws/map            # 저장소 폴더(다른 PC는 받은 폴더, 처음 한 번 bash setup.sh)
git pull --rebase --autostash origin main
isaac/run.sh --build --gui --play
```
Play까지 올라온 것(FPS 로그)을 확인한 뒤 2번을 실행한다.

## 2. 이 PC (10.10.0.4) — AGV 쪽 노드만 띄우기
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

## 노드 하나씩 띄우기

`run_cycle.sh`는 아래를 순서대로 띄우는 묶음이다. 노드를 하나씩 보거나 다시 켤 때는 터미널마다 하나씩 띄운다(저장소 폴더에서).
모든 터미널은 같은 도메인(`export CN7_ROS_DOMAIN=103 ROS_DOMAIN_ID=103`). Isaac은 `isaac/run.sh`가 내장 ROS를 준비하고, 나머지는 시스템 ROS 2 Jazzy(`ros_set`) 터미널에서 venv를 끄고(`deactivate`) 띄운다.

| 순서 | 노드 | 명령 |
|---|---|---|
| 1 | 셀 (Isaac) | `isaac/run.sh --build --gui --play` |
| 2 | AGV 위치 추정 (지도·AMCL) | `source services/amr/ws/install/setup.bash && ros2 launch services/amr/launch/localization.launch.py namespace:=amr_1` |
| 3 | AGV 미션 | `python3 services/amr/mission.py --ros-args -r __ns:=/amr_1 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true` |
| 3 | 셀 시퀀서 | `isaac/tools/cell_sequencer.sh` |
| 4 | 작업 보내기 (차 한 대) | `python3 services/amr/amr_task.py auto --in-slot 1` |
| 언제든 | 장착·체결 비전 | `services/vision/vision_service/run_vision.sh` |
| 언제든 | 타이어 판별 | `services/vision/tire_judge/run_judge.sh` |
| 언제든 | 수집기 · 관제 화면 | `services/collectors/run_collector.sh` · `services/control_tower/run_tower.sh` |

- 2번은 메시지 패키지(`services/amr/ws`)가 빌드돼 있어야 한다. 처음이면 `run_cycle.sh`를 한 번 돌리면 `colcon build`한다.
- 비전·판별은 셀보다 먼저 떠 있어도 된다. 판별이 없으면 첫 차 배출 전 장착 집기가 막힌다.
- 관제 PC는 pm2가 비전·판별·수집기·관제를 따로 관리한다(`pm2 restart tire-judge`처럼 하나만 다시 켬).

## 상태 확인
```bash
ros_set; export ROS_DOMAIN_ID=103
ros2 action list | grep -E "amr_task"
ros2 topic list | grep tire_inspection
```

## 시험 후 정리
```bash
# 2번 터미널에서 Ctrl+C (AGV 노드 종료)
# Isaac은 창을 닫고, 다음 시험은 1번부터 다시
```
