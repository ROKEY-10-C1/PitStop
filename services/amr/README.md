# amr — AMR을 실제 구조로 구동 (Nav2 위치 추정 + 레인 추종)

2026-12-01. 설계 [2026-12-01-amr-ros-drive-design](../docs/superpowers/specs/2026-12-01-amr-ros-drive-design.md), 계획 [plans/2026-12-01-amr-ros-drive](../docs/superpowers/plans/2026-12-01-amr-ros-drive.md).

```text
AMR k의 이름은 모두 /amr_<k>/ 아래(2026-12-02, common/amr_topics.py). mission·scan_merge·Nav2는 네임스페이스 /amr_<k>에서 돈다.
Isaac                              ── odom, tf(odom→base_link), scan_front_left·rear_right, lift (/amr_<k>/), /clock ──▶
  cell_runtime Amr: cmd_vel 적분(사양 한계·0.5 s 타임아웃), 리프트,       Nav2 map_server + AMCL → TF map→odom
  안전 라이다 감속·정지, B 인터록, docked/undocked로 물리 설비 교대        mission.py: 레인 추종·정밀 도킹·상태 보고
                                   ◀── cmd_vel, lift_cmd, safety_field, state (/amr_<k>/) ──
```

- 경로는 셀 그래프와 같은 `common/cell/plan.make_plan()` 하나에서 만든다(`cell_route.py`). mission은 빌더가 쓴 `isaac/scene/cell_runtime.json`의 route를 읽는다.
- 위치: AMCL(지도 `maps/cell.pgm` + 라이다 두 개 합친 `scan_merged`(실은 차 외형 안 점은 뺌) + 오도메트리). 정차점(경로 단계 목표) 0.3 m 안에서는 Isaac `ground_truth`를 바닥 QR·반사판 마커 판독 대신 쓰고, 설 때마다 AMCL을 다시 맞춘다.
- B 도킹: 도크 앞 0.15 m까지 레인 추종 → `fine_dock`(마커 위치로 mm 맞춤). 목표 0.5 mm·0.001°, 2026-12-01 결과 0.02 mm, −0.000°. `opennav_docking`은 40 mm대가 남아 정밀도에 기여하지 않아 뺐다(설계 문서 "실행 결과")
- 오도메트리 잡음·정차 오차는 넣지 않는다.
- 셀 AMR은 이 지도 방식으로만 움직인다(2026-12-01 사용자). 예전 내장 경로(절대 좌표)·`CN7_AMR_DRIVE` 설정은 2026-12-02에 지웠다.

## 파일

| 파일 | 역할 |
|---|---|
| `mission.py` | action 서버 `/amr_<k>/amr_task`(bring·discharge), 레인 추종 cmd_vel, 정밀 도킹(`fine_dock.py`), `state`·`dock_pose`·`work_station`. 이어서 하기 파일 `state/amr_<k>.json` |
| `cell_route.py` | plan.py 단계 → mission 단계 (순수, `tests/test_cell_route.py`) |
| `amr_task.py` | 시험용 action 클라이언트 (`auto` = bring 뒤 discharge) |
| `launch/localization.launch.py` | `namespace:=amr_<k>`(기본 amr_1). 라이다 합치기(`scan_merge.py`) + map_server + AMCL + 라이다 정적 TF (`params/nav2_cell.yaml`) |
| `usd_to_map.py`, `maps/cell.*` | USD 장면 → 지도 (z 0.05~0.70 m, 로봇·차·지그 제외) |
| `run_cycle.sh` | Isaac PC 한 사이클 통합 실행 |
| `ws/src/cn7_fleet_msgs` | `AmrTask.action` (처음 한 번 `colcon build`) |

## 실행 (Isaac PC 10.10.0.2)

한 번에: `services/amr/run_cycle.sh` (로그 `~/cn7_amr_logs/cycle_*`, 도메인 기본 103).
Isaac 앱(`./cell/run.sh --isaac`)으로 셀을 이미 열어 Play했으면 지도 쪽 노드만: `services/amr/run_cycle.sh --nodes-only`
(위치 추정·mission·셀 시퀀서를 띄우고 bring → discharge 한 사이클). 따로 띄우면:

```bash
# 터미널 1 (Isaac 내장 ROS): 빌드 + 헤드리스 Play
./cell/run.sh --build
# 터미널 2~5 (시스템 ROS: ros_set, 같은 ROS_DOMAIN_ID)
cd services/amr/ws && colcon build && source install/setup.bash && cd ../..      # 처음 한 번
ros2 launch services/amr/launch/localization.launch.py namespace:=amr_1         # rviz:=true로 지도·위치 보기
python3 services/amr/mission.py --ros-args -r __ns:=/amr_1 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true -p reset_state:=true
./cell/tools/cell_sequencer.sh
python3 services/amr/amr_task.py auto --in-slot 1          # --ns 기본 /amr_1
```

지도 다시 만들기(장면이 바뀌었을 때, Isaac 내장 USD 라이브러리로):

```bash
E=$(ls -d ~/isaacsim/extscache/omni.usd.libs-* | head -1)
PYTHONPATH=$E:$(ls -d ~/isaacsim/extscache/omni.kit.pip_archive-*/pip_prebundle | head -1):$HOME/isaacsim/exts/omni.pip.compute/pip_prebundle \
LD_LIBRARY_PATH=$E/bin ~/isaacsim/kit/python/bin/python3 services/amr/usd_to_map.py isaac/scene/cell_scene.usda services/amr/maps/cell \
  --roots /World/Factory /World/RailLeft /World/RailRight /World/LeftNutMagazine /World/RightNutMagazine \
  --exclude Vehicle_ MountRobot --z-min 0.05 --z-max 0.70
```

## 시험

```bash
python3 -m pytest services/amr/tests isaac/tests -q
```
