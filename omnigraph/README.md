# omnigraph — 셀 공정용 OmniGraph 생성

Isaac Sim에서 **USD를 열고 Play만 누르면** AMR이 공정 경로를 돌고 ROS2와 통신하는 그래프를 만든다. standalone(`SimulationApp`)이 아니다. `scene/wheel_cell.usda`는 그대로 두고 덧씌움 레이어만 만든다.

현재: AMR 경로(2단계) + **로봇 칸 틀(가짜 로봇)**. 장착·체결 공정 순서(3단계)는 그래프 밖 ROS 노드 몫이고, 실제 로봇팔 제어는 아직 없다.
설계: [`docs/superpowers/specs/2026-11-28-omnigraph-runtime-design.md`](../docs/superpowers/specs/2026-11-28-omnigraph-runtime-design.md)

## 구조

```text
build_cell_graph.py      빌더 (Isaac PC에서 한 번 실행): 레이어·그래프·설정 생성
ros_env.py               ROS 환경 없이 띄운 Isaac에서도 ROS2 브리지를 켬 (내장 Jazzy lib 미리 올림)
scripts/node.py          ScriptNode 본문 1개 (빌더가 role·경로·VERSION을 채움)
cell_runtime/            Play 중에 도는 패키지 (ScriptNode가 import)
  __init__.py            진입점 tick()/receive()/cleanup(), 그래프마다 Runtime 1개
  runtime.py             Runtime: 받은 메시지 배분 → AMR → 로봇 칸 → 발행할 노드 목록
  amr.py                 Amr: 경로 이동·차 운반·장면 반영·발행 값 쓰기
  plan.py                경로 단계 make_plan()
  robots.py              RobotSlot(로봇 칸 틀), FakeRobot
  session_xform.py       한 스텝의 xformOp 쓰기를 모아 Sdf.ChangeBlock 한 번으로 씀
  graph_io.py            그래프 노드 attribute 읽기·쓰기(핸들 캐시)
tests/test_pure.py       plan·robots 순수 시험 (Isaac PC에서)
scene/cell_overlay.usda  생성됨: AMR·행거·Fitted 휠/너트·PhysicsScene(없으면)·그래프
scene/cell_scene.usda    생성됨: 열어서 Play할 파일
scene/cell_runtime.json  생성됨: 경로·로봇 칸·발행 노드 목록
```

그래프 `/World/CellGraph`:

```text
Tick(OnPhysicsStep) ─┬→ Clock
                     ├→ 구독 노드 X ─(메시지 올 때 execOut)→ Rx_X → cell_runtime.receive()
                     └→ Runtime → cell_runtime.tick() → Runtime.step(dt)
                          ├ execOut ──→ Truth, Odom, Tf              (매 스텝)
                          └ execOut ──→ Gate_X(Branch, tx_X) ──→ X    (바뀔 때만: StatePub 등)
```

- 물리 스텝 틱이라 그래프는 on-demand 단계로 만든다. 장면에 PhysicsScene이 없으면 덧씌움 레이어에 만든다.
- ScriptNode 하나는 실행 출력을 한 번에 1개만 켤 수 있다 → 발행 여부는 bool 출력 `tx_X` + `Branch`로 정한다.
- Isaac 5.1 ScriptNode는 모든 스크립트를 **같은 전역 이름공간**에서 실행한다. 노드별 값(role 등)은 `compute()` 함수 기본값에 묶는다.
- Isaac 파이썬은 소스가 바뀌어도 예전 `__pycache__`를 읽는다. `node.py`가 빌드 VERSION이 바뀌면 캐시를 지우고 다시 import한다.

## 실행

Isaac PC 복제본 경로가 `/tmp/cn7_build`가 아니면 `CN7_SCENE_DIR`, `CN7_OMNIGRAPH_DIR`로 바꾼다. 코드를 고쳤으면 바뀐 파일을 올리고 빌더를 다시 실행한다.

```bash
for f in omnigraph/cell_runtime/*.py omnigraph/scripts/node.py omnigraph/ros_env.py omnigraph/build_cell_graph.py; do
  python3 amr_part/tools/isaac_run.py --put $f /tmp/cn7_build/$f
done
python3 amr_part/tools/isaac_run.py omnigraph/build_cell_graph.py
```

빌드가 끝나면 `cell_scene.usda`가 열린다. ScriptNode 허용 창이 뜨면 **Yes** → **Play**. Isaac을 ROS 환경 없이 띄웠어도 빌더가 `ros_env.ensure_bridge()`로 브리지를 켠다.

## 현재 동작

```text
입고 통로 끝 → 입고 칸 1(차 집기) → 게이트 → A → B → C
→ 전방 출차(7.20 m) → 동쪽 복귀 통로(13.10 m) → 출고 칸 1(차 내려놓기)
→ 빈 차 서쪽 통로 → 입고 통로 끝
```

A·B·C에서는 `/wheel_cell/amr_release`를 기다린다. `AUTO_RELEASE_S`가 `2.0`이므로 셀 노드가 없어도 2초 뒤 진행한다. **실제 인터록 검증 시에는 빌더 상단의 `AUTO_RELEASE_S`를 `None`으로 바꾸고** `cell_node.py`를 붙인다.

로봇 칸 4개(`mount_left/right`, `fasten_left/right`)는 명령을 받으면 가짜 로봇이 `FAKE_ROBOT_S`(2 s) 뒤 `done`을 보낸다. 바쁠 때 온 명령에는 `busy`. 실제 로봇은 `RobotSlot`을 상속해 `start()`·`update(dt)`에서 제어기(`FastenController.update(dt)` 등)를 부르면 된다.

내보내는 토픽:

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/clock` | rosgraph_msgs/Clock | 시뮬레이션 시계 |
| `/ground_truth`, `/odom` | nav_msgs/Odometry | AMR 자세 (매 물리 스텝) |
| `/tf` | tf2_msgs/TFMessage | odom → base_link |
| `/amr/work_station` | std_msgs/String | A/B/C 정차 JSON (`cell_node.py` 입력) |
| `/amr/state` | std_msgs/String | `picked`, `docked*`, `undocked`, `placed` (바뀔 때 1번) |
| `/amr/dock_pose` | geometry_msgs/PoseStamped | 도킹 확인 위치 |
| `/mount_robot/<side>/state`, `/fasten_robot/<side>/state` | std_msgs/String | `<wheel>:<step>:done\|fail:<r>\|busy` |

받는 토픽: `/cmd_vel`, `/amr/lift_cmd`(받아 두기만 함), `/wheel_cell/events`, `/wheel_cell/amr_release`, `/mount_robot/<side>/cmd`, `/fasten_robot/<side>/cmd` (`<wheel>:<step>`).
장착 로봇 토픽은 `wheel_mount_sim/ros2_config.py` 계약, 체결 로봇은 같은 형식(제안). 그 밖은 [`../wheel_part/INTERFACE.md`](../wheel_part/INTERFACE.md). domain은 102.

## 확인

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=102
ros2 topic echo /amr/state
ros2 topic echo /mount_robot/left/state
ros2 topic pub --once /mount_robot/left/cmd std_msgs/msg/String "data: FL:pick"   # 2초 뒤 FL:pick:done
```

A/B/C에서 약 2초씩 멈춘 뒤 출고 칸 1까지 이동해야 한다. 상태 로그(`AMR picked` 등)는 경고, 2초마다의 위치 로그는 정보 수준이다. **Stop**하면 시작 자리와 차 위치로 돌아간다.

`/amr/dock_pose`는 generic ROS2 Publisher의 중첩 필드 입력을 쓴다. Isaac 5.1 입력 이름은 `inputs:header:stamp:sec`처럼 `:`로 이어진다. 이름이 다르면 콘솔에 `DockPosePub... 입력 없음` 경고가 나오므로 `amr.py`의 `publish_station()`을 고친다.

## 다음 단계

1. 실제 로봇팔: `RobotSlot` 하위 클래스로 체결(`FastenController`)·장착(`MountSide`, `CellEnv`에서 분리 필요)을 붙인다.
2. 물리 주기가 올라가면 위치 발행을 솎고, 드문 구독은 렌더 틱으로 옮긴다.
3. `amr_part/tools/isaac_amr_graph.py`, `isaac_live_ros.py`, `isaac_amr_bridge.py`를 deprecated로 표시한다. `mission.py`·`amr_task.py` 등 ROS 노드는 유지한다.
