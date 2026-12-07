# AGV ROS 구동 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Isaac AGV를 `/cmd_vel`·`/amr/lift_cmd`로 움직이고, Isaac PC의 Nav2 AMCL(지도+라이다+오도메트리)로 위치를 추정하는 `mission.py`가 레일 셀 공정 경로를 레인 추종으로 몰게 한다.

**Architecture:** `cell_runtime`에 `drive="ros"` 모드를 더해 Amr가 차량 제어기(cmd_vel 적분·리프트·안전 배율·인터록)만 맡는다. 지금 git 제외인 `amr_part/`의 mission 관련 파일을 새 추적 폴더 `amr_nav/`로 옮기고, 경로는 `omnigraph/cell_runtime/plan.make_plan()` 하나에서 만든다. Nav2는 `localization_launch.py`(map_server + AMCL)만 쓴다.

**Tech Stack:** Isaac Sim 5.1 OmniGraph(ROS2 bridge), Python 3, ROS 2 Jazzy(rclpy, nav2_bringup), pytest.

**Spec:** `docs/superpowers/specs/2026-12-01-amr-ros-drive-design.md`

## Global Constraints

- 코드 실행·시험은 이 PC에서 하지 않는다. Isaac PC 10.10.0.2에서 `amr_part/tools/isaac_run.py`(8226)로, 복제본 `~/cn7_build_claude`에서 돌린다. 로컬 미커밋 파일은 `isaac_run.py --put`으로 올린다. 팀원 작업본 `~/cobot3_ws/map`은 건드리지 않는다.
- 기본 구동은 지금 그대로(`drive="plan"`). ROS 구동은 빌드 때 `CN7_AMR_DRIVE=ros`.
- 정차 오차·오도메트리 잡음은 넣지 않는다.
- 속도 한계: 앞뒤 1.0 m/s, 옆 0.56 m/s, yaw 0.20 rad/s, 가속 0.25 m/s²(route["speed"] 값 그대로). cmd_vel 0.5 s 타임아웃 뒤 정지.
- 리프트 값의 단위는 route["lift"]와 같은 lift_joint m(entry 0 기준).
- 도메인 177. Isaac 내장 ROS와 시스템 ROS(`ros_set`)는 다른 터미널.
- 장면·배치는 바꾸지 않는다. AGV 여러 대(`amr2.py`)는 ros 모드에서 끈다.
- 커밋 메시지: `feat:`/`fix:`/`docs:` + 한국어 문장, 끝에 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. 다른 세션의 미커밋 변경(`carrier.py`, `cell.py`, `check_physics.py`, `vision_fasten.py` 등)은 커밋에 섞지 않는다(파일 지정 `git add`).

## Review Focus

1. mission이 죽거나 cmd_vel이 끊김 → Isaac AGV는 0.5 s 안에 선다. (Task 1 `test_drive_timeout_stops`)
2. B 도킹 중 셀 인터록이 안 됨(로봇 팔이 차 옆) → mission이 출발 명령을 보내도 Isaac AGV는 B에서 움직이지 않는다. (Task 2 Isaac 확인 단계)
3. 리프트 명령과 이동이 겹침(차를 덜 올린 채 출발) → mission은 리프트 목표에 Isaac이 닿을 때까지(`/amr/lift`) 다음 이동을 보내지 않는다. (Task 3 `test_steps_lift_before_move`, Task 4 확인)
4. AMCL 초기 위치가 없음 → mission이 시작할 때 `initialpose`를 Isaac의 시작 자세로 낸다(기존 `startup()` 동작 유지). (Task 5 확인)
5. 사람이 통로에 섬 → mission이 계속 cmd_vel을 보내도 Isaac 안전 배율이 감속·정지한다. (Task 2 Isaac 확인 단계)

---

### Task 1: cmd_vel 적분 순수 함수

**Files:**
- Create: `omnigraph/cell_runtime/drive.py`
- Test: `omnigraph/tests/test_pure.py`

**Interfaces:**
- Produces: `class CmdDrive(speed: dict, timeout: float = .5)`, `CmdDrive.command(vx: float, vy: float, wz: float) -> None`(새 메시지, 나이 0), `CmdDrive.step(pose: list[float], dt: float, scale: float) -> tuple[float, float, float]`(pose를 제자리에서 바꾸고 월드 속도 (vx, vy, wz)를 돌려줌), `CmdDrive.reset() -> None`.

- [ ] **Step 1: 실패하는 시험 작성** (`test_pure.py` 끝에)

```python
from cell_runtime.drive import CmdDrive
SPEED = {"x": 1.0, "y": .56, "yaw": .20, "accel": .25}

def test_drive_body_frame_and_limits():
    d = CmdDrive(SPEED)
    pose = [0., 0., math.pi / 2]
    d.command(5.0, 0., 0.)                      # 한계 넘는 앞 방향 명령
    for _ in range(1000):                       # 10 s
        d.step(pose, .01, 1.)
    assert abs(pose[0]) < 1e-6                  # 차체 앞 = 월드 +y
    assert 8.0 < pose[1] < 10.0                 # 가속 0.25로 4 s 올라간 뒤 1.0 m/s

def test_drive_timeout_stops():
    d = CmdDrive(SPEED)
    pose = [0., 0., 0.]
    d.command(.5, 0., 0.)
    for _ in range(400):
        v = d.step(pose, .01, 1.)
    assert v == (0., 0., 0.) and pose[0] < 1.0  # 0.5 s 뒤 감속해 섬

def test_drive_scale_zero_holds():
    d = CmdDrive(SPEED)
    pose = [0., 0., 0.]
    d.command(.5, .2, .1)
    for _ in range(100):
        d.command(.5, .2, .1)
        d.step(pose, .01, 0.)
    assert pose == [0., 0., 0.]
```

- [ ] **Step 2: Isaac PC에서 실패 확인** — `python3 -m pytest ~/cn7_build_claude/omnigraph/tests -q -k drive` → ImportError.
- [ ] **Step 3: `drive.py` 구현** — 명령은 차체 기준 → 축별 한계(x, y, yaw)로 자른 뒤 지금 속도에서 `accel*dt`만큼만 바꿈(yaw는 accel 제한 없음), 타임아웃 뒤 목표 0. `scale`(0~1)은 목표 속도에 곱하되 scale 0이면 즉시 0(안전 정지와 같은 동작은 guard가 램프로 이미 줄인다). 월드 변환은 지금 yaw로.
- [ ] **Step 4: 통과 확인** — 같은 명령 → 3 passed, 기존 시험도 통과.
- [ ] **Step 5: 커밋** — `git add omnigraph/cell_runtime/drive.py omnigraph/tests/test_pure.py` → `feat: AMR이 cmd_vel을 사양 속도·가속 한계로 따르는 적분기를 더한다`

### Task 2: Isaac Amr ros 구동 모드와 그래프 구독

**Files:**
- Modify: `omnigraph/build_cell_graph.py` (route에 `"drive"`, string_subs에 구독 2개)
- Modify: `omnigraph/cell_runtime/amr.py` (`step()` 앞에서 분기, `step_ros()` 추가)
- Modify: `omnigraph/cell_runtime/runtime.py:70,109,201-204,219-225` (cmd·lift_cmd·상태를 Amr에 넘김, ros 모드면 Amr2 끔)

**Interfaces:**
- Consumes: Task 1 `CmdDrive`.
- Produces: 그래프 구독 `AmrState`(`amr/state`, String), `SafetyField`(`amr/safety_field`, String). 그래프 발행 `LiftPub`(`amr/lift`, String, 리프트 lift_joint 값 `"%.4f"`, 0.5 mm 넘게 바뀔 때만 — 지금 Isaac은 리프트 위치를 내지 않는다). `Amr.step_ros(dt, cmd, lift_cmd, states, field)`; `cmd`는 `(vx, vy, wz)` 또는 None, `lift_cmd`는 float 또는 None, `states`는 이번 스텝에 들어온 `/amr/state` 문자열 목록, `field`는 최신 구역 세트 문자열(None이면 "full").

- [ ] **Step 1: route·그래프** — `route["drive"] = os.environ.get("CN7_AMR_DRIVE", "plan").strip().lower()`; `string_subs`에 `("AmrState", "amr/state", "String")`, `("SafetyField", "amr/safety_field", "String")`를 latched QoS로 더한다. `string_pubs`에 `("LiftPub", "amr/lift")`(latched).
- [ ] **Step 2: Runtime 연결** — `CmdVel`은 매 메시지 `self.amr.drive.command(...)`; `LiftCmd`는 최신 값 보관; `AmrState`는 목록, `SafetyField`는 최신 값. `route["drive"] == "ros"`면 `Amr.step()` 대신 `step_ros()`를 부르고 `Amr2`를 만들지 않는다.
- [ ] **Step 3: `Amr.step_ros` 구현**
  - `self.guard(dt, {"field": field, "name": "ros"}, want)`로 배율(사람 감지·`/scan_*` 발행 포함). `hold`면 배율 0.
  - `self.physical`이고 `self.gate("B")`가 아니면 배율 0(차량 쪽 인터록), 바뀔 때만 `note()`.
  - `self.vel = self.drive.step(self.pose, dt, scale)`; `self.physical`이면 이동하지 않고(물리 설비가 잡고 있음) 속도 0.
  - 리프트: `lift_cmd` 쪽으로 `route["speed"]["lift"]*dt*scale`만큼.
  - `states`: `"docked"`이고 `plant.ready`면 `enter_plant()`; `"undocked"`이고 `physical`이면 `leave_plant()`.
  - 게이트 통과(처음으로 `pose[0] >= route["gate_x"] - .05`이고 `abs(pose[1]) < .2`) → 지금 `step()`의 "게이트" 처리와 같은 `plant.release_car()`.
  - `self.carry()`, `self.write()`, 리프트가 마지막 발행값에서 0.5 mm 넘게 바뀌면 `LiftPub` 발행. `StatePub`·`StationPub`·`DockPosePub`는 건드리지 않는다.
- [ ] **Step 4: 정적 확인** — Isaac PC에서 `python3 -m pytest ~/cn7_build_claude/omnigraph/tests -q` 통과, `python3 -m py_compile` 해당 파일.
- [ ] **Step 5: Isaac 확인(손 조종)** — `CN7_AMR_DRIVE=ros`로 빌드 → Play(헤드리스 `run.sh`) → 다른 터미널에서 `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"` 5 s 뒤 멈춤. 판정: `/ground_truth` x가 약 1.2 m 늘고, 발행을 멈춘 뒤 0.5 s + 감속 안에 속도 0. 사람 모델을 앞에 두면 감속·정지 로그(`[CellGraph] 안전`). `ros2 topic pub --once /amr/lift_cmd std_msgs/msg/Float64 "{data: 0.05}"` → 행거가 올라감.
- [ ] **Step 6: 커밋** — `feat: 셀 그래프에 AMR이 cmd_vel·리프트 명령을 따르는 ROS 구동 모드를 더한다`

### Task 3: 공정 경로를 mission 단계로 바꾸는 순수 모듈

**Files:**
- Create: `amr_nav/cell_route.py`
- Test: `amr_nav/tests/test_cell_route.py`

**Interfaces:**
- Consumes: `omnigraph/cell_runtime/plan.make_plan(route)`(경로 단계: name, target, lift, field, report?, wait?).
- Produces: `load_route(config_path: str) -> dict`(`scene/cell_runtime.json`의 `"route"`), `mission_steps(route: dict, task: str) -> list[dict]`. 각 단계 `{"name", "target": [x, y, yaw], "kind": "follow"|"dock"|"release"|"lift", "slow": bool, "field": str, "lift": str|None, "pre": [..], "post": [..]}`. 동작 문자열: `"lift:<이름>"`, `"report:<상태>"`, `"station:B"`, `"wait:B"`.

변환 규칙(make_plan 단계 순서대로, 앞 단계 목표와 비교):
- 목표가 앞 단계와 같고 lift만 다름 → `kind "lift"`(이동 없음).
- `report == "docked"` → `kind "dock"`, post `["lift:<lift>", "station:B"]`.
- `wait` 있음 → `kind "release"`, post `["wait:B"]`.
- 그 밖의 이동 → `kind "follow"`, 리프트가 바뀌면 post `"lift:<lift>"`.
- `report`(docked 제외): `"undocked"`는 pre 맨 앞(내리기 전에 셀을 비운다고 알림, Isaac이 물리 설비에서 나옴), 나머지는 post 맨 끝.
- `slow = field == "near"`.
- `task "bring"`: 처음부터 `docked` 단계까지. `"discharge"`: `wait` 단계부터 끝까지.

- [ ] **Step 1: 실패하는 시험 작성**

```python
ROUTE = {  # omnigraph/tests/test_pure.py의 ROUTE + lift 표
    "gate_x": -7.5, "bay_y": 9.69, "slot_x": [-3.12], "stops": {"B": 2.008},
    "exit_x": 11.1, "return_x": 13.1, "yaw": {"in": -math.pi / 2, "out": math.pi / 2},
    "charge": (-10.6, -9.49), "lift": {"entry": 0., "stand": .05, "carry": .08, "work": .12},
}

def test_bring_ends_with_dock():
    s = mission_steps(ROUTE, "bring")
    assert s[0]["name"] == "입고 칸 진입" and s[-1]["kind"] == "dock"
    assert s[-1]["post"] == ["lift:work", "station:B"]
    assert [x["name"] for x in s if "report:picked" in x["post"]] == ["차 집기"]

def test_discharge_starts_with_release_and_parks():
    s = mission_steps(ROUTE, "discharge")
    assert s[0]["kind"] == "release" and s[0]["post"] == ["wait:B"]
    assert s[1]["pre"][0] == "report:undocked"
    assert s[-1]["post"][-1] == "report:charging"

def test_steps_lift_before_move():
    s = mission_steps(ROUTE, "bring")
    names = [x["name"] for x in s]
    assert s[names.index("차 집기")]["kind"] == "lift"
    assert s[names.index("게이트")]["post"] == ["lift:work"]
```

- [ ] **Step 2: 실패 확인** — Isaac PC `python3 -m pytest ~/cn7_build_claude/amr_nav/tests -q` → ImportError.
- [ ] **Step 3: 구현** — `cell_route.py`는 `sys.path`에 `<repo>/omnigraph`를 넣고 `from cell_runtime.plan import make_plan`(rclpy·Isaac import 없음).
- [ ] **Step 4: 통과 확인** — 3 passed.
- [ ] **Step 5: 커밋** — `feat: AMR mission이 셀 그래프와 같은 공정 경로를 쓰도록 단계 변환을 더한다`

### Task 4: mission.py를 `amr_nav/`로 옮기고 레일 셀 경로로 바꿈

**Files:**
- Create(복사 후 수정): `amr_nav/mission.py`, `amr_nav/fine_dock.py`, `amr_nav/amr_task.py` (원본 `amr_part/tools/`)
- Create(복사): `amr_nav/ws/src/cn7_fleet_msgs/` (원본 `amr_part/ws/src/cn7_fleet_msgs`, build·install·log 제외)
- Modify: `.gitignore` 확인(`amr_nav/ws/build|install|log` 제외)

**Interfaces:**
- Consumes: Task 3 `load_route`, `mission_steps`.
- Produces: 노드 파라미터 `config`(기본 `<repo>/scene/cell_runtime.json`), `dock_marker_topic`(기본 `/ground_truth`), `dock_marker_radius`(기본 0.3 m), `amr_id`. 발행 `/cmd_vel`, `/amr/lift_cmd`(목표 lift 값 한 번), `/amr/safety_field`(latched), `/amr/state`, `/amr/dock_pose`, `/amr/work_station`, `amr/status`. 구독 `/amr/lift`(Isaac 리프트 위치, String), `/wheel_cell/amr_release`, `/cell/estop`.

- [ ] **Step 1: 복사** — 위 파일을 `amr_nav/`로 복사(원본은 그대로 둔다). Gazebo·`route.py`·`gz_*`·`fake_amr.py`는 옮기지 않는다.
- [ ] **Step 2: 경로 교체** — `from route import ...`와 `make_plan`·`legs`·`STOPS`·`LIFTS`·`route_markers`를 지운다. `prepare()`는 `mission_steps(load_route(config), task)`; 칸 번호는 1만 받는다(`in_slot`·`out_slot`가 1이 아니면 `Reject`, AGV 여러 대는 맨 마지막). `wait_for_release`의 정차점은 `route["stops"]["B"]`. 경로 표시는 단계 목표를 잇는 LINE_STRIP 하나.
- [ ] **Step 3: 단계 실행** — `kind "lift"`면 이동 없이 `move_lift`; 단계 시작마다 `/amr/safety_field`에 `field`. `move_lift(target)`는 `/amr/lift_cmd`로 목표를 한 번 내고 `/amr/lift` 값이 목표에서 1 mm 안에 들 때까지 기다린다(내부 적분 제거). `station:B` → `/amr/dock_pose`(그때 자세) → `/amr/state docked` → `/amr/work_station`.
- [ ] **Step 4: 위치 소스** — `pose()`는 AMCL(`map→base_link`). `dock()` 안에서만, AMCL 자세가 도크에서 `dock_marker_radius` 안이면 `dock_marker_topic`(Odometry) 값을 쓴다(도크 마커 대신). `pose_topic` 파라미터는 비교 시험용으로 남긴다.
- [ ] **Step 5: 정적 확인** — Isaac PC: `source /opt/ros/jazzy/setup.bash && cd ~/cn7_build_claude/amr_nav/ws && colcon build` 성공, `python3 -m py_compile amr_nav/*.py`.
- [ ] **Step 6: 커밋** — `feat: AMR mission을 저장소로 옮기고 레일 셀 경로·Isaac 리프트·도크 마커 위치를 쓰게 한다`

### Task 5: 지도와 위치 추정 launch

**Files:**
- Create: `amr_nav/launch/localization.launch.py`
- Create(복사 후 수정): `amr_nav/params/nav2_cell.yaml` (원본 `amr_part/params/nav2_empty.yaml`의 amcl·map_server 부분)
- Create(복사): `amr_nav/usd_to_map.py`
- Create(생성): `amr_nav/maps/cell.pgm`, `amr_nav/maps/cell.yaml`

**Interfaces:**
- Produces: `ros2 launch amr_nav/launch/localization.launch.py [map:=...] [rviz:=false]` → map_server, amcl(`scan_topic: scan_front_left`, `base_frame_id: base_link`, `odom_frame_id: odom`, `robot_model_type: nav2_amcl::OmniMotionModel`, `set_initial_pose: true`, 초기 자세는 route `start`), lifecycle manager, 정적 TF `base_link→LidarFL`(0.92, 0.32, 0.20, yaw 45°)·`base_link→LidarRR`(−0.92, −0.32, 0.20, yaw −135°), `use_sim_time: true`.

- [ ] **Step 1: 지도 생성** — Isaac PC에서 빌드된 `scene/cell_scene.usda`로 `usd_to_map.py`를 Isaac Python(pxr)으로 실행, `--z-min 0.05 --z-max 0.70`, 입고·출고 칸 차와 `/World/AMR`은 `--exclude`. 결과 pgm을 로컬로 가져와 이미지로 확인(레일·벽·받침대가 보이고 통로가 빔).
- [ ] **Step 2: launch·params 작성** — `nav2_bringup`의 `localization_launch.py`를 include(Nav2 전체 bringup 아님).
- [ ] **Step 3: Isaac 확인** — Isaac(ros 모드) Play 중 `ros_set` 터미널에서 launch → `ros2 run tf2_ros tf2_echo map base_link`가 `/ground_truth`와 5 cm 안. Task 2의 손 조종으로 3 m 움직인 뒤에도 5 cm 안.
- [ ] **Step 4: 커밋** — `feat: 레일 셀 지도와 AMCL 위치 추정 launch를 더한다`

### Task 6: 한 사이클 통합 실행과 문서

**Files:**
- Create: `amr_nav/README.md`, `amr_nav/run_cycle.sh`
- Modify: `omnigraph/README.md`(ros 구동 절), `docs/RUNTIME_STRATEGY.md` "AGV 주행"(레인 추종 + AMCL 채택, 2026-12-01), `docs/PROCESS_SCENARIO.md`(AGV 구동 한 줄), `AGENTS.md`(공통 시나리오 요약이 바뀌면)

**Interfaces:**
- Consumes: Task 2~5 전부, `omnigraph/tools/cell_sequencer.sh`.

- [ ] **Step 1: `run_cycle.sh`** — Isaac PC에서: (1) `CN7_AMR_DRIVE=ros` 빌드·헤드리스 Play, (2) `ros_set` 터미널에서 localization launch(rviz:=false), (3) `mission.py`, (4) `cell_sequencer.sh`, (5) `amr_task.py bring` → 성공 뒤 `discharge`. 로그는 `~/cn7_build_claude/logs/amr_ros_<시각>/`에.
- [ ] **Step 2: 실행·판정** — `/amr/state`가 `picked → docked → undocked → placed → charging` 순, `cell_sequencer` 성공 종료, 리플레이와 같게 차가 출고 칸 1에 남음. B 도킹 오차(`dock` 결과)가 2 mm·0.1° 안. 사이클 시간을 기록하고 내장 구동 기준(`rail-cycle-baseline`, B 허가 109.3 s)과 비교.
- [ ] **Step 3: 화면 확인** — GUI(`isaac`)로 한 번 띄워 AGV가 가감속하며 통로를 따르는 것을 캡처해 사용자에게 보인다.
- [ ] **Step 4: 문서** — 실행법은 `amr_nav/README.md`, 결과·미검증 항목은 `docs/PROGRESS.md`에 한 줄.
- [ ] **Step 5: 커밋** — `feat: AMR이 Nav2 위치 추정과 레인 추종으로 레일 셀 한 사이클을 돈다`
