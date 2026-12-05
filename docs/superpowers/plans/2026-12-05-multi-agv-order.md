# 주문으로 돌아가는 AGV 3대 공정 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 관제가 주문을 넣으면 충전 칸의 AGV 1~3이 차례로 출발점에 나타나 차를 B로 싣고 오고, 앞 차가 나가면 게이트에서 기다리던 다음 차가 바로 B로 들어간다.

**Architecture:** 1단계에서 AGV 1대로 차 2대를 연속 처리해 B 설비 초기화 방식을 정하고(스파이크), 2단계에서 장면·ROS를 AGV 3대로 늘리고, 3단계에서 게이트 대기 인터록을, 4단계에서 주문 관제(`/cell/order`)를, 5단계에서 관제 화면·collector를 붙인다. 경로는 `common/cell/plan.py` 하나에서 칸 번호를 받아 만들고, 이름은 모두 `common/amr_topics.py`를 쓴다.

**Tech Stack:** Isaac Sim 5.1 OmniGraph(ScriptNode 런타임), ROS 2 Jazzy(rclpy, action), Nav2 AMCL, pytest(`venvs/app`)

**Spec:** `docs/superpowers/specs/2026-12-05-multi-agv-order-design.md`

## Global Constraints

- 작업 브랜치 `feat/multi-agv-order`. 커밋은 `feat:`/`fix:`/`docs:` + 한국어 문장, 끝에 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- 기본 실행은 지금과 같은 1대 공정(`isaac/run.sh` + `services/amr/run_cycle.sh`, 옵션 없음)이어야 한다. 여러 대는 `--agvs 3`일 때만.
- 공정 값(칸 좌표·대수·정차점)은 코드 상수로 고정한다. 환경변수로 바꾸지 않는다.
- AGV 토픽·노드·prim 이름은 `common/amr_topics.py`의 `amr_topic(k, name)`·`amr_node(name, k)`·`amr_prim(k)`만 쓴다. 코드 이름은 `amr` 그대로, 문서는 AGV.
- 물리 결과를 바꾸는 변경 금지(물리 스텝·주파수·접촉 설정). 속도 개선은 결과가 같은 것만.
- 주문 k ↔ 입고 칸 k ↔ AGV k ↔ 출고 칸 k ↔ 충전 칸 k. 충전 칸 좌표는 `cell_process.CHARGE_BAY_X`, `CHARGE_BAY_YS[k-1]`. 주문 최대 3건.
- 순간이동 출발점 = 지금 `route["start"]` = (`AMR_GATE_X`, `AMR_BAY_Y`, −π/2).
- 로컬 ROS 시험은 도메인 197. 시뮬 확인은 GUI 1회(사용자에게 화면) + 필요 시 헤드리스.
- 시험: `venvs/app/bin/python -m pytest -q <폴더>`를 폴더별로(`common/tests`, `isaac/tests`, `services/amr/tests`).

## Review Focus

1. 앞 주문이 이미 B에 도킹한 뒤에 들어온 주문은 기다리지 않고 바로 출발해야 한다 → Task 9 `test_late_order_starts_now`.
2. 차를 싣고 있거나 B 물리 설비와 교대 중인 AGV에 순간이동이 오면 거절하고 그 자리를 지켜야 한다 → Task 3 `test_teleport_refused_when_loaded_or_physical`.
3. AGV 1이 `charging`을 보고해도 AGV 2가 B에서 작업 중이면 시퀀서가 끝나면 안 된다 → Task 5 `test_charging_of_one_car_does_not_finish`.
4. 주문 하나가 실패하면 대기 중 주문은 출발하지 않고 `rejected`여야 하고, 이미 진행 중인 앞 주문은 계속 끝까지 가야 한다 → Task 9 `test_failure_rejects_queued_keeps_running`.
5. 게이트 통과 판정은 앞 차가 출차 지점을 지나기 전, 또는 설비 초기화 전이면 거짓이어야 한다(다음 차가 B에 겹쳐 들어오지 않게) → Task 7 `test_gate_clear_needs_exit_and_ready`.

---

## 1단계 — AGV 1대로 차 2대 연속 (설비 초기화 스파이크)

### Task 1: 경로가 칸 번호를 받는다

**Files:**
- Modify: `common/cell/plan.py:22-72` (`make_plan`)
- Modify: `isaac/build_cell_graph.py:115-134` (route에 `charges` 추가)
- Modify: `services/amr/cell_route.py:26-62` (`mission_steps`)
- Test: `isaac/tests/test_pure.py`, `services/amr/tests/test_cell_route.py`

**Interfaces:**
- Produces: `make_plan(r: dict, slot: int = 1) -> list[dict]` — 입고 칸 `r["slot_x"][slot-1]`, 출고 칸 같은 x, 충전 칸 `r["charges"][slot-1]`(없으면 지금 `r["charge"]`). `slot=1`이면 지금 결과와 완전히 같다.
- Produces: `route["charges"]: list[tuple[float, float]]` = `[(CHARGE_BAY_X, y) for y in CHARGE_BAY_YS]`. `route["charge"]`는 그대로(1대 공정용).
- Produces: `mission_steps(route: dict, task: str, slot: int = 1) -> list[dict]`

- [ ] **Step 1: 실패하는 시험 작성** — `isaac/tests/test_pure.py`:
  - `test_plan_slot1_unchanged`: `make_plan(ROUTE) == make_plan(ROUTE, 1)`
  - `test_plan_slot_targets`: k = 2, 3에서 "차 집기" 목표 x == `ROUTE["slot_x"][k-1]`, "차 내려놓기" x == 같은 값, y == −`bay_y`, "충전 칸 주차" 목표 == (`ROUTE["charges"][k-1]` x, y, π)
  - `test_plan_bad_slot`: `make_plan(ROUTE, 4)`는 `ValueError`
  - `services/amr/tests/test_cell_route.py`: `test_mission_steps_slot`: `mission_steps(route, "bring", 2)`의 "차 집기" x == `slot_x[1]`
- [ ] **Step 2: 실패 확인** — `venvs/app/bin/python -m pytest -q isaac/tests/test_pure.py services/amr/tests/test_cell_route.py` → 새 시험 FAIL
- [ ] **Step 3: 구현** — `make_plan`에 `slot` 인자, 범위 밖이면 `ValueError`. `ROUTE`(시험용)와 빌더 route에 `charges`. `mission_steps`가 `slot`을 `make_plan`에 넘긴다.
- [ ] **Step 4: 통과 확인** — 같은 명령 + `common/tests` 폴더 → 전부 PASS
- [ ] **Step 5: 커밋** — `feat: AGV 경로가 입고·출고·충전 칸 번호를 받아 칸 2·3 경로를 만든다(칸 1은 지금과 같음)`

### Task 2: mission이 칸 1~3 작업을 받는다

**Files:**
- Modify: `services/amr/mission.py:631-670` (`prepare`)
- Test: `services/amr/tests/test_mission_slots.py` (새로, `prepare`의 판정만 순수 함수로 뽑아 시험)

**Interfaces:**
- Consumes: `mission_steps(route, task, slot)` (Task 1)
- Produces: `check_goal(state: dict, goal: dict, at_start: bool, docked: bool) -> tuple[str, int]` in `services/amr/mission.py` (모듈 함수) — 반환 (task, slot), 안 되면 `Reject`. `prepare`는 이것을 부른다.
- 규칙: bring은 `in_slot` 0(→1) 또는 1~3, `out_slot` 0(→ in_slot) 또는 == in_slot. discharge는 저장된 slot. 출발 조건(입고 통로 끝 0.3 m)은 그대로.

- [ ] **Step 1: 실패하는 시험 작성** — `test_bring_slot_2_ok`(in 2 → slot 2), `test_bring_slot_4_rejected`, `test_out_slot_must_match`(in 2, out 3 → Reject), `test_discharge_uses_saved_slot`
- [ ] **Step 2: 실패 확인** — `venvs/app/bin/python -m pytest -q services/amr/tests/test_mission_slots.py` → FAIL(함수 없음)
- [ ] **Step 3: 구현** — `check_goal` 추출, "지금은 입고 칸 1번만"·"출고 칸 1번만" 거절 제거, `state["in_slot"]`에 slot 저장, `mission_steps(..., slot)`.
- [ ] **Step 4: 통과 확인** — `services/amr/tests` 전체 PASS
- [ ] **Step 5: 커밋** — `feat: mission이 입고·출고 칸 1~3 작업을 받고 칸 번호에 맞는 경로로 간다`

### Task 3: AGV 순간이동 (Isaac 수신 + 보내는 도구)

**Files:**
- Modify: `isaac/build_cell_graph.py:499-506` (`string_subs`에 `Teleport`)
- Modify: `isaac/cell_runtime/runtime.py:205-215` (메시지 배분)
- Modify: `isaac/cell_runtime/amr_sim/amr.py` (`teleport`, 판정 함수)
- Create: `services/amr/teleport.py`
- Modify: `services/amr/amr_task.py` (`--teleport` 옵션)
- Test: `isaac/tests/test_pure.py`

**Interfaces:**
- Produces: 토픽 `amr_topic(k, "teleport")` (std_msgs/String, JSON `{"x","y","yaw"}`), 그래프 노드 `amr_node("Teleport", k)`
- Produces: `can_teleport(physical: bool, carried, lift: float, lift_entry: float) -> str | None` in `amr.py` (모듈 함수) — 거절 사유 또는 None. 차를 실었거나(`carried`), 물리 교대 중(`physical`), 리프트가 entry보다 1 cm 넘게 올라가 있으면 거절.
- Produces: `Amr.teleport(x: float, y: float, yaw: float) -> bool` — 허용이면 자세를 바꾸고 `write()`, 속도 명령 0, 로그 `[CellGraph] AGV k 순간이동`.
- Produces: `send_teleport(node, k: int, pose: tuple[float, float, float], timeout: float = 5.0) -> bool` in `services/amr/teleport.py` — teleport 발행 → `amr_topic(k, "initialpose")`에 같은 자세(공분산은 mission의 initialpose와 같은 값) → `amr_topic(k, "odom")` 자세가 5 cm·1° 안에 들면 True.

- [ ] **Step 1: 실패하는 시험 작성** — `test_teleport_refused_when_loaded_or_physical`: `can_teleport(False, None, 0, 0) is None`, `carried=("p",0,0,0)` → 사유, `physical=True` → 사유, `lift=0.02` → 사유
- [ ] **Step 2: 실패 확인** — `venvs/app/bin/python -m pytest -q isaac/tests/test_pure.py -k teleport` → FAIL
- [ ] **Step 3: 구현** — 위 인터페이스. 런타임은 `base == "Teleport"`이면 JSON을 읽어 `self.amrs[k].teleport(...)`, 거절은 `carb.log_warn`. `amr_task.py --teleport`는 bring 전에 `send_teleport(node, k, route["start"])`.
- [ ] **Step 4: 통과 확인** — `isaac/tests` PASS
- [ ] **Step 5: 커밋** — `feat: AGV를 빈 상태일 때만 출발점으로 옮기는 순간이동 토픽과 AMCL 재설정 도구를 추가한다`

### Task 4: B 설비를 차마다 초기화 (스파이크 → 방식 결정)

**Files:**
- Modify: `isaac/cell_runtime/runtime.py` (`plant_spent`, `renew_plant`)
- Modify: `isaac/cell_runtime/plant.py` (차 번호, `_ActionWatch` 대상)
- Modify: `docs/superpowers/specs/2026-12-05-multi-agv-order-design.md` §6.3 (결정 기록)
- Modify: `docs/troubleshooting/process.md` (시도·결과)

**Interfaces:**
- Produces: `Runtime.plant_spent() -> bool` (앞 차 언도크 + 로봇 정지 + 캐리지 이동 없음), `Runtime.renew_plant() -> None`, `CellPlant.ready() -> bool`(지금 있는 함수, 초기화 끝 판정에 그대로 씀)
- Produces: `Runtime.plant_ready -> bool` 속성 — 설비가 다음 차를 받을 수 있음(Task 7이 씀)

- [ ] **Step 1: (a) 다시 만들기 시도** — 12-03 `renew_plant`(`git show 43c33eb -- isaac/cell_runtime/runtime.py`)를 지금 코드에 맞게 넣는다. 초기화 시점은 `plant_spent()`가 처음 참이 된 스텝 다음 앱 업데이트(물리 스텝 밖).
- [ ] **Step 2: GUI 확인 (a)** — `isaac/run.sh --gui`(도메인 197) + `run_cycle.sh --nodes-only`, `amr_task.py auto --in-slot 1` 끝난 뒤 `amr_task.py auto --in-slot 2 --teleport`. 로그를 임시 파일에 남기고 판정만 본다.
  합격: 차 2의 휠 4개 mounted, 체결 DONE, 안착 오차가 차 1과 같은 범위(0.2 mm 안), `hub attachment already exists`·`invalid`·`Traceback` 0건.
- [ ] **Step 3: (a)가 안 되면 (b) 제자리 되돌리기** — 실패 로그에서 남은 것(관절·attachment·텐서 뷰)을 목록으로 만들고 그것만 초기값으로 되돌린다. Step 2 기준으로 다시 확인.
- [ ] **Step 4: 결정 기록** — 고른 방식, 이유, 초기화에 걸린 시간(sim s)을 설계 문서 §6.3과 `docs/troubleshooting/process.md`에.
- [ ] **Step 5: 커밋** — `feat: 차 한 대가 끝나면 B 설비를 (a|b) 방식으로 초기화해 같은 Play에서 다음 차를 장착·체결한다`

### Task 5: 시퀀서가 여러 대를 기다린다

**Files:**
- Modify: `isaac/tools/cell_sequencer.py:130-145, 280-287`
- Test: `isaac/tests/test_pure.py` (판정 함수)

**Interfaces:**
- Produces: `--cars N` 인자(기본 1 → 지금과 같음). `finished(charged: set[int], cars: int) -> bool` (모듈 함수) — 서로 다른 AGV `charging` 보고 수가 `cars`에 닿으면 True.
- 차마다 cycle을 새로 연다(새 B 도킹 = 새 cycle, 지금 cycle 시작 로직 반복).

- [ ] **Step 1: 실패하는 시험 작성** — `test_charging_of_one_car_does_not_finish`: `finished({1}, 2) is False`, `finished({1, 2}, 2) is True`, `finished({1}, 1) is True`
- [ ] **Step 2: 실패 확인** — FAIL
- [ ] **Step 3: 구현** — `charging`이면 `finish` 대신 `charged.add(k)` 후 `finished`일 때만 종료. 시퀀서는 `/amr_<k>/state` 모두를 이미 구독한다(`amr_topics.all_amr_topics`).
- [ ] **Step 4: 통과 확인 + GUI** — Task 4 Step 2 시나리오를 `--cars 2`로 다시 돌려 시퀀서가 차 2 뒤에 끝나는지.
- [ ] **Step 5: 커밋** — `feat: 시퀀서가 --cars 대수만큼 차마다 새 cycle을 열고 마지막 차의 충전 칸 도착에서 끝난다`

---

## 2단계 — AGV 3대 장면과 ROS

### Task 6: 장면·런타임·실행에 AGV 3대

**Files:**
- Modify: `isaac/build_cell_graph.py:86-94, 247-256` (`SCENE_AMRS`를 설정에서, 시작 자세)
- Modify: `isaac/cell_runtime/amr_sim/amr.py` (서 있는 AGV는 라이다·step 쉼)
- Modify: `isaac/run.sh`, `services/amr/run_cycle.sh` (`--agvs 3`)
- Modify: `services/amr/launch/localization.launch.py` (필요하면 map_server 공유)
- Test: `isaac/tests/test_pure.py`

**Interfaces:**
- Produces: 상수 `AGVS_ORDER_MODE = (1, 2, 3)` in `isaac/build_cell_graph.py`; 빌더 인자 `--agvs {1,3}`(기본 1). 3이면 AGV k 시작 자세 = (`CHARGE_BAY_X`, `CHARGE_BAY_YS[k-1]`, π), 1이면 지금 `route["start"]`.
- Produces: `Amr.idle -> bool` — 명령이 0이고 일정 시간 안 움직였으며 B 교대 중이 아님. idle이면 라이다 판정을 건너뛰고 odom/TF는 1 Hz.
- Produces: `run_cycle.sh --agvs 3` → AGV마다 `localization.launch.py namespace:=amr_<k>` + `mission.py`(`-r __ns:=/amr_<k>`, `initial_pose` = 충전 칸 k).

- [ ] **Step 1: 실패하는 시험 작성** — `test_start_poses_order_mode`: 3대 시작 자세가 충전 칸 3개, `--agvs 1`이면 `route["start"]` 하나
- [ ] **Step 2: 실패 확인** — FAIL
- [ ] **Step 3: 구현** — 위 인터페이스. 라이다 prim·발행 노드는 k마다 빌더가 이미 `amr_node`로 만든다(SCENE_AMRS만 바꿈).
- [ ] **Step 4: 통과 + GUI** — `--agvs 3`으로 Play: 충전 칸에 AGV 3대, `ros2 topic list | grep amr_`에 3대 토픽. `amr_task.py --ns /amr_2 auto --in-slot 1 --teleport` 한 번으로 AGV 2가 차 1을 끝까지. 이동 구간 sim/wall을 1대 장면과 비교(5 % 넘게 느리면 원인 찾기, 설계 §6.5).
- [ ] **Step 5: 커밋** — `feat: --agvs 3이면 충전 칸에 AGV 3대를 두고 AGV마다 위치 추정·mission을 띄운다(서 있는 AGV는 라이다를 쉼)`

---

## 3단계 — 게이트 대기와 다음 차 바로 진입

### Task 7: 셀이 게이트 통과 가능을 낸다

**Files:**
- Modify: `isaac/cell_runtime/interlock.py` (판정 함수)
- Modify: `isaac/cell_runtime/runtime.py`, `isaac/build_cell_graph.py` (발행 노드 `GateClear` → `/cell/gate_clear`, Bool latched, 바뀔 때만)
- Test: `isaac/tests/test_interlock.py`

**Interfaces:**
- Produces: `gate_clear(b_agv_x: float | None, exit_x: float, plant_ready: bool) -> bool` — `b_agv_x`는 B를 마지막으로 쓴 AGV의 x(없으면 None = 아직 아무도 안 씀 → plant_ready만 봄). 그 AGV가 `exit_x`를 지났고 `plant_ready`면 True.
- Consumes: `Runtime.plant_ready` (Task 4)

- [ ] **Step 1: 실패하는 시험 작성** — `test_gate_clear_needs_exit_and_ready`: (None, ex, True) → True; (ex − 0.1, ex, True) → False; (ex + 0.1, ex, False) → False; (ex + 0.1, ex, True) → True
- [ ] **Step 2: 실패 확인** — `venvs/app/bin/python -m pytest -q isaac/tests/test_interlock.py` → FAIL
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인**
- [ ] **Step 5: 커밋** — `feat: 앞 차가 출차 지점을 지나고 B 설비가 준비되면 /cell/gate_clear를 낸다`

### Task 8: mission이 게이트 앞에서 기다린다

**Files:**
- Modify: `common/cell/plan.py` (`게이트 대기` 단계, `r.get("gate_wait")`일 때만)
- Modify: `services/amr/mission.py` (`wait="gate"` → `/cell/gate_clear` true까지 정지)
- Modify: `isaac/build_cell_graph.py`(route `gate_wait` = `--agvs 3`일 때 True)
- Test: `isaac/tests/test_pure.py`

**Interfaces:**
- Produces: 단계 `{"name": "게이트 대기", "target": (GATE_HOLD_X, 0, 0), "wait": "gate", "world": True}`가 "입고 통로 회전"과 "게이트" 사이에. 상수 `GATE_HOLD_X` in `common/cell/process.py` = 게이트 x 그대로(−7.5; 앞 차 꼬리와 거리는 Task 10 측정 뒤 조정).
- `gate_wait`가 없으면 경로는 Task 1과 같다.

- [ ] **Step 1: 실패하는 시험 작성** — `test_gate_wait_only_in_order_mode`: 기본 route에는 "게이트 대기" 없음, `gate_wait=True`면 "게이트" 바로 앞에 하나
- [ ] **Step 2: 실패 확인**
- [ ] **Step 3: 구현** — mission은 지금 `wait="B"`(`/wheel_cell/amr_release`)와 같은 방식으로 latched Bool을 기다림. 기다리는 동안 상태 `at_gate`.
- [ ] **Step 4: 통과 확인**
- [ ] **Step 5: 커밋** — `feat: 여러 대 공정에서 AGV가 게이트 앞에서 /cell/gate_clear를 기다린 뒤 B로 들어간다`

---

## 4단계 — 주문 관제

### Task 9: 주문 대기열(순수)

**Files:**
- Create: `services/amr/order_book.py` (옛 `git show 36bf849^:services/amr/order_book.py` 참고)
- Test: `services/amr/tests/test_order_book.py`

**Interfaces:**
- Produces: `OrderBook(max_orders: int = 3)`
  - `admit(order_id: str, in_slot: int = 0) -> Order` — 0이면 다음 칸, 4건째·쓴 칸·중복 id는 `Rejected(message)`
  - `next_to_start(docked: set[int], running: set[int]) -> Order | None` — 진행 중이 없으면 맨 앞 대기, 있으면 진행 중인 마지막 주문이 `docked`에 있을 때만 다음
  - `cancel(order_id) -> bool` — 대기 중만
  - `fail(order_id, message) -> list[Order]` — 그 주문 failed, 대기 중 전부 rejected로 돌려줌(진행 중인 다른 주문은 그대로)
  - `finish(order_id) -> None`, `state() -> dict`(`/cell/order_state` JSON)
  - `Order`: `order_id, slot, stage`(queued|bring|at_gate|in_cell|discharge|done|failed|rejected|canceled)

- [ ] **Step 1: 실패하는 시험 작성** — `test_slots_auto_1_2_3`, `test_fourth_rejected`, `test_next_waits_for_docked`(주문 1 bring 중이면 None, docked {1}이면 주문 2), `test_late_order_starts_now`(주문 1 docked 뒤 admit한 주문 2가 바로 나옴), `test_cancel_only_queued`, `test_failure_rejects_queued_keeps_running`
- [ ] **Step 2: 실패 확인** — FAIL
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인**
- [ ] **Step 5: 커밋** — `feat: 주문 대기열이 칸 1→2→3 배정, 앞 주문 B 도킹 뒤 다음 출발, 대기 주문 취소, 실패 시 대기 주문 거절을 판정한다`

### Task 10: 주문 관제 노드

**Files:**
- Create: `services/amr/ws/src/cn7_fleet_msgs/action/CellOrder.action` (옛 정의 + 피드백 stage 값을 Task 9 `Order.stage`에 맞춤), `CMakeLists.txt`에 추가
- Create: `services/amr/cell_dispatcher.py`
- Modify: `services/amr/run_cycle.sh` (`--agvs 3`이면 디스패처, 시퀀서 `--cars 3`)
- Modify: `isaac/cell_runtime/plant.py:96` (첫 차 배출 감시를 `/amr_1/status` → 모든 AGV status 중 먼저 running인 것)

**Interfaces:**
- Consumes: `OrderBook` (Task 9), `send_teleport` (Task 3), `amr_topic(k, "amr_task")` 액션, `amr_topic(k, "state")`
- Produces: 액션 서버 `/cell/order`, 발행 `/cell/order_state`(String JSON, latched), `/cell/orders_done`(Bool, 모든 주문 끝)
- 흐름: `next_to_start`가 주문을 주면 → `send_teleport(k, route["start"])` 실패 시 주문 failed → bring → 결과 → discharge → `charging`이면 finish. `/amr_<k>/state`의 docked·undocked·at_gate를 stage에 반영.

- [ ] **Step 1: 빌드** — `cd services/amr/ws && colcon build` → `cn7_fleet_msgs` 성공
- [ ] **Step 2: GUI 시험(로그 판정)** — `--agvs 3`, `ros2 action send_goal /cell/order ...`로:
  (1) 주문 1건 (2) 3건 연속: 차 3대 출고 칸 1~3, AGV 1~3 충전 칸 1~3, B 빈 시간 기록 (3) 대기 주문 취소 (4) 4건째 거절 (5) 실패 주입(진단용 비상정지 `/cell/estop`) → 대기 주문 rejected
- [ ] **Step 3: 측정 기록** — 차별 휠 결과, B 빈 시간, 대당 시간(B 도킹 간격), 라이다 감속 횟수를 `docs/troubleshooting/process.md`에. 게이트 대기점 거리(`GATE_HOLD_X`) 조정이 필요하면 여기서.
- [ ] **Step 4: 커밋** — `feat: /cell/order 주문 관제가 주문마다 AGV를 출발점에 옮겨 보내고 앞 차 B 도킹 뒤 다음 주문을 출발시킨다`

---

## 5단계 — 관제 화면·collector·문서

### Task 11: 관제 화면 주문 입력·표시

**Files:**
- Modify: `services/control_tower/app/server.py`, `services/control_tower/app/live.py`, `services/control_tower/app/static/` (주문 버튼·주문 목록·AGV 3대 위치)
- Test: `services/control_tower/app/tests/`

**Interfaces:**
- Produces: `POST /api/order` → `/cell/order` goal(order_id 자동 `CN7-<n>`), 응답 = 수락/거절 사유. 화면 주문 목록은 `/cell/order_state`. AGV 토픽은 `common/amr_topics.py`로(지금 `/amr/...` 바인딩 교체).
- 배치는 `services/control_tower/README.md`의 재설계 방향을 따른다.

- [ ] **Step 1: 실패하는 시험 작성** — `fake_cell.py`로 `/cell/order_state` 3건을 흘렸을 때 API 응답에 주문 3건·stage, `POST /api/order` 4번째는 거절 사유
- [ ] **Step 2: 실패 확인**
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 + 화면 캡처** — 실제 셀(`--agvs 3`)과 붙여 주문 버튼으로 3건 진행을 캡처해 사용자에게 보인다.
- [ ] **Step 5: 커밋** — `feat: 관제 화면에서 주문을 넣고 주문별 진행과 AGV 3대 위치를 본다`

### Task 12: collector 차별 기록

**Files:**
- Modify: `services/collectors/derive.py`, `services/collectors/collector.py`
- Test: `services/collectors/tests/test_derive.py`

**Interfaces:**
- `vehicle` = 주문 slot(1~3), `actor`·`events.source` = `amr_<k>`, 주문 상태 변화는 `events`에 `source="cell_order"`.

- [ ] **Step 1: 실패하는 시험 작성** — 주문 3건 메시지 흐름에서 `runs`/`step_results`에 vehicle 1·2·3이 겹치지 않고, `actor`가 `amr_2`인 줄이 차 2에만
- [ ] **Step 2~4: 실패 확인 → 구현 → 통과**
- [ ] **Step 5: 실제 기록 확인** — Task 10 3건 실행 뒤 `cn7-db-check` 스킬로 DB에 차 3대
- [ ] **Step 6: 커밋** — `feat: collector가 주문 공정의 차 3대를 vehicle·AGV 번호로 나눠 저장한다`

### Task 13: 문서

**Files:**
- Modify: `AGENTS.md`(리플레이·주문 공정 요약 한 줄), `docs/PROCESS_SCENARIO.md`(주문 상태·게이트 인터록·순간이동), `services/amr/README.md`(디스패처·teleport·`--agvs 3`), `docs/TEST_COMMANDS.md`(주문 시험 명령), 설계 문서 상태 → 구현됨

- [ ] **Step 1: 갱신** — 검증한 것과 미검증 항목을 나눠 적는다.
- [ ] **Step 2: 커밋** — `docs: 주문으로 돌아가는 AGV 3대 공정의 상태·인터록·실행 명령을 공정 문서와 README에 정리한다`
