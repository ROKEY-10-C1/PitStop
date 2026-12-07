# OmniGraph 셀 런타임 구조 변경 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** omnigraph 로직을 저장소 패키지 `omnigraph/cell_runtime/`로 옮기고, 물리 스텝 틱과 로봇 칸(가짜 로봇)을 추가한다. "장면 열고 Play"는 유지.

**Architecture:** 빌더가 얇은 ScriptNode를 만든다. 틱 노드 1개(`Runtime`)와 구독 노드마다 수신 노드(`Rx_<이름>`) 1개씩이다. 노드는 `cell_runtime`을 import해 `compute`/`receive`만 부른다. 상태는 `builtins._cn7_runtime[graph]`의 `Runtime` 하나가 갖는다.

**Tech Stack:** Isaac Sim 5.1 OmniGraph(action graph), isaacsim.ros2.bridge, omni.graph.scriptnode, pxr.

**Spec:** `docs/superpowers/specs/2026-11-28-omnigraph-runtime-design.md`

## Global Constraints
- 로컬 PC에서 코드 실행 금지. 검증은 Isaac PC(10.10.0.1:8226, `/tmp/cn7_build`)에서만.
- 장면 열고 Play로 동작. standalone 금지. 원본 `scene/wheel_cell.usda` 수정 금지.
- ROS domain 102. 로봇 토픽은 std_msgs/String, `"<wheel>:<step>"` → `"<wheel>:<step>:done|fail:<r>|busy"`.

## Review Focus
- 같은 문자열 명령이 두 번 와도(재시도) 두 번 처리돼야 한다 → 수신은 구독 노드 execOut 기준(값 비교 아님).
- 상태 토픽(`/amr/state`, 로봇 state)은 바뀔 때만 한 번 발행해야 한다. 매 틱 재발행하면 시퀀서가 done을 여러 번 받음.
- `/wheel_cell/amr_release`가 실제로 대기 해제에 쓰여야 한다(기존 events.py는 release를 events 목록에 넣는 버그).
- Stop → Play 반복 시 상태·차 위치·로봇 칸이 처음으로 돌아가야 한다.
- 다시 빌드하면 예전 Runtime(타임라인 구독 포함)을 닫고 새 코드로 바뀌어야 한다.

---

### Task 1: 순수 로직 모듈 (`plan.py`, `robots.py`)
**Files:** Create `omnigraph/cell_runtime/plan.py`, `omnigraph/cell_runtime/robots.py`, `omnigraph/tests/test_pure.py`
- `plan.py`: `wrap(a)`, `clamp(v, limit)`, `make_plan(route) -> list[dict]` (sequence.py에서 그대로 옮김).
- `robots.py`: `parse_cmd(text) -> (wheel, step) | None`; `FakeRobot(name, durations: dict)`:
  `request(text) -> str | None` (바쁘면 `"<w>:<s>:busy"`, 형식 오류면 `"?:?:fail:format"`), `update(dt) -> str | None` (시간이 다 되면 `"<w>:<s>:done"`), `reset()`.
- 테스트: plan 단계 수 24, A/B/C wait 순서; FakeRobot busy/done/재요청/reset.
- [ ] Isaac PC에서 `python -m pytest`가 아니라 isaac_run으로 테스트 함수들을 호출해 PASS 확인.

### Task 2: AGV 모듈 (`amr.py`, `graph_io.py`)
**Files:** Create `omnigraph/cell_runtime/amr.py`, `omnigraph/cell_runtime/graph_io.py`
- `GraphIO(graph)`: `get(path)`, `set(path, value)` (실패 시 경고 1회), `fire(output)` 표시용 집합.
- `Amr(stage, route, io)`: sequence.py의 `Sequence`에서 그래프 공유상태를 빼고, 입력을 인자로 받는다.
  `reset()`, `step(dt, work, release, events) -> list[str]`(이번 스텝에 바뀐 발행 노드 이름), `write()`.
- release는 `release` 최신 문자열로 판정(버그 수정).

### Task 3: Runtime + 진입점 (`runtime.py`, `__init__.py`)
- `Runtime(graph, config)`: inbox(`receive(name, value)`), `step(dt) -> set[str]`(켤 발행 exec 출력), STOP 구독 → `reset()`.
- `__init__.compute(db, version, config_path)`, `receive(db, version, config_path, name)`, `cleanup(db)`; 버전이 바뀌면 이전 Runtime `close()`.

### Task 4: 빌더
**Files:** Modify `omnigraph/build_cell_graph.py`; Create `omnigraph/scripts/node.py`; Delete `scripts/latch.py`, `events.py`, `sequence.py`
- 설정을 `scene/cell_runtime.json`에 저장. 로봇 4칸: `mount_left/right`, `fasten_left/right`.
- 틱: `isaacsim.core.nodes.OnPhysicsStep`이 있으면 사용(+`IsaacReadSimulationTime`), 없으면 `OnPlaybackTick`으로 대체하고 경고.
- PhysicsScene 없으면 덧씌움 레이어에 정의.
- 발행: 포즈(Truth/Odom/Tf)는 매 틱, 상태·로봇 state는 Runtime의 동적 exec 출력 `outputs:tx_<노드>`로 바뀔 때만.

### Task 5: Isaac 검증 + 문서
- 빌드 → Play: picked → docked A/B/C → undocked → placed, 경고 없음. 로봇 cmd → state done.
- README 구조·실행 갱신, 설계 문서 결과 반영.
