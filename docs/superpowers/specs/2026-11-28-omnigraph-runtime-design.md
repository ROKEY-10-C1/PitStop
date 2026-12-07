# OmniGraph 셀 런타임 구조 변경 설계

## 왜
나중에 장착·체결 로봇팔(RS080N)을 같은 장면에 넣을 때 omnigraph를 갈아엎지 않도록 실행 틀을 먼저 바꾼다.
현재 2단계는 AGV 운동학 경로만 있고, 로직이 ScriptNode 문자열(`sequence.py`)에 통째로 들어 있으며 렌더 프레임(`OnPlaybackTick`)마다 돈다.

## 목표
- **"장면 열고 Play"는 그대로 유지**한다. standalone(`SimulationApp`)으로 가지 않는다.
- 틱을 **물리 스텝**으로 바꾼다. AGV·로봇팔·차가 같은 PhysX 스텝을 쓴다(AGENTS.md 공통 PhysX 스텝).
- 로직을 **저장소 파이썬 패키지**로 옮기고, ScriptNode는 그 패키지를 import해 부르기만 한다.
- 로봇 칸(slot) 틀을 만든다: 명령 받기 → 매 스텝 `update(dt)` → 완료/실패 보고. 지금은 **가짜 로봇**으로 채운다.
- 2단계 AGV 동작(경로, A/B/C 대기, 차 운반, 토픽, Stop 복귀)은 결과가 같아야 한다.

## 비목표
- 실제 로봇팔 제어(`FastenController`, `MountSide`) 이식 — 다음 단계.
- 3단계 공정 상태머신(순서 결정). 순서는 그래프 밖 ROS 노드(`mount_sequencer.py`, `cell_node.py`) 몫.
- `/cmd_vel` 추종 AGV 구동.

## 방법 비교 (선택: 1)
1. **얇은 그래프 + 저장소 패키지 (선택)** — 기존 로봇팔 코드(약 2,400줄)를 나중에 그대로 import 가능. 대가: Isaac PC에 저장소 경로가 있어야 함.
2. ScriptNode 문자열에 로봇 노드 추가 — 지금은 싸지만 기존 코드 재사용 불가.
3. standalone 통합 앱 — `CellEnv` 재사용 쉬우나 "열고 Play"가 사라짐.

## 구조
```text
omnigraph/
  build_cell_graph.py      빌더: 레이어·그래프 생성 (그대로, 노드 구성만 바뀜)
  scripts/node.py          ScriptNode 본문 1개: sys.path에 저장소 추가 → cell_runtime.compute(db)
  cell_runtime/
    __init__.py            compute(db)/cleanup(db): 그래프별 Runtime 생성·버전 바뀌면 reload
    runtime.py             Runtime: ROS 입력 읽기 → amr.step → robots.update → 출력 쓰기, Stop 리셋
    amr.py                 지금 sequence.py의 경로·적분·carry·write (동작 동일)
    robots.py              RobotSlot 기본형 + FakeRobot
    io.py                  그래프 노드 attribute 읽기/쓰기 도우미 (`:` 필드 이름 포함)
```
- ScriptNode는 3개(Latch/Events/Sequence) → **1개(Runtime)**. 구독 노드 출력은 Runtime이 매 스텝 직접 읽는다.
  `builtins` 공유 상태는 없앤다(한 노드라 필요 없음).
- 빌더는 `ROUTE` 값을 `cell_runtime/route.json`으로 써 두고 Runtime이 읽는다(문자열 주입 대신).
- 저장소 경로: 빌더가 ScriptNode에 `CN7_REPO` 경로를 상수로 넣는다(기본 `/tmp/cn7_build`).

## 틱
- `OnPlaybackTick` → 물리 스텝 노드(`isaacsim.core.nodes.OnPhysicsStep`, Isaac 5.1에서 이름 확인 필요).
- 모든 실행(구독 처리, Runtime, 발행)이 물리 스텝 하나에서 돈다. 발행 주기가 너무 높으면 Runtime이 발행 노드 execIn을 N 스텝마다만 켠다.

## 로봇 칸
- 토픽 계약은 기존 `wheel_mount_sim/ros2_config.py`를 따른다(std_msgs/String):
  - 장착: `/mount_robot/<side>/cmd` `"<wheel>:<step>"` → `/mount_robot/<side>/state` `"<wheel>:<step>:done|fail:<r>|busy"`, side = left|right
  - 체결(제안, 같은 형식): `/fasten_robot/<side>/cmd` → `/fasten_robot/<side>/state`
- `RobotSlot`: `request(cmd)`, `update(dt)`, `state` / 바쁠 때 새 명령엔 `busy` 응답.
- `FakeRobot`: 명령을 받으면 단계별 고정 시간(설정값) 뒤 `done`. 실제 로봇은 같은 틀로 `update(dt)` 안에서 `FastenController.update(dt)` 등을 부르게 된다.

## 검증
- Isaac PC에서 빌드 → Play: 2단계와 같은 로그 순서(picked → docked A/B/C → undocked → placed), 경고 없음.
- 이 PC에서 `/amr/state`, `/ground_truth` 수신.
- `ros2 topic pub /mount_robot/left/cmd std_msgs/String "data: FL:pick"` → `/mount_robot/left/state`에 `FL:pick:done`.

## 빌더 몫으로 남김
- 물리 스텝 주기와 발행 간격 수치, FakeRobot 단계별 시간, 체결 로봇 수(좌우 2대 가정).

## 결과 (2026-11-28, Isaac PC 10.10.0.1, Isaac Sim 5.1)
- 순수 시험 6개 통과. 빌드 → Play: picked → docked A/B/C → undocked → placed → 시작 자리, 오류 없음. Stop 시 AGV·차 3대 원위치.
- 로봇 칸: 명령 주입 시 `FL:pick:done`, `RR:tighten:done`(2 s), 바쁠 때 `RL:tighten:busy`, 각 1번만 발행.
- 구현 중 바뀐 점: 발행 여부는 exec 출력 대신 bool 출력 + Branch(ScriptNode는 실행 출력 1개만 허용),
  물리 스텝 틱은 on-demand 그래프 필요, ScriptNode 전역 이름공간 공유 → 노드별 값은 함수 기본값,
  예전 pyc를 읽는 문제 → 빌드마다 `__pycache__` 삭제. 장면에 PhysicsScene이 없어 새로 만듦.
- 미검증: 이 PC에서 ROS로 로봇 cmd를 보낸 응답(구독 경로), 성능 측정.
