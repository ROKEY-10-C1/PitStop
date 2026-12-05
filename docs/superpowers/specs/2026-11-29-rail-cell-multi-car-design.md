# 레일 셀 차 여러 대 연속 처리 (AMR 3대) — 설계

- 날짜: 2026-11-29
- 대상: `omnigraph/` 레일 셀(그래프 런타임 `cell_runtime/`, 시퀀서 `tools/cell_sequencer.py`), `cn7_common/` 변경 최소
- 상태: 설계(2026-12-04 개정, 0절). 구현 전. Isaac PC 시험 전

## 0. 개정 (2026-12-04) — 이 절이 아래 본문보다 우선한다

사용자 의도: AMR이 B에서 장착·체결을 끝내고 나가면 다음 AMR이 바로 B로 들어오는 **조립 라인식 연속 처리**. 아래 본문(2026-11-29)의 구간 예약·설비 재생성(R1)·시퀀서 사이클 반복·DB 수집 설계는 그대로 쓰되 다음을 바꾼다.

1. **경로 이름**: `omnigraph/`→`isaac/`(`isaac/cell_runtime/`, `isaac/tools/cell_sequencer.py`), `cn7_common/`→`common/`, `collectors/`→`services/collectors/`(12/03 폴더 재구성).
2. **접근은 B안(바깥 ROS가 AMR을 모는 방식)이 현재 구조다.** AMR마다 `services/amr/mission.py`가 `/amr_<k>/`로 돌고 `amr_task`로 명령을 받는다(`Fleet`을 Isaac 안에 두는 A안은 폐기). 따라서:
   - 구간 예약의 소유자는 `cell_sequencer`(공정 순서·허가를 맡는 층, `docs/RUNTIME_STRATEGY.md`)다. `amr.py`에 두지 않는다.
   - 구간 허가는 기존 `/wheel_cell/amr_release`와 짝이 되는 토픽으로 주고받고, `mission.py`가 구간 경계 step 앞에서 허가를 기다린다(`check_abort`·`wait` 안에서). 구간 경계는 `common/cell/plan.py`의 step `zone` 키와 상수 한 곳에서 관리한다.
   - 락 대기는 정상 대기다. 시간 제한 fault로 세지 않고 status에 별도 사유(`waiting_zone`)로 올린다(과거 `e67008f`).
   - 실패한 AMR의 락은 반드시 풀린다(실패 시 차·AMR 제거 정책과 함께).
3. **"주문은 없다"(RUNTIME_STRATEGY 1.1)**: 차 번호는 `amr_task`의 `in_slot`과 `/amr_<k>/work_station`의 `cycle`로 구분하고 `CellOrder`는 두지 않는다. 본문의 `order` 기반 서술은 이에 맞춰 읽는다. `mission.py`의 `bring`이 지금 입고 칸 1번만 받는 제한을 푼다.
4. **게이트 앞 대기 결정**: 다음 AMR은 B 직전(게이트 앞)에서 대기하다 B 진입 허가를 받는다(대기 지점 = 마커 `fine_dock` 시작 전, `world=False` 구간 앞). B 진입 허가 조건은 ① 앞 차가 B를 벗어남 ② 두 캐리지 시작 위치 복귀·체결 로봇 PARK ③ 설비 재생성 완료(`ready`) ④ 다음 차용 타이어가 B1에 도착.
5. **동시 주행**: 본문의 한 방향 고리 + "다음 구간 예약 후 지금 구간 해제" 규칙이 교착을 막는다. 서쪽 통로·입고 통로·게이트·동쪽 복귀 통로는 서로 다른 AMR이 동시에 쓸 수 있어야 라인 효과가 난다.
6. **구현 순서(위험 큰 것부터)**: (a) Play 중 설비 재생성(R1)이 PhysX에서 되는지 Isaac PC에서 짧게 시험 → 안 되면 R2 (b) 시퀀서 사이클 반복·AMR별 상태 (c) 구간 허가 토픽과 `mission.py` 대기 (d) `bring` 다중 칸 (e) collector 차 번호·실행 끝 규칙(5.7) (f) 공정 문서·AGENTS.md 요약 갱신(공통 시나리오가 바뀌므로 구현과 함께).
7. **미확정(사용자 확인)**: 차 수(제안 3 = `AMR_COUNT`), 타이어 배출 시점(지금은 `amr_task` 시작 때 첫 차만 배출하므로 다음 차 배출 규칙이 필요), 출고 칸 번호(5.4).

## 1. 의도

지금 레일 셀은 Play 한 번에 차 한 대(입고 칸 1 → B → 출고 칸 1)만 처리하고 끝난다. 입고 칸 3대를 **AMR 3대**가 나눠 맡아 연속으로 처리하게 한다.
목적(사용자): AMR 3대로 차 여러 대를 처리한다. 성공은 아래처럼 본다(제안, 확인 필요).

- 3대 모두 4바퀴 장착·체결 후 출고 칸 받침대에 남는다(AGENTS.md: 차 k는 같은 번호의 출고 받침대).
- 멈춤·설비 오류·AMR끼리 겹침 없이 끝난다.
- **대당 사이클(택트)**을 잰다: B 도킹 → 다음 차 B 도킹 간격. 한 대 기준(2026-11-29 run5, `choongman/data/2026-11-29_rail_cell_B/BASELINE.md`)과 비교한다.

## 2. 목표 / 비목표 / 실패로 볼 것

- 목표: 차 3대 연속, AMR 3대, B 하나에서 차례로 작업, 대당 시간 기록
- 비목표:
  - 나머지 두 AMR의 물리 주행(바퀴·마찰). B에 도킹한 한 대만 물리 설비로 교대한다(지금과 같음)
  - 바깥 ROS 관제(`amr_part` mission.py)가 AMR 3대를 모는 것 — 나중 단계(접근 B, 아래)
  - B 두 곳 이상, 무한 연속 생산, 차종 섞기
- 실패로 볼 것(돌아가도):
  - 한 대 기준보다 차 한 대의 장착·체결 결과가 나빠지는 것(설비를 새 차마다 깨끗이 되돌리지 못함)
  - AMR끼리 같은 통로 칸을 동시에 쓰거나, 차를 실은 AMR이 다른 차 밑을 지나가는 것
  - 다음 차가 들어오며 앞 차의 휠·너트·관절이 남아 오류("A hub attachment already exists")

## 3. 지금 구조 (확인한 것)

- AMR: `cell_runtime/amr.py` `Amr` 한 대, 경로 `plan.py make_plan`(입고 칸 1만 `slot_x[0]`, 출고 칸 1). 운동학으로 움직이고 B 도킹 때 `enter_plant()`로 물리 설비와 교대, 언도크 때 `leave_plant()`
- 물리 설비: `plant.py CellPlant`. Play 뒤 `build()`가 session 아래 live 레이어에 `CellEnv`(차 1대를 B에 미리 세움, 허브 seed, 타이어 공급, 장착 로봇 2대)를 만들고 `bind()`가 텐서 뷰·`MountSide`·`FastenController`를 만든다. 체결은 너트·휠을 허브에 FixedJoint로 붙인다(`/World/FastenedJoints/<corner>`)
- 되돌리기: `runtime.py Runtime.clear_plant()`(live 레이어 떼기, `SESSION_ROOTS` 아래 session 변경 지우기)와 `reset()`이 Stop 때 설비를 지우고 다음 Play 첫 스텝에 새로 만든다. 시험된 경로(시퀀서도 재시작을 따라감)
- 시퀀서: `cell_sequencer.py`가 `/amr/work_station` B를 받으면 좌우 8단계를 보내고, 후륜 체결 뒤 B 허가, `placed`면 끝(`code 0`)
- 장면: 입고 칸 3개 `BUFFER_SLOT_X = (-3.12, 0, 3.12)`, 차 3대 `LeftVehicleBuffer/Vehicle_0~2`, AMR 충전 칸 3개 `CHARGE_BAY_YS`(서쪽 통로 끝 옆)
- 통로는 한 방향 고리: 입고 통로(y +bay_y) → 게이트 → 셀 줄(y 0, B) → 전방 출차 → 동쪽 복귀 통로 → 출고 통로(y −bay_y) → 서쪽 통로 → 입고 통로
- 버퍼 순서(사용자 결정, 메모리 amr-buffer-pickup-layout): 입고 1→2→3(통로 쪽부터), 출고는 먼 칸부터. 차를 실은 AMR은 다른 차 밑을 못 지나간다

## 4. 접근

| | 방식 | 장점 | 단점 |
|---|---|---|---|
| **A (선택)** | 그래프 런타임이 AMR 3대를 정해진 경로 + 구간 예약 규칙으로 돌린다 | 지금 `amr.py`를 늘리면 됨, 사이클 재기 쉬움, B 경계(도킹·허가 토픽)는 그대로 | 실제 관제 로직과 따로 |
| B | 바깥 ROS 관제(`amr_part`)가 3대에 명령, 시뮬은 따라가기 | 나중 계획(Isaac AMR을 ROS로 구동)과 맞음 | AMR 담당 작업 선행, 지금 바로 못 함 |

- A를 고른 이유: 지금 목적(여러 대 연속·택트)은 A로 충분하고, B 경계를 ROS 메시지로 두므로 나중에 B로 바꿀 때 AMR 이동 부분만 바꾼다. **방식 선택은 내 판단(사용자는 "설계 먼저")**

차가 바뀔 때 물리 설비 되돌리기:

| | 방식 | 장점 | 단점 |
|---|---|---|---|
| **R1 (선택)** | 앞 차 언도크·캐리지 P0 뒤 `clear_plant()` + 새 `CellPlant`(다음 차 seed)로 다시 만든다 | Stop→Play에서 이미 도는 경로 재사용, 남는 관절·너트 없음 | 다시 만들기 시간(실제 시간 몇 초 + 바인드 3스텝), Play 중 PhysX 재파싱 |
| R2 | 그 자리에서 되돌리기: 휠·타이어 순간이동, 관절 지우기, 로봇·체결 상태 초기화, 매거진 재장전 | 빠름 | 되돌릴 상태가 많아(타이어 공급, 그리퍼, 판정 기록, 매거진) 빠뜨리기 쉬움 |

- R1을 고른 이유: 다음 AMR이 입고 칸에서 B까지 오는 동안(수십 초) 다시 만들면 사이클을 늘리지 않고, 시험된 경로라 결과가 한 대 기준과 같아야 한다. **내 판단**

## 5. 설계 (A + R1)

### 5.1 AMR 3대

- `Amr` 한 대 → `Fleet`(AMR 3대 목록). 각 AMR은 지금 `Amr`의 운동학·차 운반·장면 반영을 그대로 쓰고 `index`(경로 단계), `pose`, `carried`를 따로 가진다
- 보이는 AMR: `/World/RosAmr` 하나 → `/World/RosAmr_0~2`(같은 원본 `AMR_SOURCE` 참조, 빌더가 만든다)
- 시작 자리: 충전 칸 3개(`CHARGE_BAY_X`, `CHARGE_BAY_YS`, 서쪽 통로 남쪽 끝 옆). 각 AMR의 경로 = 충전 칸 → 서쪽 통로(북쪽으로) → 입고 통로 → 입고 칸 k → 게이트 → B → 출차 → 동쪽 복귀 → 출고 통로(서쪽으로) → 출고 칸 → 출고 통로 서쪽 끝 → 충전 칸
  - 서쪽 통로는 지금 경로에서도 빈 AMR이 북쪽으로만 지나간다(출고 → 시작 자리). 충전 칸에서 나오는 AMR도 북쪽으로 가므로 고리는 한 방향을 유지한다. 마지막에 충전 칸으로 돌아갈 때는 출고 통로 서쪽 끝에서 바로 들어가 서쪽 통로를 거꾸로 타지 않는다
  - 한 AMR은 차 한 대만 맡는다(3대 × 1회). 여러 바퀴 도는 반복 운전은 비목표
- 맡는 차: AMR k(0,1,2) → 입고 칸 k+1의 차 → 출고 칸(번호 규칙은 5.4)
- 출발: AMR 0부터 차례로. AMR k+1은 AMR k가 입고 칸을 떠나 게이트 쪽으로 간 뒤 출발(아래 예약이 막는다)

### 5.2 구간 예약 (겹침 막기)

통로 고리를 구간으로 나누고, 한 구간은 한 AMR만 쓴다. 들어가기 전에 예약하고 나가면 푼다.

| 구간 | 내용 |
|---|---|
| `charge_k` | 충전 칸 k (자기 것) |
| `west` | 서쪽 통로 (충전 칸 ↔ 입고 통로 끝) |
| `in_aisle` | 입고 통로 + 입고 칸 진입·집기 |
| `gate` | 게이트 → B 앞 |
| `B` | B 정차점 (작업 중 한 대) |
| `exit` | 전방 출차 → 동쪽 복귀 통로 |
| `out_aisle` | 출고 통로 + 출고 칸 진입·내려놓기 |

- 예약을 못 하면 그 구간 앞 점에서 멈춰 기다린다(속도 0, 로그 한 번)
- B는 물리 설비가 "준비됨"(5.3)일 때만 예약된다 → 다음 차는 게이트 앞에서 기다린다
- 교착 없음: 고리가 한 방향이고, 다음 구간을 먼저 예약한 뒤 지금 구간을 푼다(구간 수 > AMR 수)
- 차를 실은 AMR이 다른 차 밑을 지나지 않는지: 입고 1→2→3은 앞 칸이 비어 있어 괜찮다. 출고는 5.4

### 5.3 B와 물리 설비

- 도킹: 지금처럼 B 도착 → `enter_plant()`. `CellPlant`가 그 AMR·그 차를 맡는다(`plant.order`)
- 언도크 → `leave_plant()` → 그 AMR은 출차. 설비 상태 `draining`
- 되돌리기 조건: 앞 AMR이 `exit` 구간으로 나갔고, 양쪽 캐리지 P0, 체결 로봇 PARK
- 되돌리기(R1): 물리 스텝 밖(앱 업데이트 콜백)에서 `clear_plant()` → `CellPlant(seed = 기본 seed + 차 번호)`(차 1 = seed 1로 한 대 기준과 같음) → `schedule_build()`. 바인드까지 끝나면 `ready`. 그 뒤에 B 예약이 풀린다
- 앞 차의 보이는 차(`Fitted` 휠·너트)는 출고 칸에 그대로 남는다(지금 `leave_plant`와 같음)

### 5.4 출고 칸 번호

- AGENTS.md: 차 k는 같은 번호의 출고 받침대. 메모리: 출고는 먼 칸부터 채움(차를 실은 AMR이 이미 놓인 차 밑을 못 지나감)
- 제안: 출고 칸 번호를 동쪽 복귀 통로에서 먼 쪽부터 1, 2, 3으로 본다 → 차 1이 가장 먼 칸, 차 3이 가장 가까운 칸. 지금 코드의 출고 칸 1(`slot_x[0]`, 서쪽 끝)이 동쪽에서 가장 멀므로 차 1의 자리는 그대로이고, 차 2·3은 `slot_x[1]`, `slot_x[2]`
- **확인 필요(사용자):** 위 번호가 공정 문서의 번호와 같은지

### 5.5 시퀀서

- 지금: 한 사이클 후 `placed`로 끝. 바꿈: `cycle`(차 번호)마다 사이클을 처음부터(이미 있는 `reset_cycle()`)
  - `/amr/work_station`이 새 `cycle`의 B를 보내면 `reset_cycle()` 후 같은 8단계
  - `--cars N`(기본 3): N번째 차가 `placed`면 `code 0`으로 끝
- 메시지 형식은 그대로(`amr`, `order`, `cycle`, `station`). `amr`은 `amr_0~2`, `order`는 차 번호

### 5.6 기록

- 런타임 로그·출력에 차마다: 입고 칸 출발, B 도킹, B 허가, 언도크, 출고 칸 placed 시각, 설비 다시 만들기 걸린 실제 시간
- 택트 = B 도킹 간격. `choongman/data/`에 한 대 기준과 같은 표(milestones)로 남긴다

### 5.7 DB 수집 (collectors, 2026-11-30 추가)

표 구조(`collectors/schema.sql`)는 그대로 쓴다. `step_results`·`wheel_results`·`recordings`에 `vehicle` 열이 있고 기본키에도 들어 있어 차가 여러 대여도 줄이 겹치지 않는다. 데이터 양도 차 1대에 수백 줄이라 문제없다. 바꿀 것은 수집 로직(`collectors/derive.py`)과 토픽 계약이다.

| 지금 (한 대) | 여러 대에서 생기는 문제 | 바꿈 |
|---|---|---|
| `VEHICLE = 1` 고정(`derive.py`) | 모든 줄이 차 1번으로 들어간다 | 차 번호 = `/amr/work_station`의 `order`(5.5). 로봇 명령에는 차 번호가 없으므로 **B `docked`부터 B 허가까지 받은 로봇 cmd/state는 그때 B에 있는 차 것**으로 본다(B는 한 번에 한 대, 차는 셀을 거꾸로 지나가지 않음) |
| `/amr/state` `charging`(또는 `fault`)이면 실행 끝 | 첫 AMR이 충전 칸에 들어가는 순간 실행이 끝나 뒤 차 기록이 잘린다 | AMR 하나의 `charging`은 그 AMR의 `return` 구간만 닫는다. 실행 끝 = `cars`대가 모두 충전 칸 주차, 또는 `fault`, 또는 `/clock` 되감기(Stop) |
| `/amr/state` 하나, `actor="amr"` | 세 AMR의 상태가 한 토픽에 섞여 누구 것인지 모른다 | 상태에 AMR 번호를 싣는다. 이름공간(`/amr_0/state` …)이나 JSON(`{"amr","order","state"}`) 중 구현 때 정한다(추천: 이름공간. 지금 문자열을 받는 시퀀서·모니터·collector가 덜 깨진다). DB `actor`·`events.source`에는 `amr_0~2`를 넣는다(TEXT라 열은 그대로) |
| `cars=1` | — | `cars=1`이면 차 번호 1, 실행 끝 규칙이 지금과 같은 결과여야 한다(collector 시험 유지) |

- 선택: 차마다 한 줄인 `vehicles` 표(실행, 차 번호, 입고 칸, 맡은 AMR, B 도킹·허가 시각, 사이클 s). 택트 분석이 쉬워지지만 `step_results`의 AMR 구간으로도 계산할 수 있어 필수는 아니다.
- 시스템 모니터도 같은 문제를 적어 두었다(`system_monitor/README.md` "로봇·레일 응답에는 차량 ID가 없습니다"). 같은 차 번호 규칙을 쓴다.

## 6. 바꿀 파일 (예상)

- `omnigraph/cell_runtime/amr.py`: `Fleet` + AMR별 상태, 구간 예약
- `omnigraph/cell_runtime/plan.py`: `make_plan(route, slot, home)` — 칸·시작 자리 인자. 기존 `make_plan(route)`는 차 1·지금 시작 자리로 같은 결과(순수 시험 유지)
- `omnigraph/cell_runtime/runtime.py`: 설비 되돌리기(5.3) 호출, 차 번호·seed
- `omnigraph/cell_runtime/plant.py`: `order`·`seed` 인자, `draining` 상태
- `omnigraph/build_cell_graph.py`: 보이는 AMR 3대, 충전 칸 시작 자리, 설정에 `cars`(기본 1 → 지금과 같음)
- `omnigraph/tools/cell_sequencer.py`: 사이클 반복, `--cars`
- `omnigraph/tests/test_pure.py`: 다대 경로·구간 예약 순수 시험(교착 없음, 칸 순서)
- `collectors/derive.py`: 차 번호(B 도킹 기준), AMR별 구간, 실행 끝 규칙(5.7). `collectors/tests/`: `cars=1` 결과 유지 + 3대 순서 시험
- `cn7_common/contract.py`: AMR 상태 토픽 이름(이름공간을 쓰면)
- 문서: `omnigraph/README.md`, `docs/PROCESS_SCENARIO.md`, AGENTS.md 요약(공통 시나리오가 바뀌면)

`cars` 기본값을 1로 두면 지금 동작(한 대, B 시작 옵션 포함)이 그대로다.

## 7. 시험 (Isaac PC)

1. 순수 시험: 경로 3대·구간 예약·칸 순서
2. `cars=1`: run5와 같은 결과(B 허가 109.3 s 근처, 4바퀴)
3. `cars=3`, B 시작 없이 충전 칸에서: 3대 placed, 겹침 없음, 대당 택트, 차마다 4바퀴 장착·체결
4. 차 2·3의 장착·체결이 차 1과 같은 수준인지(설비 되돌리기 검증)

## 8. 남은 것 / 위험

- Play 중 설비 다시 만들기: 처음 만들기는 Play 뒤에 이미 하지만, 지우고 다시 만드는 것은 Stop 없이 한 적이 없다. 텐서 뷰(`sim_view`)·관절 묶음을 새로 만들 때 PhysX가 받아들이는지 먼저 짧게 시험(위험 1순위). 안 되면 R2로
- 다시 만들기 동안 다음 AMR이 게이트에서 기다리는 시간 → 택트에 들어감
- 출고 칸 번호(5.4) 사용자 확인
- 보이는 AMR 3대 중 물리 설비로 교대한 AMR을 숨기는 처리(`_visible`)를 AMR별로
- `omnigraph/`는 다른 PC에서도 바꾸는 중 → 구현 전 pull, 범위 공유
