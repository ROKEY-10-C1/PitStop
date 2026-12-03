# 주문 주도 공정과 AMR 여러 대 — 구현 계획 (2026-12-02)

관제가 주문(액션)을 보내면 공정이 진행된다. 주문마다 AMR이 시작 지점에 생기고, 4바퀴 체결이 끝나(B 허가) 다음 주문이
있으면 다음 AMR이 바로 출발한다(AMR 최대 2대 동시 이동). 주문은 최대 3건(입고 칸·출고 칸·충전 칸 각 3개).

## 사용자 결정 (2026-12-02)

| 항목 | 결정 |
|---|---|
| 명령 | ROS 액션 `/cell/order` (`cn7_fleet_msgs/action/CellOrder`). 취소·실패 결과를 표준으로 돌려준다 |
| AMR | 주문마다 시작 지점(입고 통로 끝)에 생성. 끝난 AMR은 그 주문의 충전 칸에 남는다 |
| 다음 주문 시작 | 앞 주문의 AMR이 B에서 나가(`/amr_<k>/state` = `undocked`) B가 비는 순간(2026-12-03 결정) |
| 입고 차 | 장면의 입고 차 3대를 1 → 2 → 3, 출고는 같은 번호 |
| 토픽 | 모든 AMR을 `/amr_<k>/...`로 통일하고 collector·시스템 모니터도 고친다 |
| 실패 | 주문은 `failed`로 끝나 없어지고, 그 차와 AMR도 장면에서 없앤다 |
| 주문 수 | 최대 3건(4건째부터 거절) |
| 끝 | 주문 3까지 완료되면(3번 AMR 충전 칸 도착) Isaac Sim을 종료한다 |

## 1단계 — 주문 액션 (구현됨)

- `services/amr/ws/src/cn7_fleet_msgs/action/CellOrder.action`: goal `order_id, in_slot, out_slot`, result `success, code(done·rejected·failed·canceled), message, stage, in_slot, out_slot, charge_slot`, feedback `stage, queue_position, leg, leg_index, leg_count`
- `services/amr/cell_dispatcher.py`: 액션 서버. 받은 순서대로 시작, 주문 k를 AMR k 미션(`/amr_<k>/amr_task`)에 bring → discharge. 앞 AMR이 B를 나가면 다음 주문 시작(동시 진행). 상태 `/cell/order_state`(latched JSON)
- `services/amr/order_book.py`: 칸 배정(1→2→3), 중복·칸 없음 거절, 실패·진행 중 취소 시 대기열 막힘. 시험 `services/amr/tests/test_order_book.py`
- `services/amr/cell_order.py`: 클라이언트(Ctrl+C = 취소). `services/amr/run_cycle.sh --wait`(주문 대기), `--orders "A B"`
- 지금은 AMR 1대 기준이라 주문 1건만 끝까지 간다.

## 2단계 — AMR k대 토픽 분리 (`/amr_<k>/`) (구현됨, Isaac 미시험)

- 이름 규칙 한 곳: `common/amr_topics.py`(`amr_topic(k, name)`, `split_amr_topic`, `AMR_COUNT` 3). 시험 `common/tests/test_amr_topics.py`
- Isaac 그래프: AMR 노드 토픽을 `amr_1/…`(빌더 `AMR_K` = 1, 3단계에서 k개). mission·scan_merge·AMCL·map_server·라이다 정적 TF는
  네임스페이스 `/amr_<k>`, TF는 `/amr_<k>/tf`(프레임 이름 map·odom·base_link 그대로). 지도는 공용 `/map`이 아니라 `/amr_<k>/map`
  (Jazzy `localization_launch.py`를 네임스페이스째 띄우는 편이 단순해서. AMR마다 map_server 하나)
- `run_cycle.sh`: `namespace:=amr_1`, mission·lane_trace에 `-r __ns:=/amr_1 -r /tf:=tf -r /tf_static:=tf_static`
- mission 이어서 하기 파일은 AMR마다 `services/amr/state/amr_<k>.json`
- 디스패처는 `/amr_1/amr_task`(`AMR_K` = 1, 4단계에서 주문마다 k). 시퀀서는 AMR 1~3의 `work_station`·`state`를 모두 구독
- collector: AMR 1~3의 `state`·`work_station`·`safety`(이벤트 원천 이름은 그대로 `amr`). 시스템 모니터: AMR 1 신호 ID는 그대로
  (`wire.station`·`wire.amr`·`wire.amr_fb`, 토픽만 `/amr_1/…`), AMR 2·3은 `wire.<신호>.amr_<k>`. 저장된 옛 `/amr/…` 토픽은
  불러올 때 기본값으로 바꾼다. 액추에이터 수집 `station_topic` → `station_topics`(3개). B 차량을 실은 AMR의 상태만 그 차에 쓴다
- Isaac 시험 통과(2026-12-03, 10.10.0.1, 도메인 103, 헤드리스 `services/amr/run_cycle.sh`, main 4ec51d7, 로그 `~/cn7_amr_logs/order_4`):
  주문 CN7-001 → `/amr_1/…` 토픽으로 picked → docked(도킹 0.03 mm) → undocked → placed → charging, **결과 `done`**(입고 1 → 출고 1, 충전 칸 1).
  RESULT `route_done`, sim 345.6 s, 실제 1170 s(x0.29), 휠 4개 mounted, 후륜 체결 RL·RR DONE(너트 5, 안착 오차 0.12·0.08 mm)
- 시험 중 알게 된 것:
  - 첫 두 시도는 비전 노드 무응답(`wheel vision failed`, 배출구 판별 timeout)으로 B 허가가 안 나가 `discharge timeout`. 원인은 10.10.0.1 복제본에
    `isaac/run.sh`의 `ROS_DOMAIN_ID=CN7_ROS_DOMAIN` 맞춤(fce1ffc)이 없어 Isaac 안 rclpy가 다른 도메인에 있던 것. main에 맞추니 해결
  - 10.10.0.2에는 팀원 `gain_tune/mount_ab.py` Isaac 3개가 GPU를 써서 제 Isaac이 렌더 중 죽었다(그래서 10.10.0.1로).
    Isaac이 겹쳐 뜨면 sim 시간이 0.1 s에서 안 흐른다(옛 프로세스는 SIGTERM으로 안 죽어 SIGKILL)
  - 헤드리스여도 속도는 GUI와 같다(x0.29~0.31). `런타임 파이썬 6.3 s / 물리 10 s`: 병목은 렌더가 아니라 셀 제어 파이썬(구성요소별 측정은 아직 없음)
- 다음: pm2 collector·시스템 모니터는 새 코드로 다시 띄워야 `/amr_<k>/`를 받는다. 이어서 3단계


AMR k(1~3)마다 바뀌는 이름. 셀 공용 토픽(`/clock`, 로봇·레일, `/cell/*`, `/wheel_cell/*`, `/tire_inspection/*`)은 그대로.

| 지금 | 바뀜 | 쓰는 곳 |
|---|---|---|
| `/cmd_vel` | `/amr_<k>/cmd_vel` | 셀 그래프 CmdVel, mission |
| `/odom`, `/ground_truth`, `/tf`(odom→base_link) | `/amr_<k>/odom`, `/amr_<k>/ground_truth`, `/amr_<k>/tf` | 셀 그래프, Nav2(네임스페이스), mission, lane_trace |
| `/scan_front_left`, `/scan_rear_right` | `/amr_<k>/scan_front_left`, … | 셀 그래프 scan_graph, scan_merge |
| `/amr/lift_cmd`, `/amr/lift`, `/amr/state`, `/amr/safety_field`, `/amr/safety`, `/amr/feedback` | `/amr_<k>/...` | 셀 그래프·런타임, mission, collector(derive), 시스템 모니터 |
| `/amr/work_station`, `/amr/status`, `/amr/route`, `/amr/trail`, `/amr/payload`, `/amr/dock_pose`, `/amr/lift_joint_states` | `/amr_<k>/...` | mission, 시퀀서, collector, 시스템 모니터 |
| `/amr_task` (액션) | `/amr_<k>/amr_task` | mission, 디스패처 |
| `/initialpose`, Nav2 `map_server`·`amcl` | 네임스페이스 `/amr_<k>` (map은 공용 `/map`) | localization.launch.py |

바꿀 파일: `isaac/build_cell_graph.py`(AMR 노드를 k개로), `isaac/cell_runtime/{runtime,amr}.py`(Amr 목록),
`services/amr/{mission,lane_trace,scan_merge}.py`·`launch/localization.launch.py`(ns 인자), `isaac/tools/cell_sequencer.py`
(모든 `/amr_<k>/work_station` 구독, 허가는 그 AMR 번호로), `services/collectors/{collector,derive}.py`, `system_monitor/cn7_monitor/{rail_observer,actuator_web/live}.py`, 문서 토픽 표.

## 3단계 — 셀(Isaac) AMR k대

- 장면에 AMR 3대(`/World/RosAmr_<k>`, 라이다 2개씩)를 미리 만든다. 처음에는 숨기고 물리·라이다를 끈다.
- 주문 k 시작 = AMR k를 시작 지점에 보이고 켠다(“생성”). 충전 칸 도착 = 그 자리에 멈춘 채 남는다(라이다 끄고 충돌체는 남김).
- 실패 = AMR k와 실은 차를 숨기고 충돌체를 끈다(“없앰”).
- 다른 AMR은 라이다 판정에서 장애물로 본다(맵 구조물이 아님).
- 물리 설비(B)는 한 번에 한 AMR만: 도킹한 AMR과 교대. 차마다 초기화(물리 차 자리, 배출구 판별 차 번호, 장착·체결 로봇·캐리지·매거진).

## 4단계 — 동시 진행

구현 상태(2026-12-03): 디스패처·`order_book`(`can_start`·`claim_b`·`left_b`)·`plan`/`cell_route`/`mission` 칸 번호·`run_cycle.sh`(AMR 1~3 localization·mission)는 됨(단위 시험만, ROS 실행 미검증).
Isaac(같은 날): AMR 1~3은 처음에 충전 칸 1~3에 서 있다(보이기만 하는 `/World/ParkedAMR_k`). 자기 주문의 첫 cmd_vel·lift_cmd 때 충전 칸 모습이 사라지고 진짜 AMR k(`amr_prim(k)`)가 출발점에 나타난다(`amr_sim/amr.spawn`, 앞 AMR의 B 통과는 디스패처가 보장). 숨은 동안에도 출발점 자세를 발행해 위치 추정이 잡혀 있다. 끝나면 자기 충전 칸 k로 돌아간다(route `charges`, 서쪽 통로에 가까운 순).
B 설비는 차 한 대가 끝나면(언도크·로봇·캐리지 정지) Play 때와 같은 길로 새로 만든다(`runtime.renew_plant`). 시퀀서는 차마다 다음 B 도킹을 기다리고, 헤드리스는 나타난 AMR이 모두 charging이면 끝난다. 모두 Isaac 미실행.
남음: `services/control_tower/app/fake_cell.py`(다른 세션 작업 중).

- 디스패처: 주문 k의 B 허가(`/amr_<k>/state` undocked 또는 `/wheel_cell/amr_release`)를 보면 다음 주문의 bring을 AMR k+1에 보낸다. 주문 k 결과는 AMR k가 충전 칸에 닿을 때.
- 다음 AMR은 게이트 앞에서 셀이 비고(앞 AMR이 출구를 지남) 설비가 다음 차를 받을 준비가 될 때까지 기다린다(셀 인터록).
- 시퀀서: 차 한 대가 끝나도 종료하지 않고 다음 B 도킹(새 cycle)을 기다린다.
- 실패: 그 주문 `failed`, 차·AMR 없앰, 뒤 주문은 `rejected`(대기열 막힘).
- 끝: 주문 3이 `done`이면 디스패처가 셀에 종료를 알리고 Isaac Sim이 끝난다(run_cycle도 정리하고 끝남).

## 시험

- 단위: order_book, 토픽 이름 함수, 시퀀서 다중 cycle, 라이다가 다른 AMR을 보는지.
- 10.10.0.2 GUI(로그로 판정): 주문 1건 → 3건 연속(동시 2대) → 진행 중 취소 → 실패 주입(차·AMR 없앰, 뒤 주문 rejected) → 4건째 거절.
