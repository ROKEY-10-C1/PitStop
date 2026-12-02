# 주문 주도 공정과 AMR 여러 대 — 구현 계획 (2026-12-02)

관제가 주문(액션)을 보내면 공정이 진행된다. 주문마다 AMR이 시작 지점에 생기고, 4바퀴 체결이 끝나(B 허가) 다음 주문이
있으면 다음 AMR이 바로 출발한다(AMR 최대 2대 동시 이동). 주문은 최대 3건(입고 칸·출고 칸·충전 칸 각 3개).

## 사용자 결정 (2026-12-02)

| 항목 | 결정 |
|---|---|
| 명령 | ROS 액션 `/cell/order` (`cn7_fleet_msgs/action/CellOrder`). 취소·실패 결과를 표준으로 돌려준다 |
| AMR | 주문마다 시작 지점(입고 통로 끝)에 생성. 끝난 AMR은 그 주문의 충전 칸에 남는다 |
| 다음 주문 시작 | 앞 주문의 4바퀴 체결이 끝나 B 허가가 나는 순간 |
| 입고 차 | 장면의 입고 차 3대를 1 → 2 → 3, 출고는 같은 번호 |
| 토픽 | 모든 AMR을 `/amr_<k>/...`로 통일하고 collector·시스템 모니터도 고친다 |
| 실패 | 주문은 `failed`로 끝나 없어지고, 그 차와 AMR도 장면에서 없앤다 |
| 주문 수 | 최대 3건(4건째부터 거절) |
| 끝 | 주문 3까지 완료되면(3번 AMR 충전 칸 도착) Isaac Sim을 종료한다 |

## 1단계 — 주문 액션 (구현됨)

- `amr_nav/ws/src/cn7_fleet_msgs/action/CellOrder.action`: goal `order_id, in_slot, out_slot`, result `success, code(done·rejected·failed·canceled), message, stage, in_slot, out_slot, charge_slot`, feedback `stage, queue_position, leg, leg_index, leg_count`
- `amr_nav/cell_dispatcher.py`: 액션 서버. 받은 순서대로 처리, AMR 미션(`/amr_task`)에 bring → discharge. 상태 `/cell/order_state`(latched JSON)
- `amr_nav/order_book.py`: 칸 배정(1→2→3), 중복·칸 없음 거절, 실패·진행 중 취소 시 대기열 막힘. 시험 `amr_nav/tests/test_order_book.py`
- `amr_nav/cell_order.py`: 클라이언트(Ctrl+C = 취소). `amr_nav/run_cycle.sh --wait`(주문 대기), `--orders "A B"`
- 지금은 AMR 1대 기준이라 주문 1건만 끝까지 간다.

## 2단계 — AMR k대 토픽 분리 (`/amr_<k>/`)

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

바꿀 파일: `omnigraph/build_cell_graph.py`(AMR 노드를 k개로), `omnigraph/cell_runtime/{runtime,amr}.py`(Amr 목록),
`amr_nav/{mission,lane_trace,scan_merge}.py`·`launch/localization.launch.py`(ns 인자), `omnigraph/tools/cell_sequencer.py`
(모든 `/amr_<k>/work_station` 구독, 허가는 그 AMR 번호로), `collectors/{collector,derive}.py`, `system_monitor/cn7_monitor/{rail_observer,actuator_web/live}.py`, 문서 토픽 표.

## 3단계 — 셀(Isaac) AMR k대

- 장면에 AMR 3대(`/World/RosAmr_<k>`, 라이다 2개씩)를 미리 만든다. 처음에는 숨기고 물리·라이다를 끈다.
- 주문 k 시작 = AMR k를 시작 지점에 보이고 켠다(“생성”). 충전 칸 도착 = 그 자리에 멈춘 채 남는다(라이다 끄고 충돌체는 남김).
- 실패 = AMR k와 실은 차를 숨기고 충돌체를 끈다(“없앰”).
- 다른 AMR은 라이다 판정에서 장애물로 본다(맵 구조물이 아님).
- 물리 설비(B)는 한 번에 한 AMR만: 도킹한 AMR과 교대. 차마다 초기화(물리 차 자리, 배출구 판별 차 번호, 장착·체결 로봇·캐리지·매거진).

## 4단계 — 동시 진행

- 디스패처: 주문 k의 B 허가(`/amr_<k>/state` undocked 또는 `/wheel_cell/amr_release`)를 보면 다음 주문의 bring을 AMR k+1에 보낸다. 주문 k 결과는 AMR k가 충전 칸에 닿을 때.
- 다음 AMR은 게이트 앞에서 셀이 비고(앞 AMR이 출구를 지남) 설비가 다음 차를 받을 준비가 될 때까지 기다린다(셀 인터록).
- 시퀀서: 차 한 대가 끝나도 종료하지 않고 다음 B 도킹(새 cycle)을 기다린다.
- 실패: 그 주문 `failed`, 차·AMR 없앰, 뒤 주문은 `rejected`(대기열 막힘).
- 끝: 주문 3이 `done`이면 디스패처가 셀에 종료를 알리고 Isaac Sim이 끝난다(run_cycle도 정리하고 끝남).

## 시험

- 단위: order_book, 토픽 이름 함수, 시퀀서 다중 cycle, 라이다가 다른 AMR을 보는지.
- 10.10.0.2 GUI(로그로 판정): 주문 1건 → 3건 연속(동시 2대) → 진행 중 취소 → 실패 주입(차·AMR 없앰, 뒤 주문 rejected) → 4건째 거절.
