# AMR을 실제 구조로 구동: AMCL 위치 추정 + 레인 추종 cmd_vel (2026-12-01)

## 의도

지금 Isaac AMR은 `omnigraph/cell_runtime/plan.py`의 목표점으로 `amr.py`가 위치를 직접 옮긴다(최고 속도로 출발·즉시 정지, 지도·센서 없음).
사용자 요청: **실제 AMR과 같은 구조로 돌아가게** — 지도를 쓰고, 센서(라이다·오도메트리)로 자기 위치를 추정하면서, 속도 명령으로 움직인다.

## 목표 / 비목표 / 실패 기준

- 목표
  - Isaac AMR은 차량 제어기 역할만 한다: `/cmd_vel`(차체 기준 vx, vy, wz)과 `/amr/lift_cmd`를 따라 움직이고 `/odom`·`/tf`·`/scan_*`·`/clock`을 낸다.
  - 위치 추정은 Nav2의 map_server + AMCL(라이다 + 오도메트리 → `map→odom`).
  - 주행은 `mission.py`의 고정 레인 추종(cmd_vel 직접), B 도킹은 `fine_dock.py` 정밀 도킹.
  - 공정 경로는 지금 레일 셀 공정 그대로: 입고 칸 → 게이트 → B 도킹 → 허가 → 전방 출차 → 동쪽 복귀 → 출고 칸 → 서쪽 통로 → 충전 칸.
  - 기존 내장 경로 구동은 스위치로 남긴다(기본값 유지, 회귀 시험·데이터 수집용).
- 비목표
  - 정차 오차·오도메트리 잡음 모델링(사용자: "오차에 대해서는 신경쓰지마"). `/odom`은 잡음 없는 값.
  - Nav2 자유 경로(NavigateToPose + MPPI): 2026-11-26 시험에서 레인을 벗어나 차를 135° 돌림.
  - AMR 여러 대(`amr2.py`): 작업 순서상 맨 마지막.
  - 장면·배치 변경.
- 실패 기준
  - Isaac 쪽과 mission 쪽에 경로가 따로 생겨 서로 달라지는 것(제어 로직 단일화 위반, `docs/RUNTIME_STRATEGY.md`).
  - 셀 인터록(로봇이 차 옆에 있을 때 출발 금지 등)이 ROS 구동에서 빠지는 것.

## 방법 (검토한 것)

| | 주행 | 판단 |
|---|---|---|
| **A. 레인 추종 + AMCL (선택)** | `mission.py`가 레인을 cmd_vel로 따라감, B는 fine_dock | 실제 공장 AMR의 고정 경로 방식. 시험한 코드 재사용 |
| B. Nav2 자유 경로 | NavigateToPose + MPPI | 11/26 차를 돌려 겹침 |
| C. 혼합 | 넓은 곳 Nav2, 통로·도크 레인 | 전환이 복잡, 얻는 것 적음 |

사용자가 A를 골랐다(2026-12-01).

## 구조

```text
[Isaac PC]    mission.py (레인 추종·fine_dock·상태 보고) ─ /cmd_vel, /amr/lift_cmd ─▶
              Nav2 map_server + AMCL  ◀─ /scan_front_left, /odom, /tf ─┐
                                      ─ map→odom ─▶ mission.py           │
[Isaac PC]    cell_runtime Amr (drive="ros")  ── /odom /tf /scan_* /clock ┘
              ├ cmd_vel 적분(사양 속도·가속 한계, 0.5 s 타임아웃 정지)
              ├ 안전 라이다 배율·셀 인터록으로 cmd_vel을 0까지 줄임(차량 쪽 안전 PLC 역할)
              ├ 리프트, 차 집기·내려놓기, B 물리 설비 교대
              └ /amr/state 구독 → docked면 물리 설비로, undocked면 운동학으로
```

### Isaac 쪽 (`omnigraph/cell_runtime/amr.py`, `runtime.py`, `build_cell_graph.py`)

- 경로 설정 `route["drive"]`: `"plan"`(지금, 기본) / `"ros"`. 환경변수 `CN7_AMR_DRIVE`.
- `ros` 모드 `Amr.step`:
  - 최신 `/cmd_vel`을 차체 기준으로 적용. 한계는 지금 값(앞뒤 1.0, 옆 0.56 m/s, yaw 0.20 rad/s, 가속 0.25 m/s²). 0.5 s 동안 새 명령이 없으면 정지.
  - 안전 라이다 `guard()` 배율을 그대로 곱한다. 구역 세트(full/near/idle)는 mission이 단계마다 `/amr/safety_field`(String, latched)로 고른다(실제 안전 스캐너의 필드 세트 전환 입력과 같음). 셀 인터록(`gate()`: 로봇이 차 옆, 적재 유지 등)이 안 되면 B 근처에서 속도 0.
  - 리프트는 `/amr/lift_cmd`(Float64, lift_joint m) 목표로 지금 속도로 이동.
  - 차 집기·내려놓기는 지금 `carry()` 규칙 그대로(리프트 높이 + 차 위치).
  - `/amr/state`를 구독해 `docked` → `enter_plant()`, `undocked` → `leave_plant()`. 게이트 통과(x가 gate_x를 넘음) → 물리 차 켬.
  - Isaac은 `/amr/state`·`/amr/dock_pose`·`/amr/work_station`을 내지 않는다(mission.py가 낸다).
- 그래프: `LiftCmd` 구독 노드는 이미 있음. `/cmd_vel`은 `CmdVel`(ROS2SubscribeTwist)이 이미 받음 → 받기만 하던 값을 Amr에 넘긴다. `/amr/state` 구독 추가.
- TF: `base_link→lidar_front_left` 정적 변환을 낸다(`LIDARS` 위치·각도).

### mission 쪽 (새 추적 폴더 `amr_nav/`, 지금 git 제외 `amr_part/`에서 옮김)

- 옮길 것: `tools/mission.py`, `fine_dock.py`, `amr_task.py`, `usd_to_map.py`, `launch/nav.launch.py`, `params/nav2_*.yaml`, `maps/`, `ws/src/cn7_fleet_msgs`. Gazebo 시험 파일은 옮기지 않는다.
- **경로는 `omnigraph/cell_runtime/plan.make_plan()`에서 받는다**(빌더가 만든 `scene/cell_runtime.json`의 route를 읽음). `route.py`의 예전 A/B/C 정차점은 버린다. 단계 종류를 mission 동작으로 매핑:
  - 이동 단계 → 레인 추종 `follow`(단계의 `field`가 `near`면 저속)
  - 리프트만 바뀌는 단계 → `move_lift`
  - `report="docked"` 단계 → `fine_dock` 후 `docked`·`/amr/dock_pose` 발행
  - `wait="B"` → `/wheel_cell/amr_release` 기다림
  - 나머지 `report` → 그 단계 끝에 `/amr/state` 발행
- 단계마다 `/amr/safety_field`에 그 단계의 `field`를 낸다.
- 작업(action `amr_task`): `bring`(입고 칸 → B 도킹), `discharge`(허가 → 출고 칸 → 충전 칸). 지금 `amr_task.py` 명령 형식 유지.
- 위치: AMCL `map→base_link`. `pose_topic:=/ground_truth`는 비교 시험용으로만.
- B 정밀 도킹 위치 소스: AMCL은 수 cm라 fine_dock(목표 2 mm)이 의미 없다. 실제 AMR은 도크 마커·반사판을 쓴다. 여기서는 **도크 근처(B ±0.3 m)에서만 `/ground_truth`를 도크 마커 측정값으로 쓴다**(제작자 판단, 아래 참고).

### 지도

- `usd_to_map.py`로 지금 장면(`scene/cell_scene.usda`, 레일·캐리지 포함)을 라이다 높이(z 0.05~0.70 m)로 잘라 `amr_nav/maps/cell.pgm`. 버퍼 칸 차·AMR 자신은 뺀다.

## 실행 (예정)

1. Isaac PC(10.10.0.2), 한 터미널: `CN7_AMR_DRIVE=ros`로 빌드·Play(도메인 177, Isaac 내장 ROS).
2. 같은 Isaac PC, 다른 터미널(시스템 ROS 2 Jazzy): `ros_set` → `ros2 launch amr_nav/launch/nav.launch.py map:=amr_nav/maps/cell.yaml` → `mission.py` → `amr_task.py bring` / `discharge`.

## 정해진 것 / 제작자 판단

- 사용자 결정: 실제 구조(A), 오차 신경 쓰지 않음, 내장 경로 대신 ROS 구동, Nav2·mission은 Isaac PC에서.
- 제작자 판단(바꿀 수 있음):
  - 내장 구동을 기본값으로 남김(회귀 시험이 ROS 없이 돌아야 함, RUNTIME_STRATEGY).
  - AMCL은 앞왼쪽 라이다 하나만 쓴다(두 스캔 합치기 노드는 Jazzy apt에 없음). 부족하면 나중에 합친다.
  - 도크 근처 위치를 ground truth로 대신(도크 마커 역할).
  - 공정 인터록은 Isaac 쪽(차량 안전 PLC)에 남기고 mission은 허가 토픽만 본다.
- 남은 확인
  - 실행 위치: Isaac PC(10.10.0.2)에서 Isaac과 함께 돈다(사용자 결정, 2026-12-01). 시스템 ROS와 Isaac 내장 ROS는 다른 터미널.
  - Isaac PC Nav2: 설치 확인(2026-12-01, `/opt/ros/jazzy/share`에 nav2 패키지 34개, nav2_bringup·amcl·map_server 포함). 24코어·62 GB.

## 바뀐 점과 실행 결과 (2026-12-01, Isaac PC 10.10.0.1, 도메인 178)

- 실행 위치를 10.10.0.2에서 10.10.0.1로 옮겼다(사용자 요청, 10.10.0.2는 GPU 14/16 GB 사용 중). 작업 공간 `~/cn7_amr`.
- AMCL 하나로는 정차가 안 됐다: 차를 들면 차체·받침대가 앞왼쪽 라이다를 가려 23 cm·1.2° 흘렀고, 틀린 yaw로 옆걸음하다
  버퍼 칸 펜스(차 끝에서 0.26 m)를 보고 안전 정지했다(cycle2·3). 사용자 결정으로 실제 공장 방식으로 바꿨다.
  - 라이다 두 개를 base_link 360°로 합쳐 AMCL에 넣는다(`amr_nav/scan_merge.py`). 운동 잡음 alpha 0.02(오도메트리 잡음 없음).
  - 정차점 마커: 경로 단계 목표마다(바닥 QR·반사판 자리) 0.3 m 안에서는 마커 판독 값(Isaac `/ground_truth`)으로 몰고,
    설 때마다 `/initialpose`로 AMCL을 다시 맞춘다.
  - B 도킹: staging(도크 앞 0.7 m)까지 레인 추종 → Nav2 `opennav_docking`(감지 값 `/detected_dock_pose`) → 마커로 확인,
    한계(5 mm·0.2°)를 넘으면 `fine_dock`.
- cycle4 결과(검증 범위는 사용자 결정대로 B 도킹까지): picked → 입고 통로 → 게이트 → staging → opennav_docking(success,
  그러나 실제 42.2 mm·0.52°) → fine_dock **0.77 mm, −0.008°** → `docked`. 구간 도착 오차 10~19 mm, 레인 이탈 최대 55 mm.
- 남은 것: opennav_docking만으로 42 mm가 남는 원인(감지 필터·odom 프레임 판정으로 보임, 미확인). 출고(discharge)는
  이번에 확인하지 않음 — 셀 FL 체결이 `fail:vision`으로 멈춤(AMR 밖, 체결 비전 쪽).
- 정밀 도킹 목표를 0.5 mm·0.05°로 줄였다(사용자). `FineDock` 멈춤 기준을 목표의 40 %(0.2 mm)로, opennav_docking 뒤에도
  0.5 mm 밖이면 항상 fine_dock. cycle5: opennav_docking 뒤 42.9 mm·0.80° → fine_dock 한 번에 **0.17 mm, −0.004°** → `docked`.
- 각도 목표 0.001°(사용자 "각도만 정확히 0°"). cycle6·7은 입고 통로 끝 제자리 회전에서 안전 정지가 풀리지 않아 시간 초과:
  mission이 회전하며 1 cm/s 위치 보정을 섞어 Isaac 판정이 주행으로 봤다 → 제자리 회전 단계는 회전만, 위치는 다 돈 뒤에.
  cycle8: 각 구간 도착 13~19 mm, opennav_docking 뒤 44.0 mm·1.62° → fine_dock **0.02 mm, −0.000°**(0.0005° 미만) → `docked`.
- 정리(사용자 "필요없는건 없애"): opennav_docking을 뺐다(매번 success지만 40 mm대·1.6°가 남아 정밀도에 기여 없음). B 도킹은
  도크 앞 0.15 m까지 레인 추종 → fine_dock. 도킹 지그(`/World/DockJigB`)·물리 도킹 시험(carrier/cell/check_physics)·
  `DOCK_APPROACH_*` 미커밋 변경도 지웠다(오차 보정용이었는데 오차를 모델링하지 않기로 함).
- 출고·충전까지(가짜 로봇 빌드, 가짜 로봇은 레일 명령을 못 받아 B 허가는 시험 스크립트로 보냄): cycle10은 출고 통로에서
  AMCL이 35 cm 흘러 시간 초과. 실은 차 하부·행거 점이 AMR과 같이 움직여 AMCL을 끌었다 → 합친 스캔에서 차 외형(4.71 × 1.825 m
  + 5 cm) 안 점을 뺀다. cycle11: 입고 → B 도킹 0.15 mm → 출고 칸 `placed` → 충전 칸 `charging`, 시뮬레이션 264.9 s,
  구간 도착 오차 모두 20 mm 안. 단, mission이 본(AMCL) 레인 이탈이 셀 안에서 크다(도크 앞 178 mm, 전방 출차 228 mm) — 실제
  이탈인지 AMCL 흔들림인지 미확인, 레일 로봇과의 여유(0.14 m)를 생각하면 다음에 확인할 것.
- 코드 정리(사용자): Nav2 비용 지도용 footprint 발행, 비교 시험용 `pose_topic`, `dock_pose` 별칭, `next_slot`, `amr_task batch` 삭제.
