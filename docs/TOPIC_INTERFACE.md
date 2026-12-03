# 셀 ↔ AMR ↔ 관제 토픽 약속

AMR(`services/amr`), 바퀴 셀(Isaac), 관제(`services/control_tower`)가 주고받는 것. 바꿀 때는 여기부터 고친다.

| 토픽 | 타입 | 보내는 쪽 → 받는 쪽 | 내용 |
|---|---|---|---|
| `/amr/state` | `std_msgs/String` (latched) | AMR `mission.py` → 셀 | `picked`, `docked`(±5 mm 확인 후), `undocked`, `placed`, `dock_failed` |
| `{ns}/amr/status` | `std_msgs/String` (JSON, latched, 2 Hz) | AMR `mission.py` → 관제 | `stage`(idle/running/docked/fault) `task` `order_id` `leg` `leg_index` `leg_count` `phase` `carrying` `lift` `estop` `fault` `x` `y` `yaw`. 관제는 5 s 안에 온 값만 씀 |
| `/amr/dock_pose` | `geometry_msgs/PoseStamped` (map, latched) | AMR → 셀 | 도킹 확인 때 실제로 선 위치. `docked` 직전에 보냄 |
| `/wheel_cell/hub_targets` | `geometry_msgs/PoseArray` (map, latched) | 셀 → 로봇팔·관제 | 허브 4개 목표 위치 FL FR RL RR (= 설계 위치를 dock_pose 기준으로 옮긴 값) |
| `/wheel_cell/done` | `std_msgs/Empty` | 셀 `cell_node.py` → (시험용 `amr_task.py auto`) | 4륜 체결 끝. AMR은 이걸로 혼자 출발하지 않음 — 관제가 discharge 인터록(4륜 complete) 뒤 `discharge` goal |
| `{ns}/amr_task` | `cn7_fleet_msgs/action/AmrTask` | 관제 → AMR `mission.py` | `bring`(입고 칸 → 도킹), `discharge`(도크 → 출고 칸). 실패하면 멈추고 상태 저장, 같은 task로 이어서 (관제 decisions D15) |
| `/cell/estop` | `std_msgs/Bool` (latched) | 관제 → AMR, 셀 | true = 즉시 정지, 새 goal 거절 |
| `/wheel_cell/events` | `std_msgs/String` (JSON) | 셀 → 관제 | `{"order","corner","code","detail","amr"}` |

## 도킹 위치 기준

- 도크: 월드 (0, 0), yaw 0° (차 앞 +x). 허용 오차 **±5 mm** (KUKA KMP 1500 데이터시트 위치 정밀도), **yaw ±0.2°** (추정: 행거 패드 x ±1.65 m에서 옆 5.8 mm)
- AMR 정밀 도킹 (`amr_part/tools/fine_dock.py`): 도크 15 cm 앞에서 한 번 멈춤(항상 같은 방향으로 진입) → 2 cm/s 이하 PI로 mm 단위 맞춤 → 멈춰서 0.5 s 평균으로 확인
  - 목표 **±2 mm, 0.1°** (로봇팔 여유, 추정). 5번 안에 못 맞추면 하드 한계(±5 mm, 0.2°) 안일 때만 경고 후 `docked`, 넘으면 `dock_failed`
  - Gazebo 시험 (2026-11-27, 빈 AMR, 1.2 m 앞에서 3번): 실제 위치 오차 0.64 / 0.70 / 0.78 mm, yaw 0.001° 이하. Gazebo 속도 제어는 미끄러짐이 없어 실제보다 좋게 나옴
- 셀 (`cell_node.py`): 따로 재지 않고 `/amr/dock_pose`만 받아 씀. 허브 설계 위치(`process.STATIONS`, `fitment.half_track`, `HUB_Z`)를 그 위치만큼 옮겨 `/wheel_cell/hub_targets`로 보내고, `aligned` 이벤트 detail에도 넣음. `dock_pose`가 없으면 `dock_misaligned`만 보내고 시작하지 않음
- Isaac(`carrier.py`): 6 mm·0.025 m/s에서 도킹 판정 → 도크 클램프 4개가 옆(y)을 잡음. 앞뒤(x)·yaw는 AMR 정밀도에 달림
- AMCL은 수 cm 오차라 이 기준에 못 미침 → 시뮬레이션은 실제 위치(`pose_topic`), 실물은 도크 마커/반사판 정밀 도킹 필요

## 장착 → 체결 넘김 (제안, 체결 담당과 합의 전)

우리 몫: 바퀴를 들어 올려 **허브 볼트에 걸어 놓기**까지. 걸어 놓고 손을 뗀 뒤 빠지면, 체결은 다른 담당이 함 (우리는 붙잡고 있지 않음).

| 순서 | 토픽 (제안) | 타입 | 보내는 쪽 → 받는 쪽 | 내용 |
|---|---|---|---|---|
| 1 | `/wheel_mount/hung` | `std_msgs/String` (JSON) | 장착 → 체결 | `{"corner": "FL", "gap_mm": 3.0, "phase_deg": 0.1}` 볼트에 걸어 놓음, 장착 로봇은 빠짐 |

- 걸어 놓은 상태 기준 (합의 필요): 볼트 5개가 모두 구멍에 들어감(볼트 각도 오차 ≤ 0.7°, `fitment` 볼트·구멍 틈 0.7 mm), 장착면과 허브 사이 남은 틈 ≤ ? mm (끝까지 밀어 붙일지)
- 걸린 바퀴가 혼자 버티는지(볼트에 걸린 채 기울거나 빠지지 않는지)는 물리 시험으로 확인할 것
- 장착 로봇이 빠지는 경로가 체결 로봇 접근 경로와 겹치지 않게 (인터록은 체결 담당과 합의)

`/wheel_cell/events` code (관제 `docs/data_model.md` 단계 정의와 같음):
`docked` → 코너별 `inspect` → `aligned` → `seated` → `tightened` → `complete` → 차량 `depart`.
고장: `dock_misaligned`(`/amr/dock_pose` 없음), `jammed`, `grip_slip`, `dock_lost` 등 (Isaac `physics.py` `INTERLOCK_FAULTS` 기준, 셀 정지).

시간표: `wheel_cell/process.py` `schedule()` 첫 차량, 도킹(`AMR_DOCKED` = 8 s) 기준.
앞바퀴 안착 34.6 s → 뒷바퀴 43.6 s → 뒷바퀴 체결 48.6 s(+4.5) → 앞바퀴 체결 60.1 s(+4.5) → 출발 72.6 s.
`aligned`(안착 2 s 전)만 추정값.

나중에: JSON 대신 커스텀 msg(`cn7_fleet_msgs`에 같이, 관제 D10), 장착·체결을 action으로. AMR 명령은 action으로 바꿈 (2026-11-27, `AmrTask`).
