# omnigraph — 셀 공정용 OmniGraph 생성

Isaac Sim에서 **USD를 열고 Play만 누르면** AMR이 공정 경로를 돌고 ROS2와 통신하는 그래프를 만든다. `scene/wheel_cell.usda`는 그대로 두고 덧씌움 레이어만 만든다. 같은 장면·그래프를 standalone 루프(`run.sh`)로도 띄울 수 있다(헤드리스 반복 시험). 두 방식 모두 ROS2 송수신은 그래프의 C++ 노드가 맡는다.

현재(**레일 셀**): AMR이 차를 B에 한 번 도킹하고, 좌우 레일마다 장착 캐리지(P+/P0)와 체결 캐리지(F/R)가 따로 있다. **실제 장착 로봇**(`MountSide`)은 P+·P0을, **실제 체결 로봇**(`FastenController`)은 F·R을 오간다. 너트 매거진은 R 체결 로봇 옆 레일 바깥에 고정. 공정 순서는 그래프 밖 ROS 노드 몫이다(검증용 `tools/cell_sequencer.py`).
설계: [런타임 구조](../docs/superpowers/specs/2026-11-28-omnigraph-runtime-design.md), [실제 체결 로봇](../docs/superpowers/specs/2026-11-29-omnigraph-fasten-robots-design.md)

## 구조

```text
build_cell_graph.py      빌더: 레이어·그래프·설정 생성
run.sh                   실행기: ROS2 브리지 lib 경로를 프로세스 시작 전에 맞추고 run_headless.py(또는 Isaac 앱) 실행
run_headless.py          standalone 루프: 장면 열기 → Play → 끝나면 RESULT(JSON), 종료 코드
ros_env.py               ROS 환경 없이 띄운 Isaac에서 브리지를 켬 (체결 장면과 함께 쓰면 죽음 → run.sh 사용)
scripts/node.py          ScriptNode 본문 1개 (빌더가 role·경로·VERSION을 채움)
cell_runtime/            Play 중에 도는 패키지 (ScriptNode가 import)
  __init__.py            진입점 tick()/receive()/cleanup(), 그래프마다 Runtime 1개
  runtime.py             Runtime: 받은 메시지 배분 → AMR → 로봇 칸 → 발행할 노드 목록 (USD 변경은 session 레이어)
  amr.py                 Amr: 경로 이동·차 운반·장면 반영·발행 값 쓰기, B 물리 설비 교대
  plant.py               CellPlant: Play 뒤 physics.Cell(장착 셀·타이어 공급·AMR 위 차)을 만들고 인터록·이동·로봇 제어
  mount.py               MountRobot(장착 로봇 칸, mount_control.MountSide 단계)
  rail.py                RailSlot(장착 캐리지 칸: P+/P0 이동, 체결 캐리지 F/R은 plant가 따로 이동)
  fasten.py              FastenRobot(체결 로봇 칸)
  plan.py                경로 단계 make_plan() (단계마다 안전 구역 세트 field: full·near·idle)
  safety.py              안전 라이다 판정(순수): 진행 방향 경고·보호 구역, 감속·정지·1 s 뒤 재출발
  lidar.py               PhysX 라이다 2개 읽기 → AMR 기준 점
  robots.py              RobotSlot(로봇 칸 틀), FakeRobot
  session_xform.py       한 스텝의 xformOp 쓰기를 모아 Sdf.ChangeBlock 한 번으로 씀
  graph_io.py            그래프 노드 attribute 읽기·쓰기(핸들 캐시)
tools/cell_sequencer.py  검증용 셀 시퀀서 (시스템 ROS 2 Jazzy, 토픽만 사용)
tests/test_pure.py       plan·robots·safety 순수 시험
scene/cell_overlay.usda  생성됨(저장소 scene/): AMR·행거·Fitted 휠/너트·그래프, 체결 장면 정리
scene/cell_scene.usda    생성됨: 열어서 Play할 파일
scene/cell_runtime.json  생성됨: 경로·로봇 칸·발행 노드 목록
```

`cell_scene.usda`의 subLayers는 `[cell_overlay.usda, wheel_cell.usda]`다. 덧씌움 레이어에 체결 로봇 2대·매거진(`wheel_fasten_compact.usda` 소형 5축 헤드, TCP 144 mm 참조. 재장전 너트는 `cell_scene.usda`의 `fastenNutAsset`)과 물리 장면 `/World/Live/Physics`(240 Hz, `physics.Cell`과 같은 값)를 둔다. 장착 셀·차·AMR 물리 설비는 장면에 저장하지 않고, Play 뒤 런타임이 물리 스텝 밖에서 session 아래 live 레이어에 만든다(`plant.py`). 실행 중 추가라 `VehicleLift` 관절 생성 오류가 한 번 나오지만, 고정 셀에서는 덱·리프트가 함께 키네마틱으로 움직여 영향이 없다.

그래프 `/World/CellGraph`:

```text
Tick(OnPhysicsStep) ─┬→ Clock
                     ├→ 구독 노드 X ─(메시지 올 때 execOut)→ Rx_X → cell_runtime.receive()
                     └→ Runtime → cell_runtime.tick() → Runtime.step(dt)
                          ├ execOut ──→ Truth, Odom, Tf              (매 스텝)
                          └ execOut ──→ Gate_X(Branch, tx_X) ──→ X    (바뀔 때만: StatePub 등)
```

- 물리 스텝 틱이라 그래프는 on-demand 단계로 만든다. 물리 장면은 체결 장면의 `/World/Physics`를 쓴다.
- ScriptNode 하나는 실행 출력을 한 번에 1개만 켤 수 있다 → 발행 여부는 bool 출력 `tx_X` + `Branch`로 정한다.
- **generic ROS2Publisher는 처음 두 번 실행될 때 발행하지 않는다**(Isaac 5.1, execOut 횟수로 확인). 그래서 Runtime이 시작 두 스텝에 모든 발행 노드를 빈 값으로 실행해 둔다. 이전에는 노드마다 첫 두 메시지(`picked`, 첫 로봇 응답 등)가 사라졌다.
- Isaac 5.1 ScriptNode는 모든 스크립트를 **같은 전역 이름공간**에서 실행한다. 노드별 값(role 등)은 `compute()` 함수 기본값에 묶는다.
- Isaac 파이썬은 소스가 바뀌어도 예전 `__pycache__`를 읽는다. `node.py`가 빌드 VERSION이 바뀌면 캐시를 지우고 다시 import한다. `wheel_fasten_sim/fastening.py`를 고쳤으면 Isaac을 다시 띄운다(다시 읽지 않음).

## 실행

ROS2 브리지 lib(`exts/isaacsim.ros2.bridge/jazzy/lib`)를 **Isaac을 띄우기 전에** `LD_LIBRARY_PATH`에 넣어야 한다. 실행 중에 `ros_env.py`로 미리 올리면 체결 장면을 렌더하는 첫 프레임에 Isaac이 죽는다. `run.sh`가 이 환경을 맞춘다. 둘 다 domain 102(기본, 2026-12-01).

```bash
# 터미널 1: 시뮬레이터 (처음이거나 코드를 고쳤으면 --build)
CN7_AUTO_RELEASE=none ./omnigraph/run.sh --build     # 헤드리스, 외부 허가만 기다림
./omnigraph/run.sh --gui                              # 창 띄움, Play는 직접 (--play면 바로)
./omnigraph/run.sh --isaac                            # Isaac 앱을 같은 환경으로 → scene/cell_scene.usda 열고 Play

# 터미널 2: 검증용 시퀀서 (시스템 ROS 2 Jazzy)
./omnigraph/tools/cell_sequencer.sh
```

환경변수 전체(이름 → 기본값, 언제 읽히는지). "빌드"는 `--build`로 장면을 만들 때 그래프에 들어가 다시 빌드해야 바뀐다.

| 변수 | 기본 | 읽힘 | 뜻 |
|---|---|---|---|
| `CN7_AMR_DRIVE` | `ros` | 빌드 | `ros`(기본, 2026-12-01): 지도로 간다. AMR이 `/cmd_vel`·`/amr/lift_cmd`를 따르고 `/amr/state`(docked·undocked)로 물리 설비를 교대, `/amr/lift` 발행. 경로는 `amr_nav/mission.py`가 몬다([amr_nav](../amr_nav/README.md)), 지도 쪽 노드는 `amr_nav/run_cycle.sh`가 함께 띄운다. AMR 1대. `plan`: 예전 내장 경로(절대 좌표) |
| `CN7_START` | `buffer` | 빌드 | `B`: 차를 실은 AMR이 B에 도킹한 상태로 시작(입고 칸~게이트 생략, 시험용) |
| `CN7_AUTO_RELEASE` | `2.0` | 빌드 | B 출발 자동 허가 시간(s). `none`이면 `/wheel_cell/amr_release`만 기다린다 |
| `CN7_ROS_DOMAIN` | `102` | 빌드 | 그래프 ROS2 domain(2026-12-01 177 → 102). 같은 LAN에 다른 셀이 같은 값으로 떠 있으면 섞이므로 혼자 시험할 땐 빈 값(예: 197). 시퀀서도 따른다. 시스템 모니터·collector 기본은 아직 177이라 `--domain-id 102`로 맞춘다 |
| `CN7_FAKE_ROBOTS` / `CN7_FAKE_ROBOT_S` | 끔 / `2.0` | 빌드 | `1`: 설비 없이 가짜 로봇(단계 시간 s) |
| `CN7_TWO_AMR` | 끔(`run_fabric.sh` 켬) | 빌드 | 두 번째 AMR(보이기용 운동학, 1번이 셀을 나간 뒤 B로 들어옴) |
| `CN7_AMR_SPEED_X` / `_Y` / `CN7_AMR_YAW` / `CN7_AMR_LIFT` | 1.0 / 0.56 / **0.20** / 0.05 (`run_fabric.sh`는 yaw **0.5**) | 빌드 | AMR 최고 속도(m/s, rad/s). KMP 1500 카탈로그, 회전은 카탈로그 없음(추정) |
| `CN7_RAIL_SPEED` / `CN7_RAIL_CARRY_SPEED` | 1.0 / 1.0 | 빌드 | 캐리지 최고 속도 / 타이어를 든 채(m/s). 2.72 m에 약 6 s |
| `CN7_JOINT_HZ` / `CN7_FEEDBACK_HZ` | 50 / 10 | 빌드 | joint_states·feedback 발행 주기(0이면 끔) |
| `CN7_OUT_DIR` | `omnigraph/output` | 빌드 | 공정 기록 출력 |
| `CN7_SCENE_DIR` / `CN7_OMNIGRAPH_DIR` | `scene/` / `/tmp/cn7_build/omnigraph` | 빌드·실행 | 장면 폴더 / 빌더 코드만 Isaac에 보낼 때(`__file__`을 못 쓸 때) 저장소의 omnigraph 폴더 |
| `CN7_MOUNT_TRANSFER` | `0.45` | 실행 | 타이어를 든 장착 로봇 관절 속도 비율 |
| `CN7_CELL_ONLY_PHYSICS` | 끔(`run_fabric.sh` 켬) | 실행 | 셀 입구 전 물리 차·허브 키네마틱 |
| `CN7_VIS_DIAG` | `0` | 실행 | >0: 그 간격(물리 s)으로 휠·너트 보임/위치 진단 로그 |
| `CN7_FABRIC` | 끔(`run_fabric.sh` 켬) | 실행 | PhysX → Fabric, USD 쓰기 끔 |
| `CN7_PHYSX_THREADS` / `CN7_STEPS_PER_FRAME` | Isaac 기본(`run_fabric.sh` 16) / 1 | 실행 | Fabric 실행기만: PhysX CPU 스레드 / 화면 한 장에 물리 스텝 수 |
| `CN7_RECORD` / `CN7_RECORD_MAX_S` / `CN7_REPLAY_DIR` / `CN7_REPLAY_SPEED` | 끔 / 400 / `docs/replay` / 1.0 | 실행 | 녹화 후 재생(GUI) |
| `CN7_PHYSX_PROFILE` / `CN7_KIT_PROFILE` / `CN7_PROFILE_STOP_S` | 끔 | 실행 | 속도 측정(`docs/troubleshooting/performance.md`) |

- `run.sh`가 `MOUNT_FIXED=1`, `CELL_CONFIG=wheel_mount_sim/config/fixed.json`을 시작 전에 정한다(모듈 import 때 읽힘).
- 설비 시드는 Play마다 무작위(로그 `설비 시드 N`): 벨트 위 타이어 회전각이 매번 다르고, 장착 로봇은 집기(손목 카메라 모델)·정렬(측정 + 레이저)을 매번 잰다(2026-12-01, 예전 고정 셀은 36° 고정 + 티칭).
- GUI에서 장착 로봇 그리퍼에 레이저 프로파일러 2대·D405 외형이 붙고, 레이저 빔은 정렬 중, 'Wrist RGB 왼쪽/오른쪽' 창(320×200)은 카메라가 켜진 동안만 보인다(`cell_runtime/sensors.py`).
- 헤드리스는 AMR 경로 끝(충전 칸 주차, 성공, 종료 코드 0), 설비 오류, `--t-max`(물리 s, 기본 400)에서 끝난다. `--until-placed`면 출고 칸에 내려놓을 때 끝낸다(빈 AMR 충전 칸 이동 생략). 시퀀서는 `charging`을 받으면 성공으로 끝난다.
- 시퀀서 `--loop`(GUI용): 끝나거나 실패해도 종료하지 않고, Stop → Play(`/clock`이 뒤로 감)마다 처음부터 다시 진행한다.
- **한 번에 시뮬레이터 하나만** 띄운다. 같은 domain에 둘이 뜨면 시퀀서가 다른 쪽의 latched 상태를 받는다.
- Isaac PC(10.10.0.1)에서 쓸 때는 저장소를 그대로 복제해 같은 명령을 쓴다. `amr_part/tools/isaac_run.py`로 실행 중인 Isaac에 빌더만 보내는 방식은 브리지 lib 문제로 체결 장면에서 죽는다.

## 공정 (레일 셀)

```text
입고 칸 1(차 집기) → 게이트 → B 도킹(물리 설비로 교대) → 작업 → 언도크 → 전방 출차 → 동쪽 복귀 통로 → 출고 칸 1 → 빈 차 복귀

레일(좌우 각각)  캐리지  위치         베이스 x  작업
  장착 캐리지            P+ (시작)    2.39     두 타이어 집기(평벨트 정지점 x 1.89), 전륜 장착
                         P0          -0.33     후륜 장착
  체결 캐리지            F (시작)     4.99     전륜 체결(-x로 뻗음)
                         R            2.27     재장전(매거진 옆), 후륜 체결(-x로 뻗음)
  장착이 항상 -x 쪽, 두 베이스 간격 2.5 m 이상(plant.gap_ok)
```

- 공급 벨트(레일 셀만): 롤러·V 정지판 대신 일체형 평벨트(`author_flat_belt`, 키네마틱 몸체 + PhysX 표면 속도 0.32 m/s). 정지점은 P+ 장착 로봇 앞 하나이고, 벨트 끝을 가로지르는 센서가 타이어를 보면 벨트 전체를 멈춘다(`cell_layout` 평벨트 모드). 단독 장착 시험 장면은 V 정지판 그대로.
- 두 캐리지는 처음부터 시작 위치(장착 P+, 체결 F)에 있다(`rail.home`, `rail.fasten_home`). 집기 단계(prepare·wait_tire·pick)는 캐리지가 `rail.pick`(P+)에 있을 때만 받는다.
- 시퀀서 순서(좌우 동시): 장착 — `P+:move` → (도킹 전) FL 집기·`stage`(허브 바깥 450 mm 대기) → (도킹) transfer … judge → RL 집기 → `RL:stage` ‖ `P0:move`(든 채, 가는 동안 세움) → RL transfer … judge → `P+:move`. 체결 — 도킹 때 `FL:tighten`, `FL:reload`, `RL:tighten`을 한꺼번에 보내고 설비가 바퀴 놓기·체결 캐리지 위치(F/R)를 맞춰 하나씩 시작한다. 후륜 장착 단계에 들어가면 B 허가.
- 캐리지: 보이지 않는 키네마틱 강체. 로봇 `root_joint`를 캐리지에 붙이고(관절 묶음 밖 고정 관절, PhysX 제약), 장착 로봇은 관절 묶음 뿌리를 `world` 링크로 옮겨 DOF 순서(joint1~6)를 지킨다. 이동은 quintic, 2.72 m에 약 6 s.
- 너트 매거진은 레일 바깥(y ±3.25)에 고정, 재장전은 R. 공장 장면의 보이기용 체결 로봇·매거진 사본은 비활성화한다. 공장 장면의 리플레이용 레일(`/World/Factory/<side>Rail`)은 끈다. 도크 바닥판·클램프는 처음부터 B 한 대 분량이다.
- 새로 티칭하는 위치(P+ 전륜 등)도 레이저 정렬을 한다(시각 2회만이면 0.4 mm가 남아 파일럿 끝에서 걸렸다).
- 집기 직후(벨트 위 50 mm)에 캐리지를 움직이면 먼저 250 mm 위로 들어 올린다(그대로 옆으로 가면 픽업 구역 가이드에 걸려 타이어가 빠졌다). 이동이 끝나면 장착 로봇 IK 기준(`set_base`)과 그 사이클의 World 점(`shift_world`)을 옮긴다.
- 캐리지 이동 인터록: 그 쪽 두 로봇이 쉬고(장착 로봇 judge 중은 허용: 놓고 접은 뒤 휠만 관찰), 장착 로봇 마지막 단계가 집기·홈·판정, 체결 로봇이 대기·재장전 완료·PARK 복귀일 때만.
- B 출발 인터록: 4바퀴 mounted, 4바퀴 체결 완료(PARK 포함), 장착 로봇 대기. 캐리지 P+ 복귀는 출차와 동시에 한다.
- 설비 준비 때 장착 로봇 베이스(1 mm)와 link6 실측-FK(5 mm)를 검사해 어긋나면 설비 오류로 멈춘다.

## 사람 감지 정지와 일시정지

- 안전 라이다: AMR 앞 왼쪽·뒤 오른쪽 PhysX Lidar 2개(`LidarFL`·`LidarRR`, Gazebo AMR과 같은 SICK S300 사양 270°·0.5°·0.1~30 m). 충돌체만 본다. 실행 중 충돌체가 붙는 고정 구조물 중 차가 지나가도록 설계된 것(B에 미리 선 숨은 물리 AMR·차·리프트, 받침대 기둥 `Stand_*`) 외형 안의 점은 판정에서 뺀다(2026-12-01). 시험할 때는 충돌체가 있는 물체를 GUI에서 통로에 놓는다(사람 모델은 지웠다).
- 진행 방향(가려는 속도 방향, 게걸음이면 옆) 직사각형: 폭 = 외형(몸·행거 + 실은 차) + 양쪽 0.2 m(셀 안 출차 `cell` 0.1 m). 보호 길이 = v·0.1 + v²/(2·0.25) + 0.3 m(1 m/s에서 2.4 m), 경고 = 보호 + 1.0 m. 목표 앞에서는 v를 √(2·0.25·남은 거리)로 줄여 구역을 줄인다(목표 너머 끝벽을 안 본다). 제자리 동작(회전·리프트)은 외형 둘레 0.2 m.
- 경고 구역 → 최고 속도 × 0.3, 보호 구역 → 0.25 m/s²로 감속해 정지, 두 구역이 1 s 비면 다시 가속. 정지 중에는 다음 단계로 넘어가지 않고, 치우면 그 자리에서 이어 간다.
- 구역 세트(`plan.py`): `full` 통로 주행·게이트, `cell` 셀 안 출차(옆 여유 0.1 m: 레일 로봇이 차 옆 0.14 m를 지남), `near` 칸 진입·차 집기·내려놓기·B 정차·언도크(경고 구역 없음), `idle` B 작업 대기(물리 설비 교대 중, 판정 쉼). 구역을 완전히 끄는 단계는 없다.
- 외부 일시정지 `/cell/hold`(std_msgs/Bool): `true`면 AMR은 같은 감속으로 서고, 로봇·캐리지는 하던 한 단계(이동)를 끝낸 뒤 멈춘다. 그동안 온 로봇 명령은 받아 두었다가 `false`가 오면 받은 순서대로 시작한다. 받아 두고 기다리던 명령(캐리지 대기 이동, 체결 대기)도 시작하지 않는다. 시퀀서는 일시정지 동안 응답 제한 시간을 세지 않는다.
- 숫자(반응 시간·여유·감속 배율)는 추정값이다. SICK S300·KMP 1500 안전 구역 사양을 찾으면 출처와 함께 `cell_runtime/safety.py`를 바꾼다.

## 토픽

내보내는 토픽:

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/clock` | rosgraph_msgs/Clock | 시뮬레이션 시계 |
| `/ground_truth`, `/odom` | nav_msgs/Odometry | AMR 자세 (매 물리 스텝, B~C는 물리 AMR) |
| `/tf` | tf2_msgs/TFMessage | odom → base_link |
| `/amr/work_station` | std_msgs/String | B 정차 JSON (`amr`, `order`, `cycle`, `station`, `pose`) |
| `/amr/state` | std_msgs/String | `picked`, `docked*`, `undocked`, `placed`, `charging`(충전 칸 주차, 공정 끝), `fault` (바뀔 때 1번) |
| `/amr/dock_pose` | geometry_msgs/PoseStamped | 도킹 확인 위치 |
| `/mount_robot/<side>/state`, `/fasten_robot/<side>/state` | std_msgs/String | `<wheel>:<step>:done\|fail:<r>\|busy` |
| `/amr/safety` | std_msgs/String | 안전 JSON (`amr`, `state` clear·slow·stop, `field` full·near·idle, `hold`, `nearest_m`, `stopped_s`), 바뀔 때 1번, latched |
| `/cell/hold_state` | std_msgs/String | 일시정지 JSON (`state` run·holding·held, `active` 끝내는 중인 칸, `deferred` 받아 둔 명령 수), latched |
| `/scan_front_left`, `/scan_rear_right` | sensor_msgs/LaserScan | 안전 라이다 (12.5 Hz, frame `LidarFL`·`LidarRR`) |
| `/mount_robot/<side>/joint_states`, `/fasten_robot/<side>/joint_states` | sensor_msgs/JointState | 팔 관절각·속도·힘 (기본 50 Hz `CN7_JOINT_HZ`, 0이면 끔). 설비가 만들어진 뒤부터 |
| `/mount_robot/<side>/feedback`, `/fasten_robot/<side>/feedback`, `/rail/<side>/feedback` | std_msgs/String | 진행 JSON (`t`, `job`, `busy`, `held`; 체결 `ctrl` 상태·측정값·`elapsed`; 레일 `pos`·`x`·`moving`). 기본 10 Hz `CN7_FEEDBACK_HZ` (`cell_runtime/feedback.py`) |
| `/amr/feedback` | std_msgs/String | AMR 진행 JSON `{"t", "amrs": [{"amr", "order", "step"(경로 단계 이름), "index", "total", "x", "y", "yaw", "lift", "speed", "in_cell", "safety"?, "carrying"?}]}`, 10 Hz (`CN7_FEEDBACK_HZ`) |

받는 토픽: `/cmd_vel`, `/amr/lift_cmd`(받아 두기만 함), `/cell/hold`(std_msgs/Bool, true 일시정지·false 이어서), `/wheel_cell/events`, `/wheel_cell/amr_release`, `/mount_robot/<side>/cmd`, `/fasten_robot/<side>/cmd` (`<wheel>:<step>`).

- 장착: `cn7_common/contract.py` 계약(단계 `prepare`, `wait_tire`, `pick`, `transfer`, `align`, `insert`, `release`, `home`, `judge`).
  실패 사유: `not_ready`, `not_docked`, `side`, `unknown_step`, `order`(같은 바퀴의 바로 앞 단계가 done이 아님, `prepare`는 바퀴 처음에만), `fault`, 그리고 장착 실패 사유(`pick`·`ik`·`jam`·`release`·`timeout`·`feed`).
- 체결: side left = FL·RL, right = FR·RR. 단계 `tighten`(전륜 F, 후륜 R), `reload`(R). 순서는 `FL:tighten` → `FL:reload` → `RL:tighten`.
  실패 사유: `not_ready`, `not_docked`, `side`, `unknown_step`, `state`(순서 위반), `fault`, 그리고 컨트롤러 실패 `timeout`·`ik`·`wheel`·`path`·`magazine`·`align`·`reload`·`nut`·`control`.
- 허가 `/wheel_cell/amr_release`: `{"amr","order","cycle","station"}`이 `/amr/work_station`과 같고 `work_complete`·`robots_clear`·`load_retained`·`route_clear`가 모두 true.
- 레일(레일 셀): `/rail/<side>/cmd` `"P+:move"`·`"P0:move"` → `/rail/<side>/state` `"<pos>:move:done|fail:<r>"`. 장착 캐리지만 이 토픽을 쓰고, 체결 캐리지는 `plant.fasten_prepare()`가 F↔R로 옮긴다.
  실패 사유: `not_ready`, `moving`, `mount_busy`, `mount_at_hub`, `fasten_not_clear`, `fault`. 허브 쪽 장착 단계(transfer·align·insert·release)는 FL·FR P+, RL·RR P0에서, 체결은 전륜 F, 후륜·재장전 R에서만 받는다.
- 그 밖은 [`../wheel_part/INTERFACE.md`](../wheel_part/INTERFACE.md).

## 확인

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=102
ros2 topic echo /amr/state --qos-durability transient_local
ros2 topic echo /fasten_robot/left/state
ros2 topic hz /mount_robot/left/joint_states      # 약 50 Hz (Play 뒤 설비가 준비되면)
ros2 topic echo /fasten_robot/left/feedback
ros2 topic pub --once /mount_robot/left/cmd std_msgs/msg/String "data: FL:pick"   # 2초 뒤 FL:pick:done
ros2 topic echo /amr/safety --qos-durability transient_local
ros2 topic echo /cell/hold_state --qos-durability transient_local
ros2 topic pub --once /cell/hold std_msgs/msg/Bool "data: true"    # 일시정지 → holding → held
ros2 topic pub --once /cell/hold std_msgs/msg/Bool "data: false"   # 이어서 진행 → run
```

`/amr/dock_pose`는 generic ROS2 Publisher의 중첩 필드 입력을 쓴다. Isaac 5.1 입력 이름은 `inputs:header:stamp:sec`처럼 `:`로 이어진다. 이름이 다르면 콘솔에 `DockPosePub... 입력 없음` 경고가 나오므로 `amr.py`의 `publish_station()`을 고친다.

## 다음 단계

2. 차 여러 대: 지금 물리 설비는 1사이클용이다. 2대째부터는 설비 초기화가 필요하다.
3. 속도: 체결 중에는 실시간보다 느리다. 위치 발행을 솎고, 드문 구독은 렌더 틱으로 옮긴다.
4. (끝남, 2026-11-30) 옛 Isaac AMR 도구 `isaac_amr_graph.py`·`isaac_live_ros.py`·`isaac_amr_bridge.py`·`isaac_record_speed.py`와 여기에 딸린 `isaac_record.py`·`isaac_record_push.py`·`isaac_phys_report.py`를 지웠다. `mission.py`·`amr_task.py` 등 ROS 노드는 유지한다.
