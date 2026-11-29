# OmniGraph 셀에 실제 체결 로봇 넣기 (1단계)

## 왜
OmniGraph 셀(`omnigraph/`)의 로봇 칸 4개가 모두 가짜 로봇이다. 외부 ROS2 노드(시퀀서, 나중에 중앙 관제)가
실제 로봇 시간과 결과로 공정을 시험하려면 로봇이 실제 물리로 움직여야 한다. 체결은 USD drive만 쓰므로
먼저 옮기고, 장착(`MountSide`는 `CellEnv`에 묶임)은 다음 단계로 둔다.

## 목표
- `fasten_left`·`fasten_right` 칸을 `wheel_fasten_sim/fastening.py`의 `FastenController`로 바꾼다.
  B에서 전륜 체결 → B→C 이동 중 재장전 → C에서 후륜 체결. 너트 20개가 실제 물리로 결합된다.
- 실행 두 가지: GUI에서 `cell_scene.usda` 열고 Play, 그리고 헤드리스 `omnigraph/run_headless.py`.
  둘 다 ROS2 송수신은 그래프의 C++ 노드가 맡는다(`spin_once` 없음).
- 외부 시퀀서가 ROS2로 순서를 정한다. 검증용 시퀀서 `omnigraph/tools/cell_sequencer.py`를 둔다.

## 비목표
- 실제 장착 로봇(`MountSide`) 이식. 장착 칸은 가짜 로봇으로 두고, 후륜 가조립은 기존 체결 시험과 같은
  모사(`FastenCell.mount_rear`)로 만든다.
- 차 여러 대 연속 처리. AMR 경로는 지금처럼 1대 1사이클이다.
- 중앙 관제 인터페이스 정의.

## 방법 비교 (선택: 1)
1. **B~C 구간만 물리 설비로 교대 (선택)** — `wheel_fasten.usda`의 물리 AMR·리프트·차·허브·휠·로봇·매거진을
   장면에 겹치고, AMR이 B에 도착하면 보이는 차를 물리 차로 바꾼다. B→C는 검증된 힘 구동(`drive_deck`)으로
   움직이고, C에서 언도크할 때 다시 운동학 AMR로 바꾼다. 체결 시험에서 검증한 조건이 그대로 유지된다.
2. 물리 AMR이 전체 경로를 따라감 — 입고·출고까지 물리 차가 실려야 해서 적재 검증 범위가 커진다.
3. 장면에 체결 설비를 새로 생성 — 검증된 USD를 다시 만들어야 해서 정밀도 재검증이 필요하다.

## 구성
- 장면: `cell_scene.usda` subLayers = `[cell_overlay.usda, ../wheel_fasten_sim/wheel_fasten.usda, wheel_cell.usda]`.
  두 장면은 같은 World 좌표다(B 2.27 m, C 4.99 m, 체결 로봇 y ±2.5 m). 공장 쪽 보이기용 체결 로봇·매거진은
  숨기고, 체결 장면의 조명·카메라는 끈다. 물리 장면은 체결 장면의 `/World/Physics`(240 Hz)를 쓴다.
- `cell_runtime/fasten.py`
  - `FastenPlant`: 물리 설비 보이기·숨기기, 측면별 후륜 가조립, B 출발 조건 확인, 이송 유지 관절, B→C 힘 구동과
    적재 상대 위치 검사, C 도착 확인. 로직은 `FastenCell` 메서드를 그대로 쓴다.
  - `FastenRobot(RobotSlot)`: `<corner>:tighten` → `request_fasten`, `<corner>:reload` → `request_reload`.
    컨트롤러 `DONE`이면 `done`, `FAILED`면 `fail:<사유>`.
- `amr.py`: B 정차 시 설비 활성화(`docked_b`), B→C는 설비가 구동하고 AMR 자세는 물리 AMR을 따른다.
  C에서 언도크할 때 운동학 AMR로 되돌리고 차의 Fitted 휠·너트를 보인다.
- 인터록(시뮬레이터 내부, 외부 허가와 별개): B 출발은 전륜 체결 완료(또는 재장전 중)와 후륜 가조립 유지 확인 후,
  C 출발은 후륜 체결 완료와 로봇 후퇴 후. 조건이 안 되면 허가가 와도 기다린다.
- 런타임 USD 변경은 session 레이어에만 쓴다. Stop하면 session을 비우고 설비·컨트롤러를 새로 만든다.

## 토픽 (추가·변경)
- `/fasten_robot/<side>/cmd` `"<corner>:tighten"`, `"<corner>:reload"` → `/fasten_robot/<side>/state`
  `"<corner>:<step>:done|fail:<reason>|busy"`. side left = FL·RL, right = FR·RR.
- 후륜 물리 휠은 B 도착 때 숨긴 채 만들고, 장착 가짜 로봇이 RL·RR의 `insert`를 끝내면 보인다(아래 결과 참고).
- `AUTO_RELEASE_S`는 환경 변수 `CN7_AUTO_RELEASE`로 바꿀 수 있다(`none`이면 외부 허가만).

## 검증
- 헤드리스 + 검증용 시퀀서: picked → A → B 전륜 체결(10개) → B→C 이동·재장전 → C 후륜 체결(10개) → undocked → placed.
- B→C 적재 상대 위치가 체결 시험 기준 이내, 오류 없음.
- 미검증으로 남길 것: GUI Play 수동 확인(사람이 확인), Isaac PC(10.10.0.1) 배포.

## 빌더 몫으로 남김
- 장착 가짜 로봇 단계별 시간, 로그 주기, 시퀀서 타임아웃 값.

## 결과 (2026-11-29, 이 PC: RTX 5080 Laptop, Isaac Sim 5.1, 헤드리스)
- `CN7_AUTO_RELEASE=none ./omnigraph/run.sh --build` + `./omnigraph/tools/cell_sequencer.sh`: 외부 시퀀서 ROS2 명령만으로
  picked → A → B 전륜 체결 → B→C 이동 → C 후륜 체결 → undocked → placed → 시작 자리. 시뮬레이터·시퀀서 종료 코드 0.
- 체결(물리 시간): FL·FR tighten 11.7 s(안착 오차 0.148/0.155 mm), reload 4.9 s, RL·RR tighten 12.0 s(0.160/0.152 mm). 너트 20개.
- B→C 적재 상대 편차(mm): 차-리프트 0.019, 리프트-차대 0.29, 휠-허브 0.013, 타이어-림 0.08, 너트-허브 0.076. C 정차 최대 속도 0.0073 m/s.
- 속도: 대기·이동 구간 실시간 약 1.0배, 체결 중 0.3~0.5배(런타임 파이썬이 물리 10 s당 최대 10 s). 전체 물리 238 s에 실제 347 s.

### 구현 중 바뀐 점
- **ROS2 브리지 lib는 Isaac 시작 전에 `LD_LIBRARY_PATH`로 넣는다.** 실행 중 `ros_env.py` 미리 올리기는 체결 장면 첫 렌더에 죽는다 → `omnigraph/run.sh`.
- **generic ROS2Publisher는 처음 두 번 실행에 발행하지 않는다**(execOut 횟수로 확인). 바뀔 때만 실행하던 상태 토픽의 첫 두 메시지가
  사라지고 있었다(이전 결과의 "각 1번만 발행"은 콘솔 로그 기준이었다). Runtime이 시작 두 스텝에 모든 발행 노드를 빈 값으로 실행한다.
- 빌더는 저장 후 장면을 다시 연다(열린 장면에서 조명 묶음 타입을 바꾸면 다음 프레임에 죽음).
- 후륜 물리 휠을 전륜 체결 뒤(장착 insert 시점)에 만들면 RR 휠이 허브에 붙은 채(0.22 mm) 고정돼 C에서 `fail:wheel`이 났다(같은 타이밍에서 2회 재현).
  독립 체결 시험과 같이 B 도착 때 만들고, 장착 insert 완료 때 보이게 바꿨다.
- 같은 domain에 시뮬레이터가 둘 뜨면 시퀀서가 다른 쪽 latched 상태를 받아 꼬인다. 한 번에 하나만 띄운다.

### 미검증
- GUI Play(`run.sh --gui`, `run.sh --isaac`) 수동 확인, Stop → Play 재시작 시 설비 초기화.
- Isaac PC(10.10.0.1) 배포, 다른 팀 노드(`cell_node.py` 등)와의 연동.

## 2단계: 실제 장착 로봇 (2026-11-29, 진행 중)

standalone `wheel_mount_sim/mount_control.py --fasten`(고정 셀, seed 1·2 성공)과 같은 제어를 `omnigraph/cell_runtime`으로 옮긴다
([런타임 전략](../../RUNTIME_STRATEGY.md): 제어 로직은 `cell_runtime` 하나).

- 장면: B~C 체결 장면(`wheel_fasten.usda`) 겹치기를 뺀다. 체결 로봇 2대·매거진만 같은 `/World` 경로로 참조하고,
  물리 장면은 `physics.Cell`과 같은 경로·값(`/World/Live/Physics`, 240 Hz)으로 미리 만든다.
- 설비(`cell_runtime/plant.py` `CellPlant`): 첫 물리 스텝에 예약해 다음 앱 업데이트(물리 스텝 밖)에서 `physics.Cell`을 session 아래
  live 레이어에 만든다(`wheel_cell/play.py` 라이브 모드와 같은 방식). 몇 스텝 뒤 텐서 뷰·`MountSide` 2대·`FastenController` 2대를 만든다.
  `mount_control.CellEnv`에 장면을 열지 않고 타임라인 스텝을 쓰는 붙이기 모드(`stage=`, `bind()`, `graph_step()`)를 더했다.
- AMR 교대: A 도킹 때 보이는 AMR·차 → 물리 차(A에 주차해 둔 것). A→B·B→C는 `car_move` + `car_align`. C 언도크 때 되돌린다.
- 로봇 칸 4개 모두 실제: 장착 `<wheel>:<step>`(prepare … judge, 허브 쪽 단계는 그 바퀴 정차점에서만), 체결 `tighten`(전륜 B, 후륜 C),
  `reload`(C에서만).
- 인터록: A 출발 = FL·FR mounted, B 출발 = RL·RR mounted + 전륜 체결 완료, C 출발 = 후륜 체결 완료. A·B 출발 전 휠-허브 간격 10 mm 이하.
- 설정: `run.sh`가 `MOUNT_FIXED=1`, `CELL_CONFIG=wheel_mount_sim/config/fixed.json`을 프로세스 시작 전에 정한다. `CN7_SEED`(기본 1),
  `CN7_FAKE_ROBOTS=1`이면 모두 가짜 로봇(설비 없이 경로·토픽만).
