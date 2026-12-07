# CN7 휠 조립 셀 (Isaac Sim + ROS 2)

NVIDIA Isaac Sim 5.1 안의 자동차 휠 조립 셀을 만든다. AGV가 CN7 차체를 셀에 들여오면 좌우 레일 위 로봇이 타이어를 차 허브에 가조립하고 너트를 체결한 뒤, 차를 출고 버퍼로 보낸다. 타이어 결함 판별, 손목 카메라 비전, 데이터 기록, 관제 화면까지 ROS 2로 연결했다.

## 주요 기능

1. **타이어 공급과 결함 판별**: 1F 배출구 카메라(`/World/TireOutletCam`)가 타이어마다 YOLO11s(`yolo11s_all8`, 타이어·휠 결함 8종 학습)로 결함을 판별한다. 불량이면 벨트에서 빼고 교체 타이어를 내보낸다.
2. **휠 장착**: 좌우 레일의 장착 캐리지(P+ / P0)에 실린 로봇이 타이어를 집어 허브 볼트에 걸어 놓는다. 전륜은 P+, 후륜은 P0에서 가조립한다.
3. **너트 체결**: 체결 캐리지(F / R)의 로봇이 손목 D455와 비전으로 스터드 위치를 잡고 너트를 체결한다. 허브 초기 위상은 실행마다 무작위(0~72°)다.
4. **AMR 이송**: Nav2·AMCL과 마커 정밀 도킹으로 차를 B 정차점에 한 번 도킹하고, 출차 뒤 출고 버퍼와 충전 칸으로 주차한다.
5. **셀 시퀀서**: 공정 순서, AMR 출발 허가, 캐리지 이동 인터록(두 베이스 2.5 m 이상, 팔이 차 옆을 벗어났을 때만 이동)을 관리한다.
6. **기록과 관제**: collector가 단계·바퀴·판정 결과를 PostgreSQL과 MinIO에 저장하고, 웹 관제 서버가 표시 전용 화면을 제공한다.

## 시스템 설계

```mermaid
flowchart LR
  subgraph IsaacPC["Isaac PC"]
    ISAAC["Isaac Sim 5.1<br/>설비 물리·장치 제어기<br/>(isaac/cell_runtime)"]
    BR["ROS 2 브리지(C++)"]
    SEQ["cell_sequencer<br/>공정 순서·AMR 허가"]
    MIS["mission.py + Nav2 AMCL<br/>AMR 주행·도킹"]
    OUT["tire_outlet_station<br/>배출구 이미지"]
  end
  subgraph VisionPC["관제·인식 PC"]
    JUDGE["tire_judge (YOLO11s)"]
    VIS["vision_service<br/>손목 비전"]
    COL["collector"]
    DB[("PostgreSQL / MinIO")]
    WEB["관제 서버 → 웹 브라우저"]
  end
  ISAAC <--> BR
  BR <-->|"토픽 / 액션"| SEQ
  BR <-->|"/amr_*, cmd_vel"| MIS
  OUT -->|"/tire_inspection/*"| JUDGE
  JUDGE -->|판정| OUT
  BR -->|손목 카메라| VIS
  VIS -->|"스터드·위상"| BR
  BR -->|"/cell/step_result"| COL
  COL --> DB --> WEB
```

| 층 | 위치 | 역할 |
|---|---|---|
| 설비·장치 제어기 | `isaac/cell_runtime/{physics,mount,fasten}/` | 물리, 단계 하나를 끝까지 수행하고 done/fail 보고, 장치 안전 인터록 |
| 공용 코드 | `common/` | 셀 배치·치수, AMR 경로, 장착·체결 비전 계산, 토픽 계약(`contract.py`) |
| 셀 시퀀서 | `services/amr/` | 공정 순서·허가, AMR 작업(`amr_task.py`), 주행(`mission.py`)과 Nav2 |
| 인식 | `services/vision/` | 타이어 판별 `tire_judge`, 장착·체결 비전 서비스 |
| 기록 | `services/collectors/` | 토픽 → DB·MinIO |
| 관제 | `services/control_tower/` | 수신 전용 서버와 웹 화면 |
| ROS 2 패키지 | `services/amr/ws/src/cn7_fleet_msgs` | `AmrTask` 액션 정의 |

아키텍처 상세는 [docs/RUNTIME_STRATEGY.md](docs/RUNTIME_STRATEGY.md), 공정 상태·인터록은 [docs/PROCESS_SCENARIO.md](docs/PROCESS_SCENARIO.md).

### 공정 플로우 차트

```mermaid
flowchart TD
  A["차량 적재·B 도킹<br/>(P+ 로봇이 전륜 타이어를 집어 대기)"] --> B["P+ 전륜 가조립·후퇴"]
  B --> C["P+ 후륜 타이어 집기"]
  B --> D["F 전륜 체결"]
  C --> E["타이어를 든 채 장착 캐리지 P0로 이동"]
  D --> F["체결 캐리지 R로 이동·재장전"]
  E --> G["P0 후륜 가조립"]
  F --> H["R 후륜 체결"]
  G --> H
  H --> I{"네 휠 체결·<br/>로봇 후퇴 확인"}
  I -->|통과| J["전방 출차<br/>(두 캐리지 시작 위치 복귀)"]
  J --> K["출고 버퍼 주차"] --> L["빈 AMR 충전 칸 주차 (공정 끝)"]
  I -->|실패| M["재시도 또는 중단"]
```

## 운영체제 환경

| 항목 | 값 (검증한 환경) |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy (desktop) + Navigation2, nav2-bringup |
| 시뮬레이터 | NVIDIA Isaac Sim 5.1.0 (내장 Python 3.11, ROS 2 Jazzy 브리지) |
| 시스템 Python | 3.12 |
| GPU·드라이버 | RTX 5080 Laptop 16 GB, 드라이버 580 이상 (CUDA 12.8 이상) |
| 통신 | Fast DDS, `ROS_DOMAIN_ID=103` |

## 사용한 장비

| 장비 | 역할 |
|---|---|
| Isaac PC (RTX 5080 Laptop GPU) | Isaac Sim 통합 셀, 시스템 ROS 2(시퀀서·Nav2) |
| 관제·인식 PC | 타이어 판별, 비전 서비스, collector, PostgreSQL, MinIO, 관제 서버 |
| 시뮬레이션 모델 | RS080N 로봇(장착 2대·체결 2대, 손목 RealSense D455와 144 mm 5축 헤드), KUKA KMP1500 AMR, CN7 차체·휠 |

PC 역할별 필요 항목은 [docs/ENV_SETUP.md](docs/ENV_SETUP.md).

## 폴더 구성

| 경로 | 내용 |
|---|---|
| `isaac/assets/`, `isaac/data/fasten/assets/`, `isaac/scene*/` | USD·URDF 시뮬레이션 에셋과 장면(메인 장면은 `isaac/run.sh --build`가 생성) |
| `isaac/cell_runtime/`, `isaac/tire_station/` | Isaac 안에서 도는 Python 제어 코드 |
| `common/` | Isaac 밖에서도 쓰는 공용 Python 코드 |
| `services/` | ROS 2 노드·서비스, ROS 2 워크스페이스 `services/amr/ws/src` (build·install·log 삭제됨) |
| `setup.sh` | 새 PC 설정·점검 |

## 의존성

| 구분 | 파일·명령 |
|---|---|
| Python (관제·collector·맵 도구·시험) | `venvs/requirements-app.txt` (numpy 1.x 고정: 시스템 rclpy 호환) |
| Python (타이어 판별, torch cu128) | `venvs/requirements-judge.txt` |
| apt | `python3-venv python3-colcon-common-extensions libxcb-cursor0 python3-opencv ros-jazzy-navigation2 ros-jazzy-nav2-bringup` |
| 장착 로봇 RS080N USD | 제출 zip에는 `isaac/data/mount/assets/rs080n/`에 **포함**. 저장소(git)에는 NVIDIA 자산 조건 때문에 없으므로, 폴더가 비면 `bash setup.sh assets`로 받는다 |

Ubuntu 24.04에 Isaac Sim 5.1을 풀어 두고 저장소를 받는다. NVIDIA 드라이버(580.65.06 이상), ROS 2 Jazzy, apt 패키지는 `setup.sh`가 있는지 확인해 없으면 설치한다. 드라이버를 새로 설치했으면 재부팅한다. 아래 명령은 모두 저장소 루트에서 실행한다.

```bash
git clone https://github.com/ROKEY-10-C1/cn7-map && cd cn7-map

bash setup.sh          # 드라이버·ROS 2 Jazzy·apt(sudo) → 자산 → ROS 통신·셸 설정 → venvs/app → venvs/judge → colcon 빌드 → 점검
bash setup.sh check    # 빠진 것만 점검
```

Isaac Sim 5.1은 `~/isaacsim`에 풀거나 `export ISAAC_SIM=<경로>`로 알려 준다. ROS·Isaac 셸 설정(`docs/env/bashrc_cn7.sh`)은 `setup.sh`가 `~/.bashrc`에 추가하므로 설치 뒤 새 터미널을 연다.

ROS 통신 설정(`docs/env/fastdds_whitelist.xml`)은 `127.0.0.1`과 팀 유선 IP `10.10.0.1~4`만 허용한다. PC를 여러 대 쓰는데 IP가 다르면 모든 PC에서 `CN7_PEERS="IP1 IP2" bash setup.sh ros`를 실행한다.

## 실행 순서

터미널 세 개를 쓴다(타이어 판별까지 하면 네 개). 시스템 ROS 2와 Isaac 내장 ROS는 터미널을 나눈다. 도메인은 모두 103이다.

```bash
# 터미널 1 — Isaac Sim 통합 셀 (첫 실행은 --build로 장면 생성, 셰이더 캐시로 몇 분 걸림)
CN7_ROS_DOMAIN=103 ./isaac/run.sh --build --gui --play

# 터미널 2 — 시스템 ROS 2: 지도·mission·셀 시퀀서·AMR 작업 (첫 실행이 ROS 2 워크스페이스를 colcon 빌드)
source /opt/ros/jazzy/setup.bash
CN7_ROS_DOMAIN=103 services/amr/run_cycle.sh --nodes-only

# 터미널 3 — 손목 카메라 비전 노드(필수: 없으면 장착·체결의 비전 단계가 실패한다)
CN7_ROS_DOMAIN=103 bash services/vision/vision_service/run_vision.sh

# 터미널 4 — 타이어 판별 노드(없으면 판정을 시뮬 10초 기다린 뒤 통과시킨다)
CN7_ROS_DOMAIN=103 bash services/vision/tire_judge/run_judge.sh
```

터미널 3·4는 터미널 2의 시퀀스가 시작되기 전에 띄워 둔다. PC를 나눌 때는 인식 PC에서 실행한다.

`--build`는 장면(`isaac/scene/cell_overlay.usda`, `cell_runtime.json`)에 **지금 저장소 폴더의 절대경로**를 넣는다. 새로 받은 PC는 장면 파일이 없어 `run.sh`가 알아서 만든다. 폴더를 옮겼으면 `--build`로 다시 만든다(안 하면 예전 폴더의 코드를 찾는다). `--isaac`으로 GUI를 열 때는 자동으로 만들지 않으므로 먼저 빌드해 둔다.

선택 항목(관제 PC): collector·관제 서버를 쓰는 PC는 저장소 루트에 `.env`가 있어야 한다. `cp .env.example .env` 후 `CELL_DB_URL`을 PostgreSQL 주소로 채운다(DB만 미리 만들면 표는 collector가 처음 켤 때 `services/collectors/schema.sql`로 만든다). MinIO 녹화 항목(`MINIO_*`, `CELL_S3_*`)은 `bash services/collectors/minio/setup.sh`가 채운다. 이때 `CELL_S3_ENDPOINT`가 비어 있으면 `http://10.10.0.4:9000`을 넣으므로, MinIO를 다른 PC에 설치하면 그 PC 주소로 고친다. collector와 관제 서버는 [docs/ENV_SETUP.md](docs/ENV_SETUP.md)의 PC 역할별 절과 `services/control_tower/run_tower.sh`를 따른다.

설치 확인(시험):

```bash
venvs/app/bin/python -m pytest -q common/tests isaac/tests services/amr/tests
```
