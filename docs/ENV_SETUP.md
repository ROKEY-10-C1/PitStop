# 환경 설정과 명령 모음

새 PC에서 처음 설정하고, 이후 매번 쓰는 명령을 한곳에 모았다(2026-12-03). 프로젝트 Python 환경은 저장소 루트의 두 개다(`venvs/app`, `venvs/judge`). 둘 다 git에 넣지 않고(`.gitignore`) PC마다 `setup.sh`로 새로 만든다. venv 안에는 절대경로가 있어 폴더째 복사하면 깨진다.

| 환경 | 위치 | 쓰는 곳 | 만드는 법 |
|---|---|---|---|
| app | `venvs/app` | 모니터, collector, services/control_tower 캡처, AMR 맵 도구(`usd_to_map.py`), pytest | `bash setup.sh app` |
| judge | `venvs/judge` | 타이어 판별·비전 서비스(torch, CUDA 12.8) | `bash setup.sh judge` |
| Isaac 내장 | `$ISAAC_SIM`(기본 `~/isaacsim`)의 `python.sh` | 통합 셀(`isaac/run.sh`) | Isaac Sim 설치 |

app·judge는 `--system-site-packages`로 만들어 시스템 ROS 2 Jazzy의 `rclpy`를 쓴다. 그래서 numpy는 1.x(`venvs/requirements-app.txt`가 `<2`로 고정)다. numpy 2를 넣으면 `rclpy`·`cv_bridge`가 깨질 수 있다. 통합 셀(Isaac + Nav2 + 시퀀서)은 venv 없이 시스템 `python3`와 Isaac 내장 Python으로 돈다.

## 0. 검증한 시스템 (2026-12-04, Isaac PC `IsaacSim04`)

새 PC는 아래와 같은 버전을 맞추는 것이 가장 안전하다. 이 표의 시스템 설치(apt·ROS·Isaac·드라이버)는 이 PC에 이미 깔린 것을 기록한 것이고, 빈 PC에서 처음부터 깔아 보지는 않았다.

| 항목 | 검증한 값 | 설치 |
|---|---|---|
| OS | Ubuntu 24.04.5 LTS (커널 6.14) | — |
| GPU·드라이버 | RTX 5080 Laptop 16 GB, 드라이버 580.178.04 (CUDA 13.0) | NVIDIA 드라이버. 판별 torch는 CUDA 12.8 이상 드라이버 필요 |
| Isaac Sim | **5.1.0** (`~/isaacsim`, 약 20 GB, 내장 Python 3.11) | NVIDIA 배포본을 풀고 `ISAAC_SIM`으로 위치 지정. 장착 로봇 URDF·Lula 설정과 ROS2 브리지(jazzy)가 이 안에 들어 있다 |
| ROS 2 | Jazzy desktop + navigation2·nav2-bringup 1.3.14, slam-toolbox 2.8.5, cv-bridge, vision-msgs, xacro, robot-state-publisher, rviz2 | docs.ros.org Jazzy 절차 → `bash setup.sh apt` |
| 시스템 Python | 3.12.3 (numpy 1.26.4, OpenCV 4.6.0 — apt 기본) | Ubuntu 기본 |
| 빌드 도구 | colcon (`python3-colcon-common-extensions`) | `bash setup.sh apt` |
| ROS 통신 | Fast DDS(`rmw_fastrtps_cpp`), 유선 10.10.0.1~4만 쓰는 설정 `~/.ros/fastdds_whitelist.xml` | `bash setup.sh ros` ([예시](env/fastdds_whitelist.xml)) |
| 셸 설정 | `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `FASTRTPS_DEFAULT_PROFILES_FILE`, `ISAAC_SIM`, 수업용 `ros_set`·`isaac`·`isaac_python`·`isaac_ros` | [env/bashrc_cn7.sh](env/bashrc_cn7.sh)를 `~/.bashrc`에 추가 |
| node·pm2 | Isaac PC에는 없음 | 관제 PC만: `services/collectors/minio/setup.sh`가 `~/.cn7/node`에 설치 |

### PC 역할별로 필요한 것

| 역할 | 필요한 것 | setup.sh |
|---|---|---|
| Isaac PC (통합 셀) | Isaac Sim 5.1, ROS 2 Jazzy + Nav2, colcon, GPU, 장착 로봇 자산, ROS 통신 설정 | `bash setup.sh` (assets + ros + app + judge) |
| 관제 PC | ROS 2 Jazzy, `venvs/app`, `.env`(CELL_DB_URL), PostgreSQL, MinIO, pm2 | `bash setup.sh ros && bash setup.sh app`, MinIO는 `services/collectors/minio/setup.sh` |
| 판별·비전만 도는 PC | ROS 2 Jazzy, GPU, `venvs/judge`, 판별 모델 | `bash setup.sh ros && bash setup.sh judge` |

### git에 없는 파일과 받는 법

| 파일 | 왜 없나 | 받는 법 |
|---|---|---|
| 장착 로봇 RS080N USD (`isaac/data/mount/assets/rs080n/`, 2개 5.7 MB) | NVIDIA Isaac Sim 자산 조건(저장소가 공개) | `bash setup.sh assets` (NVIDIA 공개 주소에서 5.1판을 받는다. 그 안에서 더 참조하는 파일 없음) |
| RS080N URDF·Lula 설정 | Isaac Sim 설치에 들어 있음 | Isaac Sim 5.1 설치 |
| 통합 셀 장면 `isaac/scene/cell_*.usda`·`cell_runtime.json` | 빌드 산출물 | `isaac/run.sh --build` 첫 실행이 만든다 |
| 판별 patchcore `model.pt` | 큰 학습 결과 | 판별에 patchcore를 쓰는 PC만 `CN7_JUDGE_MODEL_SRC=<경로> bash setup.sh judge` (기본 YOLO 모델은 git에 있다) |
| `.env` | DB 비밀번호 | collector·관제 PC에서 직접 만든다 |
| `services/amr/ws/install` | colcon 빌드 산출물 | `services/amr/run_cycle.sh` 첫 실행이 빌드 |

나머지 장면 USD(차체·휠·AMR·체결 공구·건물·컨베이어)는 모두 git에 있고, 서로 참조하는 파일도 저장소 안에서 다 찾아진다(2026-12-04 의존성 검사). git 밖 옛 폴더(`wheel_mount_sim/`, `wheel_cell/`, `wheel_fasten_sim/`, `amr_nav/`, `omnigraph/`, `cn7_common/` 등)는 지금 코드가 쓰지 않는다. Isaac PC(IsaacSim04)에서는 2026-12-04에 `~/cn7_archive/map_old_20261204/`로 옮겼다(옛 벤치 결과를 찾을 때만 본다).

## 1. 새 PC 설정 (순서대로)

```bash
git clone https://github.com/ROKEY-10-C1/cn7-map && cd cn7-map

# 시스템 패키지 (한 번, sudo). ROS 2 Jazzy 자체는 docs.ros.org 절차로 먼저 설치
sudo apt install -y python3-venv python3-colcon-common-extensions libxcb-cursor0 python3-opencv \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup
# 위 apt 설치는 `bash setup.sh apt`로 빠진 것만 설치해도 된다

cat docs/env/bashrc_cn7.sh >> ~/.bashrc   # 한 번만. ROS_DOMAIN_ID를 PC 번호로 고치고 새 터미널을 연다
bash setup.sh check      # 무엇이 빠졌는지 점검(아무것도 설치하지 않음)
bash setup.sh assets     # 장착 로봇 USD 받기(인터넷 필요)
bash setup.sh ros        # ROS 통신 설정 복사(있으면 덮어쓰지 않음)
bash setup.sh app        # 가벼운 app venv
bash setup.sh judge      # 판별 venv(torch 수 GB, GPU 있는 PC)
```

- Isaac Sim **5.1**을 `~/isaacsim`에 풀거나 `export ISAAC_SIM=/경로`로 알려 준다. `isaac/run.sh`, 장면 빌드 스크립트, 장착 코드(`common/paths.py`)가 모두 이 값을 읽는다(예전 이름 `ISAAC_SIM_ROOT`도 받는다). Isaac이 없는 PC(관제 PC 등)는 `check`의 Isaac 항목을 무시한다.
- Isaac PC는 `bash setup.sh`(인자 없음)로 assets·ros·app·judge를 한 번에 한다.
- 이미 환경이 있으면 다시 실행해도 안전하다(venv·자산·통신 설정을 덮어쓰지 않는다).
- 새 PC의 유선 IP가 10.10.0.1~4가 아니면 `~/.ros/fastdds_whitelist.xml`에 그 IP를 더하고, 다른 PC들의 같은 파일에도 더한다. 안 하면 서로의 노드가 안 보인다(`check`가 알려 준다).
- 판별 모델(`model.pt`)은 git에 없다. 받은 파일을 `CN7_JUDGE_MODEL_SRC=<경로> bash setup.sh judge`로 복사한다.
- 시스템 Python이 `/usr/bin/python3`가 아니면 `CN7_PYTHON=<경로> bash setup.sh`로 지정한다(두 venv에 같이 쓴다). 드라이버 CUDA가 12.8 미만이거나 pypi에 닿지 않으면 setup.sh가 경고한다.
- collector를 쓰는 PC는 저장소 루트에 `.env`(`CELL_DB_URL=...` 한 줄)가 있어야 한다.

### 설치 확인 시험 (폴더별로 돌린다)

저장소 맨 위에서 `pytest`를 한 번에 돌리면 Isaac 안에서만 되는 모듈(PhysxSchema 등)까지 모아 오다 멈춘다. 폴더별로 돌린다.

```bash
source /opt/ros/jazzy/setup.bash
for d in common/tests services/amr/tests services/collectors/tests services/control_tower/app/tests \
         isaac/tests isaac/tire_station/tests services/vision/tire_judge/tests; do
  venvs/app/bin/python -m pytest -q $d | tail -1
done
```

2026-12-04 새로 받은 저장소에서 모두 통과했다. 단 `isaac/tire_station/tests/test_live.py`의 2개는 배출구 코드(12/03) 변경 뒤 시험이 갱신되지 않아 실패한다(환경 문제 아님). collector 시험 6개는 DB가 없으면 건너뛴다.

## 2. Isaac PC 실행

```bash
deactivate 2>/dev/null          # 켜 둔 venv가 있으면 끈다
export CN7_ROS_DOMAIN=103       # 기본 103. 운영 노드(collector 등)와 같게 맞춘다
# 도메인 바꾸기: pm2 서비스는 services/set_domain.sh <번호>, Isaac은 CN7_ROS_DOMAIN=<번호> isaac/run.sh --build(그래프에 구워짐)

# 통합 셀 한 번에: Isaac + Nav2 + mission + 시퀀서, 차 한 대 한 사이클(amr_task.py auto) 후 결과 출력
services/amr/run_cycle.sh [--no-build] [--t-max 600]

# 셀만 GUI로 보고 싶을 때(Isaac 내장 ROS)
./isaac/run.sh --build --gui --play
./isaac/run.sh --isaac                  # Isaac Sim 앱만 같은 환경으로 띄움
services/amr/run_cycle.sh --nodes-only           # 다른 터미널: 지도·mission·시퀀서(시스템 ROS)
```

- 첫 실행은 `services/amr/ws`를 `colcon build`한다(`cn7_fleet_msgs`). 로그는 `isaac/output/cycle_logs/cycle_<시각>/`에 쌓인다(git 제외).
- 시스템 ROS와 Isaac 내장 ROS는 서로 다른 터미널·프로세스에서 쓴다. 도메인·RMW는 기존 Bash 환경에서 상속한다.
- 첫 시작은 셰이더·자산 캐시 때문에 오래 걸린다(`[CellGraph]` 로그가 나올 때까지 최대 6분 대기).

### 실행 폴더와 빌드 산출물

- `isaac/run.sh --build`는 장면(`isaac/scene/cell_overlay.usda`, `cell_runtime.json`)에 **그 폴더의 절대경로**를 넣는다. 폴더를 옮기거나 새로 받으면 첫 실행은 반드시 `--build`로 다시 만든다(안 하면 다른 폴더의 코드로 돈다).
- 개발과 실행은 저장소 폴더 하나에서 한다(사본을 따로 받지 않는다, 2026-12-04). 실행 출력은 모두 저장소 안 `isaac/output/`(git 제외)에 쌓인다: 사이클 로그 `cycle_logs/`, 녹화 로그·`--rev` worktree `record/`, 체결 비전 실패 사진 `vision_fail/`.
- 다른 커밋을 따로 돌려야 하면 사본 대신 git worktree를 쓴다(`record_cycle.sh --rev`가 이 방식).

## 2-1. 녹화·재생·영상 (Isaac PC)

따로 설치할 것은 없다. Isaac PC 설정(위 1절)이 끝나면 된다. 영상 만들기만 시스템 `python3-opencv`(H.264 `avc1` 저장, `bash setup.sh apt`에 포함)를 쓴다.

```bash
# 녹화: 공정 끝에 docs/replay/<날짜-시각>.npz 저장 후 바로 실시간 재생(반복)
CN7_RECORD=1 CN7_ROS_DOMAIN=103 ./isaac/run.sh --build --gui --play
CN7_ROS_DOMAIN=103 services/amr/run_cycle.sh --nodes-only        # 다른 터미널
isaac/tools/record_cycle.sh [--rev <커밋>] [--isaac-only]          # 위 두 개 + 작업 보내기를 한 번에(로그 isaac/output/record/logs/)

# 재생(물리 없이 기록만, 시퀀서 불필요)
CN7_ROS_DOMAIN=103 ./isaac/run.sh --build --gui --play --replay-file docs/replay/<파일>.npz

# 영상: 녹화를 30 fps mp4로(Isaac GUI 창을 띄워 화면을 한 장씩 저장)
isaac/tools/replay_movie.sh docs/replay/<파일>.npz [out.mp4]
CN7_MOVIE_STRIDE=30 isaac/tools/replay_movie.sh ...                # 미리보기(카메라 구도 확인)
```

- 녹화 중에는 장착 비전·판별 노드가 같은 도메인에 떠 있어야 한다(관제 PC의 pm2, 또는 이 PC에서 `services/vision/vision_service/run_vision.sh`·`services/vision/tire_judge/run_judge.sh`).
- 녹화 파일(`docs/replay/*.npz`, 한 개 약 5 MB)은 git 제외다. 다른 PC에서 재생하려면 파일을 복사하거나, 남길 것만 `git add -f`(지금 git에는 `20261201-200635.npz` 하나). mp4는 git에 올리지 않는다.
- 재생은 녹화 때와 같은 구성(`CN7_TWO_AMR` 등)으로 빌드해야 한다. 자세한 내용: [녹화·재생](replay/README.md).
- `--rev <커밋>`은 그 커밋을 `isaac/output/record/<커밋>`에 worktree로 꺼내 녹화한다(main은 그대로).

## 3. 관제·보조 도구 실행

```bash
# 타이어 판별·비전 서비스 (judge venv)
bash services/vision/tire_judge/run_judge.sh
bash services/vision/vision_service/run_vision.sh

# collector (관제 PC, pm2가 실행). 직접 시험은:
set -a; . ./.env; set +a
venvs/app/bin/python -m pytest services/collectors/tests -q

# 관제 화면(app venv, 관제 PC는 pm2가 실행). 브라우저로 http://127.0.0.1:8770
services/control_tower/run_tower.sh   # 다른 PC에서 보려면 CN7_TOWER_BIND=0.0.0.0

# AMR 맵 변환, 시험
venvs/app/bin/python services/amr/usd_to_map.py isaac/scene/wheel_cell.usda <출력 폴더> --z-min 0.05 --z-max 2.0
venvs/app/bin/python -m pytest services/amr/tests -q
```

## 4. 막혔을 때

| 증상 | 확인 |
|---|---|
| `ROS2 브리지 lib 없음` | `ISAAC_SIM` 경로(`ls $ISAAC_SIM/exts/isaacsim.ros2.bridge/jazzy/lib`) |
| `ros2` 명령이 다른 Python을 잡는다 | `which python3`가 `venvs/app`·`venvs/judge`면 `deactivate`. `run_cycle.sh`는 PATH에서 venv를 스스로 걸러 낸다 |
| 노드끼리 서로 안 보인다 | 터미널마다 `echo $ROS_DOMAIN_ID $RMW_IMPLEMENTATION`이 같은지, `ros2 node list` |
| Qt 화면이 안 뜬다 | `libxcb-cursor0` 설치, 없으면 `QT_QPA_PLATFORM=offscreen` |
| torch가 GPU를 못 본다 | `venvs/judge/bin/python -c "import torch;print(torch.cuda.is_available())"`, CUDA 12.8이 아니면 `venvs/requirements-judge.txt`의 index·버전 조정 |

옛 환경(`amr_part/.venv`, `system_monitor/.venv`, `~/.cn7/collector-venv`, `~/.cn7/judge_venv`, 판별 학습용 `~/anomaly_venv`)은 이 PC에서 지웠고 코드도 더는 찾지 않는다. 다른 PC에 남아 있으면 `bash setup.sh`로 새로 만든 뒤 지우고, pm2 프로세스는 `pm2 restart`로 새 환경으로 옮긴다.
