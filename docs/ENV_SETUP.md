# 환경 설정과 명령 모음

새 PC에서 처음 설정하고, 이후 매번 쓰는 명령을 한곳에 모았다(2026-12-03). 프로젝트 Python 환경은 저장소 루트의 두 개다(`venvs/app`, `venvs/judge`). 둘 다 git에 넣지 않고(`.gitignore`) PC마다 `setup.sh`로 새로 만든다. venv 안에는 절대경로가 있어 폴더째 복사하면 깨진다.

| 환경 | 위치 | 쓰는 곳 | 만드는 법 |
|---|---|---|---|
| app | `venvs/app` | 모니터, collector, services/control_tower 캡처, AMR 맵 도구(`usd_to_map.py`), pytest | `bash setup.sh app` |
| judge | `venvs/judge` | 타이어 판별·비전 서비스(torch, CUDA 12.8) | `bash setup.sh judge` |
| Isaac 내장 | `$ISAAC_SIM`(기본 `~/isaacsim`)의 `python.sh` | 통합 셀(`isaac/run.sh`) | Isaac Sim 설치 |

app·judge는 `--system-site-packages`로 만들어 시스템 ROS 2 Jazzy의 `rclpy`를 쓴다. 그래서 numpy는 1.x(`venvs/requirements-app.txt`가 `<2`로 고정)다. numpy 2를 넣으면 `rclpy`·`cv_bridge`가 깨질 수 있다. 통합 셀(Isaac + Nav2 + 시퀀서)은 venv 없이 시스템 `python3`와 Isaac 내장 Python으로 돈다.

## 1. 새 PC 설정 (순서대로)

```bash
git clone https://github.com/ROKEY-10-C1/cn7-map && cd cn7-map

# 시스템 패키지 (한 번, sudo). ROS 2 Jazzy 자체는 docs.ros.org 절차로 먼저 설치
sudo apt install -y python3-venv python3-colcon-common-extensions libxcb-cursor0 \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup
# 위 apt 설치는 `bash setup.sh apt`로 빠진 것만 설치해도 된다

bash setup.sh check      # 무엇이 빠졌는지 점검(아무것도 설치하지 않음)
bash setup.sh app        # 가벼운 app venv
bash setup.sh judge      # 판별 venv(torch 수 GB, GPU 있는 PC)
```

- Isaac Sim 5.x는 `~/isaacsim`에 풀거나 `export ISAAC_SIM=/경로`로 알려 준다(`isaac/run.sh`가 읽는다). Isaac이 없는 PC(관제 PC 등)는 `check`의 Isaac 항목을 무시한다.
- Isaac PC는 `bash setup.sh`(인자 없음)로 app과 judge를 한 번에 만든다.
- 이미 환경이 있으면 다시 실행해도 안전하다(venv를 덮어쓰지 않고 패키지만 맞춘다).
- 판별 모델(`model.pt`)은 git에 없다. 받은 파일을 `CN7_JUDGE_MODEL_SRC=<경로> bash setup.sh judge`로 복사한다.
- 시스템 Python이 `/usr/bin/python3`가 아니면 `CN7_PYTHON=<경로> bash setup.sh`로 지정한다(두 venv에 같이 쓴다). 드라이버 CUDA가 12.8 미만이거나 pypi에 닿지 않으면 setup.sh가 경고한다.
- collector를 쓰는 PC는 저장소 루트에 `.env`(`CELL_DB_URL=...` 한 줄)가 있어야 한다.

## 2. Isaac PC 실행

```bash
deactivate 2>/dev/null          # 켜 둔 venv가 있으면 끈다
export CN7_ROS_DOMAIN=103       # 기본 103. 운영 노드(collector 등)와 같게 맞춘다
# 도메인 바꾸기: pm2 서비스는 services/set_domain.sh <번호>, Isaac은 CN7_ROS_DOMAIN=<번호> isaac/run.sh --build(그래프에 구워짐)

# 통합 셀 한 번에: Isaac + Nav2 + mission + 시퀀서, 차 한 대 한 사이클(amr_task.py auto) 후 결과 출력
services/amr/run_cycle.sh [--no-build] [--t-max 600]

# 셀만 GUI로 보고 싶을 때(Isaac 내장 ROS)
./cell/run.sh --build --gui --play
./cell/run.sh --isaac                  # Isaac Sim 앱만 같은 환경으로 띄움
services/amr/run_cycle.sh --nodes-only           # 다른 터미널: 지도·mission·시퀀서(시스템 ROS)
```

- 첫 실행은 `services/amr/ws`를 `colcon build`한다(`cn7_fleet_msgs`). 로그는 `~/cn7_amr_logs/cycle_<시각>/`에 쌓인다.
- 시스템 ROS와 Isaac 내장 ROS는 서로 다른 터미널·프로세스에서 쓴다. 도메인·RMW는 기존 Bash 환경에서 상속한다.
- 첫 시작은 셰이더·자산 캐시 때문에 오래 걸린다(`[CellGraph]` 로그가 나올 때까지 최대 6분 대기).

## 3. 관제·보조 도구 실행

```bash
# 타이어 판별·비전 서비스 (judge venv)
bash services/vision/tire_judge/run_judge.sh
bash services/vision/vision_service/run_vision.sh

# collector (관제 PC, pm2가 실행). 직접 시험은:
set -a; . ./.env; set +a
venvs/app/bin/python -m pytest services/collectors/tests -q

# 모니터 화면(app venv)
source /opt/ros/jazzy/setup.bash
venvs/app/bin/cn7-monitor            # 이 PC에 화면이 없으면 QT_QPA_PLATFORM=offscreen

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

옛 환경(`amr_part/.venv`, `system_monitor/.venv`, `~/.cn7/collector-venv`, `~/.cn7/judge_venv`)은 이 PC에서 지웠고 코드도 더는 찾지 않는다. 다른 PC에 남아 있으면 `bash setup.sh`로 새로 만든 뒤 지우고, pm2 프로세스는 `pm2 restart`로 새 환경으로 옮긴다.
