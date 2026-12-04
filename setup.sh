#!/usr/bin/env bash
# 이 PC에 프로젝트 Python 환경을 만든다(처음 한 번, 다시 실행해도 안전). venv는 저장소 루트에 만든다(venvs/app=app, venvs/judge=판별, git 제외).
#   bash setup.sh          # app + judge
#   bash setup.sh app      # 모니터·collector·시험·맵 도구만 (가볍다)
#   bash setup.sh judge    # 타이어 판별(torch, CUDA 12.8 기준)만
#   bash setup.sh apt      # 빠진 apt 패키지(venv·colcon·Qt·Nav2)를 sudo로 설치(ROS 2 Jazzy 본체는 제외)
#   bash setup.sh check    # 설치 없이 이 PC에 빠진 것만 점검(Isaac Sim·ROS·Nav2·GPU·venv)
#   CN7_APP_VENV=/경로 CN7_JUDGE_VENV=/경로 bash setup.sh   # 위치 변경(기본은 저장소 루트 venvs/app, venvs/judge)
#   CN7_PYTHON=/usr/bin/python3.12 bash setup.sh   # 시스템 Python 지정(기본 /usr/bin/python3, 두 venv에 같이 쓴다)
#   CN7_JUDGE_MODEL_SRC=<model.pt 경로> bash setup.sh judge   # 판별 모델 복사(모델은 git에 없다)
#   ISAAC_SIM=/opt/isaacsim bash setup.sh check   # Isaac Sim 위치(기본 ~/isaacsim, isaac/run.sh와 같다)
# Isaac Sim 통합 셀(isaac/run.sh)은 Isaac 내장 Python을 쓰므로 여기서 만들지 않는다.
set -euo pipefail
REPO=$(cd "$(dirname "$0")" && pwd)
APP_VENV=${CN7_APP_VENV:-$REPO/venvs/app}
export CN7_JUDGE_VENV=${CN7_JUDGE_VENV:-$REPO/venvs/judge}
what=${1:-all}
export CN7_PYTHON=${CN7_PYTHON:-/usr/bin/python3}
JUDGE_MODEL=${CN7_JUDGE_MODEL:-$REPO/services/vision/tire_judge/models/patchcore/model.pt}

check() {  # 설치하지 않고 상태만 본다. 빠진 것이 있으면 1을 돌려준다
  local bad=0 ISAAC=${ISAAC_SIM:-$HOME/isaacsim}
  ok() { echo "  [ok]  $1"; }; no() { echo "  [없음] $1  ->  $2"; bad=1; }
  echo "== 점검 ($(hostname)) =="
  [ -x "$ISAAC/python.sh" ] && ok "Isaac Sim $ISAAC" || no "Isaac Sim ($ISAAC)" "설치 후 ISAAC_SIM=<경로> 지정 (Isaac PC만 필요)"
  [ -d "$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib" ] && ok "Isaac 내장 ROS2 브리지(jazzy)" || no "Isaac ROS2 브리지 lib" "Isaac Sim 5.x 설치 확인"
  [ -f /opt/ros/jazzy/setup.bash ] && ok "시스템 ROS 2 Jazzy" || no "ROS 2 Jazzy" "docs.ros.org Jazzy 설치"
  for p in navigation2 nav2-bringup; do dpkg -s "ros-jazzy-$p" >/dev/null 2>&1 && ok "ros-jazzy-$p" || no "ros-jazzy-$p" "sudo apt install ros-jazzy-$p"; done
  command -v colcon >/dev/null && ok colcon || no colcon "sudo apt install python3-colcon-common-extensions"
  nvidia-smi >/dev/null 2>&1 && ok "NVIDIA GPU" || no "NVIDIA GPU" "Isaac Sim·판별에 필요(드라이버 설치)"
  [ -x "$APP_VENV/bin/python" ] && ok "app venvs/app" || no "venvs/app" "bash setup.sh app"
  [ -x "$CN7_JUDGE_VENV/bin/python" ] && ok "판별 venvs/judge" || no "venvs/judge" "bash setup.sh judge"
  [ -f "$JUDGE_MODEL" ] && ok "판별 모델 model.pt" || echo "  [참고] 판별 모델 없음($JUDGE_MODEL): 판별을 쓸 PC는 CN7_JUDGE_MODEL_SRC=<경로> bash setup.sh judge"
  [ -f "$REPO/services/amr/ws/install/setup.bash" ] && ok "amr/ws 빌드됨" || echo "  [참고] amr/ws 미빌드: services/amr/run_cycle.sh 첫 실행이 colcon build한다"
  [ -f "$REPO/.env" ] && ok ".env(CELL_DB_URL, collector용)" || echo "  [참고] .env 없음: collector를 쓸 PC에서만 필요(CELL_DB_URL 한 줄)"
  [ $bad = 0 ] && echo "모두 준비됨" || echo "위 [없음]을 채우면 된다. Isaac이 없는 PC는 Isaac 항목만 무시해도 된다."
  return $bad
}

warn() { echo "경고: $*" >&2; }
case "$what" in all|app|judge|check|apt) ;; *) echo "사용법: $0 [all|app|judge|check|apt]" >&2; exit 2 ;; esac
if [ "$what" = apt ]; then  # 빠진 패키지만 설치한다. ROS 2 Jazzy 본체는 저장소 등록이 필요해 docs.ros.org 안내대로 먼저 설치한다.
  [ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy가 없다. docs.ros.org Jazzy 설치 후 다시 실행" >&2; exit 1; }
  want=(python3-venv python3-colcon-common-extensions libxcb-cursor0 ros-jazzy-navigation2 ros-jazzy-nav2-bringup)
  miss=(); for p in "${want[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || miss+=("$p"); done
  [ ${#miss[@]} = 0 ] && { echo "apt 패키지는 모두 있다"; exit 0; }
  echo "설치: ${miss[*]}"; sudo apt install -y "${miss[@]}"; exit $?
fi
[ "$what" = check ] && { check; exit $?; }
[ -n "${VIRTUAL_ENV:-}" ] && warn "venv($VIRTUAL_ENV)가 켜져 있다. 시스템 python3로 만들도록 deactivate 후 실행하길 권한다."
PY=$CN7_PYTHON
[ -x "$PY" ] || { echo "Python을 찾지 못했다: $PY (CN7_PYTHON=<경로> 지정)" >&2; exit 1; }
"$PY" -c 'import sys; assert sys.version_info >= (3, 10), sys.version' || { echo "Python 3.10 이상이 필요하다" >&2; exit 1; }
"$PY" -m venv --help >/dev/null 2>&1 || { echo "python3-venv가 없다: sudo apt install python3-venv" >&2; exit 1; }
[ -f /opt/ros/jazzy/setup.bash ] || warn "ROS 2 Jazzy가 없다(/opt/ros/jazzy). 모니터·collector의 ROS 기능은 못 쓴다."
# pip 설치에 인터넷이 필요하다(오프라인이면 미리 알린다)
"$PY" -c 'import urllib.request as u; u.urlopen("https://pypi.org", timeout=5)' >/dev/null 2>&1 || warn "pypi.org에 닿지 않는다. 오프라인이면 pip 설치가 실패한다."
if [ "$what" != judge ]; then
  ldconfig -p 2>/dev/null | grep -q libxcb-cursor || warn "libxcb-cursor0가 없다(sudo apt install libxcb-cursor0). 없으면 Qt 화면은 QT_QPA_PLATFORM=offscreen으로만 뜬다."
  "$PY" -m venv --system-site-packages "$APP_VENV"
  "$APP_VENV/bin/python" -m pip install -q --upgrade pip
  (cd "$REPO" && "$APP_VENV/bin/python" -m pip install -q -r venvs/requirements-app.txt)
  "$APP_VENV/bin/python" -c "import PySide6, psycopg, numpy, yaml, PIL, pxr, trimesh, pytest; print('OK venvs/app numpy', numpy.__version__)"
fi
if [ "$what" != app ]; then
  if nvidia-smi >/dev/null 2>&1; then
    cu=$(nvidia-smi 2>/dev/null | sed -n 's/.*CUDA Version: *\([0-9]*\.[0-9]*\).*/\1/p' | head -1)
    [ -n "$cu" ] && [ "$(printf '%s\n12.8\n' "$cu" | sort -V | head -1)" != 12.8 ] && warn "드라이버 CUDA $cu < 12.8: cu128 torch가 GPU를 못 쓸 수 있다(드라이버 갱신 필요)."
  else
    warn "NVIDIA GPU를 찾지 못했다. 판별은 CPU로 느리게 돈다(requirements의 cu128 torch는 그대로 설치된다)."
  fi
  bash "$REPO/services/vision/tire_judge/setup_judge.sh"
fi
check || true
echo "끝. 위치: $REPO/venvs/app, $REPO/venvs/judge. 설명은 docs/ENV_SETUP.md"
