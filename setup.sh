#!/usr/bin/env bash
# CN7 셀 PC 준비: git에 없는 자산·ROS 통신 설정·Python 환경을 만든다(처음 한 번, 다시 실행해도 안전 — 있는 것은 덮어쓰지 않는다).
# 순서와 PC 역할별 설명: docs/ENV_SETUP.md
#
#   bash setup.sh          # Isaac PC 처음 한 번 = assets → ros → app → judge → check
#   bash setup.sh check    # 설치 없이 빠진 것만 점검(Isaac·ROS·자산·통신 설정·venv)
#   bash setup.sh apt      # 빠진 apt 패키지(venv·colcon·Qt·OpenCV·Nav2)를 sudo로 설치(ROS 2 Jazzy 본체는 docs.ros.org 절차로 먼저)
#   bash setup.sh assets   # git에 없는 장착 로봇 RS080N USD 받기(NVIDIA 자산 조건이라 공개 저장소에 넣지 않는다)
#   bash setup.sh ros      # ROS 통신 설정 ~/.ros/fastdds_whitelist.xml 복사 + ~/.bashrc 설정 점검
#   bash setup.sh app      # venvs/app: 모니터·collector·시험·맵 도구(가볍다)
#   bash setup.sh judge    # venvs/judge: 타이어 판별·비전 서비스(torch, CUDA 12.8 기준, 수 GB)
#
# 바꿀 수 있는 값(환경변수)
#   ISAAC_SIM=/opt/isaacsim          Isaac Sim 5.1 위치(기본 ~/isaacsim, isaac/run.sh·common/paths.py와 같다)
#   CN7_PYTHON=/usr/bin/python3.12   venv를 만들 시스템 Python(기본 /usr/bin/python3)
#   CN7_APP_VENV=/경로 CN7_JUDGE_VENV=/경로   venv 위치(기본 저장소 루트 venvs/app, venvs/judge)
#   CN7_JUDGE_MODEL_SRC=<model.pt>   판별 patchcore 모델 복사(모델은 git에 없다, judge 단계)
# Isaac Sim 통합 셀(isaac/run.sh)은 Isaac 내장 Python을 쓰므로 여기서 venv를 만들지 않는다.
set -euo pipefail

# ---------------------------------------------------------------- 설정
REPO=$(cd "$(dirname "$0")" && pwd)
ISAAC=${ISAAC_SIM:-${ISAAC_SIM_ROOT:-$HOME/isaacsim}}
ISAAC_VERSION=5.1                     # 검증한 Isaac Sim 버전(로봇 자산 주소·확장 경로가 5.1 기준)
export CN7_PYTHON=${CN7_PYTHON:-/usr/bin/python3}
APP_VENV=${CN7_APP_VENV:-$REPO/venvs/app}
export CN7_JUDGE_VENV=${CN7_JUDGE_VENV:-$REPO/venvs/judge}   # services/vision/tire_judge/setup_judge.sh가 읽는다
JUDGE_MODEL=${CN7_JUDGE_MODEL:-$REPO/services/vision/tire_judge/models/patchcore/model.pt}
ROBOT_USD=$REPO/isaac/data/mount/assets/rs080n/rs080n_onrobot_rg2.usd    # isaac/data/mount/tools/fetch_assets.sh가 받는다
RS080N_CONFIG=$ISAAC/exts/isaacsim.robot_motion.motion_generation/motion_policy_configs/Kawasaki/rs080n
DDS_SRC=$REPO/docs/env/fastdds_whitelist.xml                              # 팀 PC 유선 IP만 쓰는 Fast DDS 설정(예시)
DDS_DST=$HOME/.ros/fastdds_whitelist.xml
APT_WANT=(python3-venv python3-colcon-common-extensions libxcb-cursor0 python3-opencv ros-jazzy-navigation2 ros-jazzy-nav2-bringup)   # python3-opencv: 녹화 → mp4(isaac/tools/replay_movie.sh)

warn() { echo "경고: $*" >&2; }
die() { echo "$*" >&2; exit 1; }
step() { echo; echo "== $* =="; }

# ---------------------------------------------------------------- apt
do_apt() {  # 빠진 패키지만 설치한다. ROS 2 Jazzy 본체는 저장소 등록이 필요해 docs.ros.org 안내대로 먼저 설치한다.
  step "apt 패키지"
  [ -f /opt/ros/jazzy/setup.bash ] || die "ROS 2 Jazzy가 없다. docs.ros.org Jazzy 설치 후 다시 실행"
  local miss=() p
  for p in "${APT_WANT[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || miss+=("$p"); done
  [ ${#miss[@]} = 0 ] && { echo "apt 패키지는 모두 있다"; return; }
  echo "설치: ${miss[*]}"; sudo apt install -y "${miss[@]}"
}

# ---------------------------------------------------------------- 자산
do_assets() {  # 있으면 다시 받지 않는다(인터넷 필요)
  step "자산(git에 없는 파일)"
  if [ -f "$ROBOT_USD" ]; then echo "장착 로봇 RS080N USD 있음"
  else bash "$REPO/isaac/data/mount/tools/fetch_assets.sh"; fi
}

# ---------------------------------------------------------------- ROS 통신
do_ros() {  # 이미 있으면 덮어쓰지 않는다(PC마다 IP를 고쳤을 수 있다)
  step "ROS 통신 설정"
  mkdir -p "$HOME/.ros"
  if [ ! -f "$DDS_DST" ]; then cp "$DDS_SRC" "$DDS_DST"; echo "복사: $DDS_DST"
  elif diff -q <(sed '/<!--/,/-->/d' "$DDS_SRC") <(sed '/<!--/,/-->/d' "$DDS_DST") >/dev/null 2>&1; then echo "$DDS_DST 있음(저장소 예시와 같다)"
  else warn "$DDS_DST가 저장소 예시(docs/env/fastdds_whitelist.xml)와 다르다(그대로 둔다)"; fi
  grep -q "FASTRTPS_DEFAULT_PROFILES_FILE" "$HOME/.bashrc" 2>/dev/null \
    || warn "~/.bashrc에 ROS 설정이 없다: cat docs/env/bashrc_cn7.sh >> ~/.bashrc 후 ROS_DOMAIN_ID를 PC 번호로 바꾸고 새 터미널을 연다"
}

# ---------------------------------------------------------------- Python 환경
python_ok() {  # venv를 만들기 전 공통 점검
  [ -n "${VIRTUAL_ENV:-}" ] && warn "venv($VIRTUAL_ENV)가 켜져 있다. 시스템 python3로 만들도록 deactivate 후 실행하길 권한다."
  [ -x "$CN7_PYTHON" ] || die "Python을 찾지 못했다: $CN7_PYTHON (CN7_PYTHON=<경로> 지정)"
  "$CN7_PYTHON" -c 'import sys; assert sys.version_info >= (3, 10), sys.version' || die "Python 3.10 이상이 필요하다"
  "$CN7_PYTHON" -m venv --help >/dev/null 2>&1 || die "python3-venv가 없다: sudo apt install python3-venv"
  [ -f /opt/ros/jazzy/setup.bash ] || warn "ROS 2 Jazzy가 없다(/opt/ros/jazzy). 모니터·collector·판별의 ROS 기능은 못 쓴다."
  "$CN7_PYTHON" -c 'import urllib.request as u; u.urlopen("https://pypi.org", timeout=5)' >/dev/null 2>&1 \
    || warn "pypi.org에 닿지 않는다. 오프라인이면 pip 설치가 실패한다."
}

do_app() {  # --system-site-packages: 시스템 ROS 2 Jazzy의 rclpy를 쓴다(그래서 numpy 1.x)
  step "Python 환경 app ($APP_VENV)"
  python_ok
  ldconfig -p 2>/dev/null | grep -q libxcb-cursor || warn "libxcb-cursor0가 없다(sudo apt install libxcb-cursor0). 없으면 Qt 화면은 QT_QPA_PLATFORM=offscreen으로만 뜬다."
  "$CN7_PYTHON" -m venv --system-site-packages "$APP_VENV"
  "$APP_VENV/bin/python" -m pip install -q --upgrade pip
  (cd "$REPO" && "$APP_VENV/bin/python" -m pip install -q -r venvs/requirements-app.txt)
  "$APP_VENV/bin/python" -c "import PySide6, psycopg, numpy, yaml, PIL, pxr, trimesh, pytest; print('OK venvs/app numpy', numpy.__version__)"
}

do_judge() {  # torch cu128 + anomalib + YOLO (venvs/requirements-judge.txt)
  step "Python 환경 judge ($CN7_JUDGE_VENV)"
  python_ok
  if nvidia-smi >/dev/null 2>&1; then
    local cu; cu=$(nvidia-smi 2>/dev/null | sed -n 's/.*CUDA Version: *\([0-9]*\.[0-9]*\).*/\1/p' | head -1)
    [ -n "$cu" ] && [ "$(printf '%s\n12.8\n' "$cu" | sort -V | head -1)" != 12.8 ] && warn "드라이버 CUDA $cu < 12.8: cu128 torch가 GPU를 못 쓸 수 있다(드라이버 갱신 필요)."
  else
    warn "NVIDIA GPU를 찾지 못했다. 판별은 CPU로 느리게 돈다(requirements의 cu128 torch는 그대로 설치된다)."
  fi
  bash "$REPO/services/vision/tire_judge/setup_judge.sh"
}

# ---------------------------------------------------------------- 점검
check() {  # 설치하지 않고 상태만 본다. [없음]이 있으면 1을 돌려준다
  local bad=0 v ip
  ok() { echo "  [ok]   $1"; }; no() { echo "  [없음] $1  ->  $2"; bad=1; }; note() { echo "  [참고] $1"; }
  echo; echo "== 점검 ($(hostname)) =="
  echo " Isaac Sim (Isaac PC만)"
  [ -x "$ISAAC/python.sh" ] && ok "Isaac Sim $ISAAC" || no "Isaac Sim ($ISAAC)" "설치 후 ISAAC_SIM=<경로> 지정"
  if [ -f "$ISAAC/VERSION" ]; then v=$(cut -d- -f1 "$ISAAC/VERSION")
    case "$v" in "$ISAAC_VERSION".*) ok "버전 $v" ;; *) no "버전 $v" "검증한 버전은 $ISAAC_VERSION.x" ;; esac; fi
  [ -d "$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib" ] && ok "내장 ROS2 브리지(jazzy)" || no "내장 ROS2 브리지 lib" "Isaac Sim $ISAAC_VERSION 설치 확인"
  [ -d "$RS080N_CONFIG" ] && ok "RS080N URDF·Lula 설정(Isaac 안)" || no "RS080N URDF·Lula 설정" "Isaac Sim $ISAAC_VERSION 설치 확인"
  nvidia-smi >/dev/null 2>&1 && ok "NVIDIA GPU" || no "NVIDIA GPU" "Isaac Sim·판별에 필요(드라이버 설치)"
  echo " 자산 (git에 없음)"
  [ -f "$ROBOT_USD" ] && ok "장착 로봇 RS080N USD" || no "장착 로봇 RS080N USD" "bash setup.sh assets"
  [ -f "$JUDGE_MODEL" ] && ok "판별 patchcore model.pt" || note "판별 patchcore 모델 없음: patchcore를 쓸 PC만 CN7_JUDGE_MODEL_SRC=<경로> bash setup.sh judge (기본 YOLO 모델은 git에 있다)"
  echo " ROS 2"
  [ -f /opt/ros/jazzy/setup.bash ] && ok "시스템 ROS 2 Jazzy" || no "ROS 2 Jazzy" "docs.ros.org Jazzy 설치"
  for v in navigation2 nav2-bringup; do dpkg -s "ros-jazzy-$v" >/dev/null 2>&1 && ok "ros-jazzy-$v" || no "ros-jazzy-$v" "bash setup.sh apt"; done
  command -v colcon >/dev/null && ok colcon || no colcon "bash setup.sh apt"
  [ -f "$DDS_DST" ] && ok "통신 설정 $DDS_DST" || no "통신 설정(Fast DDS)" "bash setup.sh ros"
  [ "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" = "$DDS_DST" ] && [ -n "${ROS_DOMAIN_ID:-}" ] && ok "~/.bashrc 변수(도메인 $ROS_DOMAIN_ID)" \
    || no "~/.bashrc 변수(ROS_DOMAIN_ID·FASTRTPS_DEFAULT_PROFILES_FILE)" "cat docs/env/bashrc_cn7.sh >> ~/.bashrc"
  if [ -f "$DDS_DST" ]; then for ip in $(hostname -I 2>/dev/null); do
    case "$ip" in 10.10.0.*) grep -q ">$ip<" "$DDS_DST" || no "이 PC IP $ip가 통신 설정에 없음" "$DDS_DST와 다른 PC들에 추가" ;; esac; done; fi
  [ -f "$REPO/services/amr/ws/install/setup.bash" ] && ok "services/amr/ws 빌드됨" || note "services/amr/ws 미빌드: services/amr/run_cycle.sh 첫 실행이 colcon build한다"
  echo " Python 환경"
  [ -x "$APP_VENV/bin/python" ] && ok "app $APP_VENV" || no "app venv" "bash setup.sh app"
  [ -x "$CN7_JUDGE_VENV/bin/python" ] && ok "judge $CN7_JUDGE_VENV" || no "judge venv" "bash setup.sh judge"
  echo " 관제 PC만"
  { command -v pm2 >/dev/null || [ -x "$HOME/.cn7/node/bin/pm2" ]; } && ok "pm2" || note "pm2 없음: collector·관제·MinIO 상시 실행 PC만 필요(services/collectors/minio/setup.sh가 ~/.cn7/node에 설치)"
  [ -f "$REPO/.env" ] && ok ".env(CELL_DB_URL)" || note ".env 없음: collector·관제 PC만 필요(CELL_DB_URL 한 줄)"
  echo
  [ $bad = 0 ] && echo "모두 준비됨" || echo "위 [없음]을 채우면 된다. Isaac이 없는 PC(관제 PC 등)는 Isaac 항목을 무시한다."
  return $bad
}

# ---------------------------------------------------------------- 실행
what=${1:-all}
case "$what" in
  all)    do_assets; do_ros; do_app; do_judge; check || true
          echo "끝. 위치: $APP_VENV, $CN7_JUDGE_VENV. 설명은 docs/ENV_SETUP.md" ;;
  check)  check ;;
  apt)    do_apt ;;
  assets) do_assets ;;
  ros)    do_ros ;;
  app)    do_app; check || true ;;
  judge)  do_judge; check || true ;;
  -h|--help|help) sed -n 2,18p "$0" ;;
  *)      echo "사용법: $0 [all|check|apt|assets|ros|app|judge]" >&2; exit 2 ;;
esac
