#!/usr/bin/env bash
# CN7 셀 PC 준비: git에 없는 자산·ROS 통신 설정·Python 환경을 만든다(처음 한 번, 다시 실행해도 안전 — 있는 것은 덮어쓰지 않는다).
# 순서와 PC 역할별 설명: docs/ENV_SETUP.md
#
#   bash setup.sh          # Isaac PC 처음 한 번 = driver → jazzy → apt → assets → ros → app → judge → ws → check
#   bash setup.sh check    # 설치 없이 빠진 것만 점검(Isaac·ROS·자산·통신 설정·venv)
#   bash setup.sh driver   # NVIDIA 드라이버가 없거나 오래됐으면 설치(sudo, 설치 뒤 재부팅)
#   bash setup.sh jazzy    # ROS 2 Jazzy가 없으면 설치(sudo, Ubuntu 24.04)
#   bash setup.sh apt      # 빠진 apt 패키지(venv·colcon·Qt·OpenCV·Nav2)만 sudo로 설치
#   bash setup.sh assets   # git에 없는 장착 로봇 RS080N USD 받기(NVIDIA 자산 조건이라 공개 저장소에 넣지 않는다)
#   bash setup.sh ros      # ROS 통신 설정 ~/.ros/fastdds_whitelist.xml 복사 + ~/.bashrc에 설정 추가(없을 때만, 백업 남김)
#   bash setup.sh ws       # ROS 2 워크스페이스(action 메시지) colcon 빌드
#   bash setup.sh app      # venvs/app: 모니터·collector·시험·맵 도구(가볍다)
#   bash setup.sh judge    # venvs/judge: 타이어 판별·비전 서비스(torch, CUDA 12.8 기준, 수 GB)
#
# 바꿀 수 있는 값(환경변수)
#   CN7_PEERS="192.168.0.5 192.168.0.6"   PC를 여러 대 쓸 때 통신을 허용할 IP(이 PC 포함). ros 단계가 통신 설정에 더한다
#   ISAAC_SIM=/opt/isaacsim          Isaac Sim 5.1 위치(기본 ~/isaacsim, isaac/run.sh·common/paths.py와 같다)
#   CN7_PYTHON=/usr/bin/python3.12   venv를 만들 시스템 Python(기본 /usr/bin/python3)
#   CN7_APP_VENV=/경로 CN7_JUDGE_VENV=/경로   venv 위치(기본 저장소 루트 venvs/app, venvs/judge)
# Isaac Sim 통합 셀(isaac/run.sh)은 Isaac 내장 Python을 쓰므로 여기서 venv를 만들지 않는다.
set -euo pipefail

# ---------------------------------------------------------------- 설정
REPO=$(cd "$(dirname "$0")" && pwd)
ISAAC=${ISAAC_SIM:-${ISAAC_SIM_ROOT:-$HOME/isaacsim}}
ISAAC_VERSION=5.1                     # 검증한 Isaac Sim 버전(로봇 자산 주소·확장 경로가 5.1 기준)
export CN7_PYTHON=${CN7_PYTHON:-/usr/bin/python3}
APP_VENV=${CN7_APP_VENV:-$REPO/venvs/app}
export CN7_JUDGE_VENV=${CN7_JUDGE_VENV:-$REPO/venvs/judge}   # services/vision/tire_judge/setup_judge.sh가 읽는다
JUDGE_MODEL=${CN7_JUDGE_MODEL:-$REPO/services/vision/tire_judge/models/yolo11s_all8/weights/best.pt}
ROBOT_USD=$REPO/isaac/data/mount/assets/rs080n/rs080n_onrobot_rg2.usd    # isaac/data/mount/tools/fetch_assets.sh가 받는다
RS080N_CONFIG=$ISAAC/exts/isaacsim.robot_motion.motion_generation/motion_policy_configs/Kawasaki/rs080n
DDS_SRC=$REPO/docs/env/fastdds_whitelist.xml                              # 팀 PC 유선 IP만 쓰는 Fast DDS 설정(예시)
DDS_DST=$HOME/.ros/fastdds_whitelist.xml
BASHRC=$HOME/.bashrc
DOMAIN=103                            # 셀·시퀀서·판별·비전이 함께 쓰는 ROS 도메인
DRIVER_MIN=580.65.06                  # Isaac Sim 5.1 요구 사양 문서의 Linux 드라이버
DRIVER_PKG=580-open                   # 새로 설치할 드라이버(Ubuntu 저장소, 검증 PC는 580.178.04)
REBOOT=                               # 드라이버를 설치했으면 끝에 재부팅을 안내한다
APT_WANT=(python3-venv python3-colcon-common-extensions libxcb-cursor0 python3-opencv python3-numpy python3-scipy python3-yaml python3-pil curl
          ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-tf2-ros ros-jazzy-rosbag2-py)   # python3-opencv: 녹화 → mp4(isaac/tools/replay_movie.sh)

warn() { echo "경고: $*" >&2; }
die() { echo "$*" >&2; exit 1; }
step() { echo; echo "== $* =="; }

# ---------------------------------------------------------------- NVIDIA 드라이버
driver_version() {  # 동작하는 드라이버 버전, 없으면 빈 값(nvidia-smi는 실패 문구를 stdout에 낸다)
  local o; o=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>/dev/null) || return 0
  echo "${o%%$'\n'*}"
}
version_ge() { [ "$(printf '%s\n%s\n' "$2" "$1" | sort -V | head -1)" = "$2" ]; }   # $1 >= $2

do_driver() {  # 쓸 수 있는 드라이버가 있으면 건드리지 않는다
  step "NVIDIA 드라이버"
  local v
  v=$(driver_version)
  if [ -n "$v" ] && version_ge "$v" "$DRIVER_MIN"; then echo "설치됨: $v"; return; fi
  if ! lspci 2>/dev/null | grep -iE 'vga|3d|display' | grep -qi nvidia; then
    warn "NVIDIA GPU가 없다. 드라이버를 건너뛴다(Isaac Sim은 이 PC에서 못 돈다)"; return; fi
  if [ -z "$v" ] && dpkg -l 'nvidia-driver-*' 2>/dev/null | grep -q '^ii'; then
    warn "드라이버 패키지는 있는데 nvidia-smi가 안 된다. 재부팅한다. 재부팅 뒤에도 같으면 Secure Boot 키 등록과 dmesg를 확인한다"
    REBOOT=1; return; fi
  command -v ubuntu-drivers >/dev/null || { sudo apt update; sudo apt install -y ubuntu-drivers-common; }
  echo "설치: nvidia $DRIVER_PKG (현재: ${v:-없음}, 필요: $DRIVER_MIN 이상)"
  sudo apt update
  sudo ubuntu-drivers install "nvidia:$DRIVER_PKG"
  REBOOT=1
}

# ---------------------------------------------------------------- ROS 2 Jazzy
do_jazzy() {  # 있으면 건너뛴다. ROS 저장소 등록은 ros2-apt-source 패키지로 한다
  step "ROS 2 Jazzy"
  [ -f /opt/ros/jazzy/setup.bash ] && { echo "설치됨"; return; }
  ( . /etc/os-release; [ "${VERSION_CODENAME:-}" = noble ] ) || die "ROS 2 Jazzy 자동 설치는 Ubuntu 24.04만 한다"
  sudo apt update
  sudo apt install -y software-properties-common curl
  sudo add-apt-repository -y universe
  if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
    local ver tmp
    ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')
    [ -n "$ver" ] || die "ros-apt-source 버전을 읽지 못했다(인터넷 확인)"
    tmp=$(mktemp -d)
    curl -fsSL -o "$tmp/ros2-apt-source.deb" \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$ver/ros2-apt-source_$ver.noble_all.deb"
    sudo dpkg -i "$tmp/ros2-apt-source.deb"
    rm -rf "$tmp"
  fi
  sudo apt update
  sudo apt install -y ros-jazzy-desktop
}

# ---------------------------------------------------------------- apt
do_apt() {  # 빠진 패키지만 설치한다(ROS 2 Jazzy 본체는 do_jazzy)
  step "apt 패키지"
  [ -f /opt/ros/jazzy/setup.bash ] || die "ROS 2 Jazzy가 없다: bash setup.sh jazzy"
  local miss=() p
  for p in "${APT_WANT[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || miss+=("$p"); done
  [ ${#miss[@]} = 0 ] && { echo "apt 패키지는 모두 있다"; return; }
  echo "설치: ${miss[*]}"; sudo apt update; sudo apt install -y "${miss[@]}"
}

# ---------------------------------------------------------------- 자산
do_assets() {  # 있으면 다시 받지 않는다(인터넷 필요)
  step "자산(git에 없는 파일)"
  if [ -f "$ROBOT_USD" ]; then echo "장착 로봇 RS080N USD 있음"
  else bash "$REPO/isaac/data/mount/tools/fetch_assets.sh"; fi
}

# ---------------------------------------------------------------- ROS 통신
add_peers() {  # CN7_PEERS의 IP 중 통신 설정에 없는 것을 더한다(바꾸기 전 백업)
  local ip saved=
  for ip in ${CN7_PEERS:-}; do
    [[ $ip =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]] || die "CN7_PEERS의 IP 형식이 아니다: $ip"
    grep -qF ">$ip<" "$DDS_DST" && continue
    [ -n "$saved" ] || { cp "$DDS_DST" "$DDS_DST.bak"; saved=1; }
    sed -i "s|^\( *\)</interfaceWhiteList>|\1  <address>$ip</address>\n&|" "$DDS_DST"
    grep -qF ">$ip<" "$DDS_DST" && echo "통신 허용 IP 추가: $ip" || warn "$ip를 넣지 못했다. $DDS_DST를 직접 고친다"
  done
}

peer_note() {  # 이 PC의 IP가 허용 목록에 하나도 없으면 PC 간 통신이 안 된다
  local ip
  for ip in $(hostname -I 2>/dev/null); do grep -qF ">$ip<" "$DDS_DST" && return 0; done
  return 1
}

setup_bashrc() {  # 이미 있는 줄은 고치지 않는다
  touch "$BASHRC"
  if ! grep -q "^[^#]*FASTRTPS_DEFAULT_PROFILES_FILE" "$BASHRC"; then
    cp "$BASHRC" "$BASHRC.cn7.bak"
    { echo; echo "# >>> cn7 >>>"; cat "$REPO/docs/env/bashrc_cn7.sh"; echo "# <<< cn7 <<<"; } >> "$BASHRC"
    echo "$BASHRC에 설정 추가(원본: $BASHRC.cn7.bak). ROS_DOMAIN_ID=$DOMAIN"
  elif ! grep -q "^[^#]*CN7_ROS_DOMAIN=" "$BASHRC"; then
    cp "$BASHRC" "$BASHRC.cn7.bak"
    printf '\nexport CN7_ROS_DOMAIN=%s   # cn7 셀 도메인(setup.sh가 추가)\n' "$DOMAIN" >> "$BASHRC"
    echo "$BASHRC에 CN7_ROS_DOMAIN=$DOMAIN 추가(기존 ROS 설정은 그대로, 원본: $BASHRC.cn7.bak)"
  else echo "$BASHRC 설정 있음"; fi
}

do_ros() {  # 통신 설정 파일은 이미 있으면 덮어쓰지 않는다(PC마다 IP를 고쳤을 수 있다)
  step "ROS 통신 설정"
  mkdir -p "$HOME/.ros"
  if [ ! -f "$DDS_DST" ]; then cp "$DDS_SRC" "$DDS_DST"; echo "복사: $DDS_DST"
  else echo "$DDS_DST 있음(그대로 둔다)"; fi
  add_peers
  peer_note || warn "이 PC의 IP가 통신 설정에 없다: 한 대로 실행하면 그대로 두고, 여러 대면 모든 PC에서 CN7_PEERS=\"IP들\" bash setup.sh ros"
  setup_bashrc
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

do_judge() {  # torch cu128 + YOLO (venvs/requirements-judge.txt)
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

# ---------------------------------------------------------------- ROS 워크스페이스
do_ws() {  # run_cycle.sh 첫 실행과 같은 빌드. 빌드 오류를 설치 때 알 수 있게 미리 한다
  step "ROS 2 워크스페이스 빌드 (services/amr/ws)"
  [ -f /opt/ros/jazzy/setup.bash ] || die "ROS 2 Jazzy가 없다"
  ( unset LD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH VIRTUAL_ENV; export PATH=/usr/bin:/bin
    set +u; source /opt/ros/jazzy/setup.bash
    cd "$REPO/services/amr/ws" && colcon build --base-paths src )
}

# ---------------------------------------------------------------- 점검
check() {  # 설치하지 않고 상태만 본다. [없음]이 있으면 1을 돌려준다
  local bad=0 v
  ok() { echo "  [ok]   $1"; }; no() { echo "  [없음] $1  ->  $2"; bad=1; }; note() { echo "  [참고] $1"; }
  echo; echo "== 점검 ($(hostname)) =="
  echo " Isaac Sim (Isaac PC만)"
  [ -x "$ISAAC/python.sh" ] && ok "Isaac Sim $ISAAC" || no "Isaac Sim ($ISAAC)" "설치 후 ISAAC_SIM=<경로> 지정"
  if [ -f "$ISAAC/VERSION" ]; then v=$(cut -d- -f1 "$ISAAC/VERSION")
    case "$v" in "$ISAAC_VERSION".*) ok "버전 $v" ;; *) no "버전 $v" "검증한 버전은 $ISAAC_VERSION.x" ;; esac; fi
  [ -d "$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib" ] && ok "내장 ROS2 브리지(jazzy)" || no "내장 ROS2 브리지 lib" "Isaac Sim $ISAAC_VERSION 설치 확인"
  [ -d "$RS080N_CONFIG" ] && ok "RS080N URDF·Lula 설정(Isaac 안)" || no "RS080N URDF·Lula 설정" "Isaac Sim $ISAAC_VERSION 설치 확인"
  v=$(driver_version)
  if [ -n "$v" ] && version_ge "$v" "$DRIVER_MIN"; then ok "NVIDIA 드라이버 $v"
  else no "NVIDIA 드라이버 ${v:-없음} (필요 $DRIVER_MIN 이상)" "bash setup.sh driver 후 재부팅"; fi
  echo " 자산 (git에 없음)"
  [ -f "$ROBOT_USD" ] && ok "장착 로봇 RS080N USD" || no "장착 로봇 RS080N USD" "bash setup.sh assets"
  [ -f "$JUDGE_MODEL" ] && ok "판별 YOLO 모델 yolo11s_all8" || no "판별 YOLO 모델 yolo11s_all8" "git pull (모델은 저장소에 있다)"
  echo " ROS 2"
  [ -f /opt/ros/jazzy/setup.bash ] && ok "시스템 ROS 2 Jazzy" || no "ROS 2 Jazzy" "bash setup.sh jazzy"
  for v in navigation2 nav2-bringup tf2-ros rosbag2-py; do dpkg -s "ros-jazzy-$v" >/dev/null 2>&1 && ok "ros-jazzy-$v" || no "ros-jazzy-$v" "bash setup.sh apt"; done
  command -v colcon >/dev/null && ok colcon || no colcon "bash setup.sh apt"
  [ -f "$DDS_DST" ] && ok "통신 설정 $DDS_DST" || no "통신 설정(Fast DDS)" "bash setup.sh ros"
  v=${CN7_ROS_DOMAIN:-${ROS_DOMAIN_ID:-}}
  if [ "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" = "$DDS_DST" ] && [ -n "$v" ]; then
    if [ -n "${CN7_ROS_DOMAIN:-}" ] || [ "$v" = "$DOMAIN" ]; then ok "셸 설정(셀 도메인 $v)"
    else no "셀 도메인이 $v (기본 $DOMAIN)" "bash setup.sh ros 후 새 터미널"; fi
  elif grep -q "^[^#]*FASTRTPS_DEFAULT_PROFILES_FILE" "$BASHRC" 2>/dev/null; then note "셸 설정이 이 터미널에 아직 없다: 새 터미널을 연다"
  else no "셸 설정(~/.bashrc)" "bash setup.sh ros"; fi
  [ ! -f "$DDS_DST" ] || peer_note || note "이 PC IP가 통신 설정에 없다(한 대 실행만 가능). 여러 대면 CN7_PEERS=\"IP들\" bash setup.sh ros"
  [ -f "$REPO/services/amr/ws/install/setup.bash" ] && ok "services/amr/ws 빌드됨" || note "services/amr/ws 미빌드: services/amr/run_cycle.sh 첫 실행이 colcon build한다"
  echo " Python 환경"
  "$APP_VENV/bin/python" -c 'import numpy, yaml, PIL, psycopg, pxr; assert numpy.__version__ < "2"' >/dev/null 2>&1 \
    && ok "app $APP_VENV" || no "app venv(없거나 패키지 누락·numpy 2)" "bash setup.sh app"
  "$CN7_JUDGE_VENV/bin/python" -c 'import numpy, cv2, scipy, torch, ultralytics; assert numpy.__version__ < "2"' >/dev/null 2>&1 \
    && ok "judge $CN7_JUDGE_VENV" || no "judge venv(없거나 패키지 누락·numpy 2)" "bash setup.sh judge"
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
  all)    do_driver; do_jazzy; do_apt; do_assets; do_ros; do_app; do_judge; do_ws; check || true
          if [ -n "$REBOOT" ]; then echo "끝. 드라이버 적용을 위해 재부팅한 뒤 bash setup.sh check를 실행한다"
          else echo "끝. 새 터미널을 열고 README의 실행 순서를 따른다. 설명은 docs/ENV_SETUP.md"; fi ;;
  check)  check ;;
  driver) do_driver; [ -z "$REBOOT" ] || echo "재부팅한 뒤 bash setup.sh check" ;;
  jazzy)  do_jazzy ;;
  apt)    do_apt ;;
  assets) do_assets ;;
  ros)    do_ros ;;
  ws)     do_ws ;;
  app)    do_app; check || true ;;
  judge)  do_judge; check || true ;;
  -h|--help|help) sed -n 2,21p "$0" ;;
  *)      echo "사용법: $0 [all|check|driver|jazzy|apt|assets|ros|app|judge|ws]" >&2; exit 2 ;;
esac
