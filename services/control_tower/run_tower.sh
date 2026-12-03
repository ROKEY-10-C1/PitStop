#!/usr/bin/env bash
# 관제 화면 서버 실행기: ROS 2 Jazzy + 저장소 .env(CELL_DB_URL)를 불러 services.control_tower.app.server를 띄운다. pm2가 이 파일을 실행한다.
# 수신 전용이라 명령은 보내지 않는다. 다른 PC에서 보려면 CN7_TOWER_BIND=0.0.0.0 (기본 127.0.0.1), 포트는 CN7_TOWER_PORT(기본 8770).
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source /opt/ros/jazzy/setup.bash
[ -f ./.env ] && { set -a; . ./.env; set +a; }
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-103}" PYTHONUNBUFFERED=1
PY="${CN7_TOWER_PY:-$PWD/venvs/app/bin/python}"
[ -x "$PY" ] || PY=/usr/bin/python3
exec "$PY" -m services.control_tower.app.server --bind "${CN7_TOWER_BIND:-127.0.0.1}" --port "${CN7_TOWER_PORT:-8770}" "$@"
