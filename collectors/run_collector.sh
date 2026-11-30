#!/usr/bin/env bash
# 셀 수집기 실행기: ROS 2 Jazzy 환경 + 저장소 .env(CELL_DB_URL)를 불러 collectors.collector를 띄운다. pm2가 이 파일을 실행한다.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
set -a; . ./.env; set +a
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-177}" PYTHONUNBUFFERED=1
# collector 전용 venv(psycopg 설치, ROS 패키지는 시스템 것): python3 -m venv --system-site-packages ~/.cn7/collector-venv
PY="${CN7_COLLECTOR_PY:-$HOME/.cn7/collector-venv/bin/python}"
[ -x "$PY" ] || PY=/usr/bin/python3
exec "$PY" -m collectors.collector "$@"
