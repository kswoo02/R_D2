#!/usr/bin/env bash
# 실행 구간 수집기 실행기: ROS 2 환경(.envrc 의 도메인 60, 디스커버리 서버)을 불러 collector_main.py 를 띄운다. pm2 가 이 파일을 실행한다.
set -o pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
[ -f .envrc ] && { source ./.envrc >/dev/null 2>&1 || true; }     # direnv 용 파일이지만 일반 bash 로도 읽힘. 두산 워크스페이스가 없어도 계속함
set -a; [ -f .env ] && . ./.env; set +a      # MinIO 접속 정보(RD2_S3_*). 없으면 업로드만 꺼짐
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-60}" PYTHONUNBUFFERED=1
cd backend/app
exec python3 collector_main.py "$@"
