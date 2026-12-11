#!/usr/bin/env bash
# 랩퍼 웹 서버(backend + 웹 화면) 실행기: ROS 2 환경(.envrc: 도메인 60, 디스커버리 서버, 두산 워크스페이스)을 불러 server.py 를 띄운다. pm2 가 이 파일을 실행한다.
# 화면은 backend 가 frontend/ 를 직접 서빙하므로 http://127.0.0.1:8000 하나로 된다 (따로 프런트엔드 서버 없음).
set -o pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
[ -f .envrc ] && { source ./.envrc >/dev/null 2>&1 || true; }
unset ROS_SUPER_CLIENT                      # 이 모드에서는 서비스를 호출해도 응답을 못 받는다 (조회용 CLI 전용)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-60}" PYTHONUNBUFFERED=1
exec python3 backend/app/server.py --host "${LABPER_HOST:-0.0.0.0}" "$@"   # 같은 네트워크의 다른 컴퓨터도 접속. 이 PC 만 쓰려면 LABPER_HOST=127.0.0.1
