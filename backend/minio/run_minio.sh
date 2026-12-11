#!/usr/bin/env bash
# pm2 가 띄우는 R_D2 전용 MinIO(silo) 서버. 접속 정보는 저장소 루트 .env (backend/minio/setup.sh 가 만듦)
# cn7-map 의 서버(9000)와 별개: S3 API 9100, 웹 콘솔 9101, 데이터 ~/.rd2/minio-data
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "$0")/../.." && pwd)"
set -a; . "$ROOT_DIR/.env"; set +a
export MINIO_ROOT_USER="$RD2_MINIO_ROOT_USER" MINIO_ROOT_PASSWORD="$RD2_MINIO_ROOT_PASSWORD"
exec "${RD2_SILO:-$HOME/.cn7/minio/current/silo}" server "${RD2_MINIO_DATA:-$HOME/.rd2/minio-data}" \
  --address ":9100" --console-address ":9101"
