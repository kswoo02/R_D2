#!/usr/bin/env bash
# R_D2 전용 MinIO 설정: 접속 정보(.env) 만들기 → 서버 켜기(pm2 rd2-minio) → 버킷·업로드 계정 만들기. 다시 실행해도 안전하다.
#   bash backend/minio/setup.sh
# 바이너리(silo 서버, mcli 클라이언트)는 cn7-map 이 받아 둔 ~/.cn7/minio/current/ 것을 그대로 쓴다. cn7 의 서버·버킷·계정은 건드리지 않는다.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "$0")/../.." && pwd)"
ENV_FILE="$ROOT_DIR/.env"
BIN="${RD2_BIN_DIR:-$HOME/.cn7/minio/current}"
PM2="$HOME/.cn7/node/bin/pm2"
DATA="${RD2_MINIO_DATA:-$HOME/.rd2/minio-data}"
MC_CONFIG="$HOME/.rd2/mcli-config"
[ -x "$BIN/silo" ] && [ -x "$BIN/mcli" ] || { echo "silo/mcli 가 $BIN 에 없음 (cn7-map 의 services/collectors/minio/setup.sh 로 받은 것)" >&2; exit 1; }

# 1) 접속 정보: .env 에 없는 것만 임의 비밀번호로 만든다 (.env 는 커밋하지 않음, 화면에 출력하지 않음)
touch "$ENV_FILE"; chmod 600 "$ENV_FILE"
add_env() { grep -q "^$1=" "$ENV_FILE" || echo "$1=$2" >> "$ENV_FILE"; }
rand() { head -c 24 /dev/urandom | base64 | tr -dc 'A-Za-z0-9' | head -c 24; }
add_env RD2_MINIO_ROOT_USER rd2admin
add_env RD2_MINIO_ROOT_PASSWORD "$(rand)"
add_env RD2_S3_ENDPOINT http://127.0.0.1:9100
add_env RD2_S3_BUCKET rd2-runs
add_env RD2_S3_ACCESS_KEY rd2_recorder
add_env RD2_S3_SECRET_KEY "$(rand)"
set -a; . "$ENV_FILE"; set +a
mkdir -p "$DATA" "$MC_CONFIG"

# 2) 서버
if "$PM2" describe rd2-minio >/dev/null 2>&1; then "$PM2" restart rd2-minio --update-env >/dev/null
else "$PM2" start "$ROOT_DIR/ecosystem.config.js" --only rd2-minio >/dev/null; fi
"$PM2" save >/dev/null
mc() { "$BIN/mcli" --config-dir "$MC_CONFIG" "$@"; }
ok=
for _ in $(seq 30); do
  mc alias set rd2local "http://127.0.0.1:9100" "$RD2_MINIO_ROOT_USER" "$RD2_MINIO_ROOT_PASSWORD" >/dev/null 2>&1 && { ok=1; break; }
  sleep 1
done
[ -n "$ok" ] || { echo "서버가 30 s 안에 안 뜸: pm2 logs rd2-minio --lines 50" >&2; exit 1; }

# 3) 버킷, 업로드 전용 계정(이 버킷만 읽고 쓴다. 루트 계정은 코드에 쓰지 않음)
mc mb --ignore-existing "rd2local/$RD2_S3_BUCKET" >/dev/null
mc admin policy create rd2local rd2-recorder /dev/stdin >/dev/null 2>&1 <<EOP || true
{"Version":"2012-10-17","Statement":[
 {"Effect":"Allow","Action":["s3:GetBucketLocation","s3:ListBucket"],"Resource":["arn:aws:s3:::$RD2_S3_BUCKET"]},
 {"Effect":"Allow","Action":["s3:GetObject","s3:PutObject","s3:AbortMultipartUpload"],"Resource":["arn:aws:s3:::$RD2_S3_BUCKET/*"]}]}
EOP
mc admin user add rd2local "$RD2_S3_ACCESS_KEY" "$RD2_S3_SECRET_KEY" >/dev/null 2>&1 || true
mc admin policy attach rd2local rd2-recorder --user "$RD2_S3_ACCESS_KEY" >/dev/null 2>&1 || true
echo "OK  S3 API $RD2_S3_ENDPOINT  콘솔 http://127.0.0.1:9101  버킷 $RD2_S3_BUCKET  데이터 $DATA"
