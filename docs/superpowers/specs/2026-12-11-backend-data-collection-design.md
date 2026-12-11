# backend 데이터 수집 + HMI 실행 이력 (설계)

작성: 2026-12-11 / 상태: 승인 대기

## 목적(왜)
지금 backend 는 로봇 상태(관절값·단계·연결)를 `/ws` 로 화면에 흘려보내기만 하고 어디에도 남기지 않는다.
서버를 끄거나 화면을 닫으면 사라진다. 실행마다 무슨 일이 있었는지 남기고, **HMI 에서 지난 실행 이력을 볼 수 있게** 한다.
cn7-map 의 수집 구조(요약은 DB, 고주파 원본은 MinIO 파일)를 R_D2 규모로 줄여 가져온다.

## 목표
- 실행(시작 → 끝) 단위로 요약을 SQLite 에 기록: 시작/끝 시각, 설정(용액 양·섞는 방식), 결과(완료/에러/비상정지), 단계별 시작·끝·결과, 에러 메시지, 비상정지·연결 끊김 같은 이벤트.
- 관절값 원본(10Hz)을 실행 단위 파일로 묶어 MinIO 의 R_D2 전용 버킷에 올리고, 위치(키)·크기·sha256 을 SQLite 에 적는다.
- backend 에 조회 API 를 둔다. HMI 에 "실행 이력" 화면을 추가해 목록과 상세(단계표, 이벤트, 관절값 그래프)를 보여 준다.

## 목표가 아닌 것
- PostgreSQL, MCAP/rosbag2, ROS 토픽 직접 구독(backend 는 지금처럼 `DsrDriver` 가 받은 값만 쓴다).
- 웹 화면(frontend)에 이력 화면 추가. 이번엔 HMI 만.
- 로봇 제어 경로 변경. 수집은 제어를 절대 막거나 늦추지 않는다.

## 하지 말아야 할 것(실패 기준)
- 수집 실패(디스크, MinIO 꺼짐, DB 오류)로 로봇 동작이 멈추거나 지연되면 실패다.
- `dsr_controller2` 에 서비스를 더 부르지 않는다(규칙). 새 로봇 질의 없이 이미 있는 `joints()` 값과 상태 전이만 기록한다.
- 비밀번호·키를 코드/기록/커밋에 넣지 않는다.

## 접근(검토한 것)
1. cn7 그대로(PostgreSQL + MinIO): 검증됐지만 서버·설정이 R_D2 에 과함.
2. **SQLite + MinIO (선택)**: 추가 서버 없이 이력 조회, 원본은 MinIO. MinIO 가 꺼져 있어도 요약은 남는다.
3. MinIO 만: 목록 조회·검색이 안 돼서 제외.

## 설계
### backend (`backend/app/recorder.py` 신규, `server.py` 에서 호출)
- `Recorder` 는 `Labper` 의 상태 전이 지점(`_run` 시작/끝, 단계 시작/끝, `_set` 의 에러·estop·disconnected)에서 불리는 가벼운 메서드(`run_start`, `step_start`, `step_end`, `event`, `run_end`)를 가진다. 호출은 큐에 넣기만 하고, 쓰기는 별도 스레드가 한다(제어 스레드가 파일/DB 때문에 막히지 않게).
- 관절값 샘플러: 실행 중에만 10Hz 로 `driver.joints()` 를 메모리에 모은다(이미 `stream_joints` 가 10Hz 로 읽고 있어 같은 값을 재사용, 새 질의 없음). 실행이 끝나면 `.jsonl.gz` 로 쓴다.
- SQLite 표: `runs`(id, 시작, 끝, 결과, 설정 JSON, 메시지), `steps`(run_id, 번호, 라벨, 시작, 끝, 결과), `events`(run_id, 시각, 종류, 내용), `recordings`(run_id, 버킷, 키, 크기, sha256, 올림 여부).
- 업로드: 실행이 끝나면 별도 스레드가 파일을 `rd2-runs/<날짜>/<run_id>.jsonl.gz` 로 올린다(`mcli cp`, cn7 과 같은 방식). 실패하면 로컬 임시 폴더에 남기고 나중에 재시도, `recordings.uploaded=0`. MinIO 설정이 없으면 로컬 파일만 남기고 계속한다.
- 비정상 종료(서버가 죽음)로 끝이 안 적힌 실행은 다음 시작 때 결과 `interrupted` 로 닫는다.
### 조회 API (backend)
- `GET /api/runs?limit=50` 목록, `GET /api/runs/{id}` 요약+단계+이벤트, `GET /api/runs/{id}/joints` 관절값(로컬 파일, 없으면 MinIO 에서 받아 줌).
### HMI
- 메뉴에 "실행 이력" 추가. `urllib` 로 backend 를 주기가 아닌 **화면을 열 때·새로고침 누를 때만** 조회(별도 스레드, 응답 없으면 "backend 에 연결할 수 없음" 표시). backend 가 꺼져 있어도 나머지 HMI 는 지금처럼 동작한다.
- 목록(시작 시각, 결과, 걸린 시간) → 선택하면 단계표·이벤트·관절 6축 그래프(`TrendPlot` 재사용 검토).
### MinIO (R_D2 전용)
- 바이너리는 `~/.cn7/minio/current/` 의 silo·mcli 를 재사용하되, **cn7 의 서버·버킷·계정은 건드리지 않는다.** R_D2 전용 버킷 `rd2-runs`, 전용 업로드 계정을 만든다.
- 접속 정보는 R_D2 루트 `.env`(`.gitignore` 에 추가, 커밋 제외)에 둔다.
### 기록 규칙
- 새 코드와 설정 변경은 `labter/work.log`, 문제는 `lid_open_troubles.md` 에 적는다. 수집 데이터 자체는 `run_logs/` 와 별개다.

## 테스트
- Recorder 단위 테스트(`backend/tests/`): 가짜 시간/큐로 실행·단계·이벤트 기록, 끝 안 적힌 실행 닫기, 업로드 실패 후 재시도.
- 가짜 드라이버로 서버를 띄워 `/api/runs` 응답 확인. HMI 는 offscreen 캡처로 화면 확인. 실제 로봇 실행은 사용자 확인 후.

## 내 판단으로 정한 것(바꿔도 됨)
- SQLite 파일 위치 `backend/data/rd2.db`, 임시 파일 `backend/data/spool/`(둘 다 `.gitignore`).
- 원본 형식 `.jsonl.gz`(MCAP 대신), 샘플 10Hz.
- 버킷 이름 `rd2-runs`, 보관 기간은 처음엔 설정 안 함.
- HMI 는 이력 화면을 열 때만 조회.

## 사용자가 정해야 할 것
- MinIO 서버를 어떻게 띄울지: (가) cn7 의 `cn7-minio`(pm2, 9000)를 켜서 같이 쓰기 / (나) R_D2 전용으로 다른 포트(예: 9100)에 하나 더 띄우기. 추천은 (나) — cn7 쪽에 영향이 없다.
