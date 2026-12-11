// pm2 설정: 실행 구간 수집기 상시 실행 (이 PC)
//   처음 한 번: pm2 start ecosystem.config.js && pm2 save       (pm2 는 ~/.cn7/node/bin 에 있음: export PATH=$HOME/.cn7/node/bin:$PATH)
//   확인: pm2 ls / pm2 logs rd2-collector            코드를 고친 뒤: pm2 restart rd2-collector
// 다른 PC 에서 labter 프로그램(lid_open 등)을 실행하면 /labter/run 신호로 시작·끝을 받아 그동안만 녹화한다.
module.exports = {
  apps: [{
    // R_D2 전용 MinIO(silo) 서버: S3 API 9100, 콘솔 9101. 설치·설정은 bash backend/minio/setup.sh (cn7-minio 와 별개)
    name: "rd2-minio",
    script: "backend/minio/run_minio.sh",
    interpreter: "bash",
    cwd: __dirname,
    autorestart: true,
    exp_backoff_restart_delay: 1000,
    max_restarts: 100000,
    min_uptime: "10s",
    kill_timeout: 10000,
    time: true,
  }, {
    // 랩퍼 웹 서버: backend(FastAPI)가 frontend/ 화면까지 서빙한다 → http://<이 PC IP>:8000 (0.0.0.0 으로 열림)
    // 시작할 때 로봇에 연결을 시도한다(툴/TCP 설정, 수동→자동 모드 전환). 로봇이 꺼져 있으면 '연결 실패'로 대기하고 화면의 '다시 연결'로 재시도한다
    name: "rd2-backend",
    script: "backend/run_backend.sh",
    interpreter: "bash",
    cwd: __dirname,
    autorestart: true,
    exp_backoff_restart_delay: 1000,
    max_restarts: 100000,
    min_uptime: "10s",
    kill_timeout: 5000,
    time: true,
  }, {
    name: "rd2-collector",
    script: "backend/run_collector.sh",
    interpreter: "bash",
    cwd: __dirname,
    autorestart: true,
    exp_backoff_restart_delay: 1000,
    max_restarts: 100000,
    min_uptime: "10s",
    kill_timeout: 5000,
    time: true,
  }],
};
