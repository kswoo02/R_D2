// pm2 설정: 실행 구간 수집기 상시 실행 (이 PC)
//   처음 한 번: pm2 start ecosystem.config.js && pm2 save       (pm2 는 ~/.cn7/node/bin 에 있음: export PATH=$HOME/.cn7/node/bin:$PATH)
//   확인: pm2 ls / pm2 logs rd2-collector            코드를 고친 뒤: pm2 restart rd2-collector
// 다른 PC 에서 labter 프로그램(lid_open 등)을 실행하면 /labter/run 신호로 시작·끝을 받아 그동안만 녹화한다.
module.exports = {
  apps: [{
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
