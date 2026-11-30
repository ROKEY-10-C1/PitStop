// pm2 설정: 셀 수집기 상시 실행 (관제 PC 10.10.0.4)
//   pm2 start collectors/ecosystem.config.js && pm2 save
module.exports = {
  apps: [{
    name: "cell-collector",
    script: "collectors/run_collector.sh",
    interpreter: "bash",
    cwd: require("path").resolve(__dirname, ".."),
    env: { ROS_DOMAIN_ID: "177" },      // 운영 셀(10.10.0.2) 도메인 — 셀이 바꾸면 여기만 고치고 pm2 delete/start
    autorestart: true,
    exp_backoff_restart_delay: 1000,   // DB가 오래 꺼져 있으면 다시 켜는 간격을 늘림(최대 15 s)
    max_restarts: 100000,              // 연속으로 꺼져도 멈추지 않게
    min_uptime: "10s",
    kill_timeout: 5000,                // SIGINT 뒤 진행 중 실행을 aborted로 쓰고 끝낼 시간
    time: true,                        // 로그에 시각
  }],
};
