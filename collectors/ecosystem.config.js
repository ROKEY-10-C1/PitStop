// pm2 설정: 셀 수집기 상시 실행 (관제 PC 10.10.0.4)
//   pm2 start collectors/ecosystem.config.js && pm2 save
module.exports = {
  apps: [{
    name: "cell-collector",
    script: "collectors/run_collector.sh",
    interpreter: "bash",
    cwd: require("path").resolve(__dirname, ".."),
    env: { ROS_DOMAIN_ID: "102" },      // 운영 셀(10.10.0.2) 도메인 — 셀이 바꾸면 여기만 고치고 pm2 delete/start
    autorestart: true,
    exp_backoff_restart_delay: 1000,   // DB가 오래 꺼져 있으면 다시 켜는 간격을 늘림(최대 15 s)
    max_restarts: 100000,              // 연속으로 꺼져도 멈추지 않게
    min_uptime: "10s",
    stop_exit_codes: [3],              // 관제 PC(10.10.0.4)가 아니라서 스스로 끝냄(collectors/guard.py): 다시 켜지 않음
    kill_timeout: 15000,               // SIGINT 뒤 진행 중 실행을 aborted로 쓰고 남은 녹화를 올릴 시간(collector.py Uploader.close 10 s)
    time: true,                        // 로그에 시각
  }, {
    // 카메라 노드(2026-12-02): 인식 PC(10.10.0.4)에 상시. 대기 중엔 계산하지 않는다(요청·영상이 올 때만)
    name: "cn7-vision",                // 손목 카메라 비전(체결 D455·장착 D405) /cn7_vision/request → result
    script: "cn7_common/vision_service/run_vision.sh",
    interpreter: "bash",
    cwd: require("path").resolve(__dirname, ".."),
    env: { ROS_DOMAIN_ID: "102" },
    autorestart: true,
    exp_backoff_restart_delay: 1000,
    min_uptime: "10s",
    kill_timeout: 5000,
    time: true,
  }, {
    name: "tire-judge",                // 배출구 타이어 판별(YOLO) /tire_inspection/image → verdict
    script: "tire_anomaly/inspection/run_judge.sh",
    interpreter: "bash",
    cwd: require("path").resolve(__dirname, ".."),
    env: { ROS_DOMAIN_ID: "102" },
    autorestart: true,
    exp_backoff_restart_delay: 1000,
    min_uptime: "10s",
    kill_timeout: 5000,
    time: true,
  }],
};
