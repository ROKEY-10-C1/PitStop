// pm2 설정: 셀 수집기 상시 실행 (관제 PC 10.10.0.4)
//   처음 한 번: pm2 start services/collectors/ecosystem.config.js && pm2 save
//   재부팅 후 자동 시작(한 번만, 출력된 sudo 명령을 실행): pm2 startup systemd -u $USER --hp $HOME  →  pm2 save
//   확인: systemctl is-enabled pm2-$USER   (enabled여야 재부팅 뒤에도 3개 노드가 올라온다)
// 시작 순서: pm2에는 의존 선언이 없다. collector는 DB 연결이 끊기면 스스로 끝나고(collector.py) 아래 백오프로 다시 켜지므로
//   DB(systemd postgresql)가 늦게 떠도 따로 기다릴 필요가 없다. cn7-vision·tire-judge는 DB를 쓰지 않는다.
const ROS_DOMAIN = process.env.CN7_ROS_DOMAIN || "103";   // 운영 셀 도메인. 바꿀 때는 services/set_domain.sh <번호>
const ROS_ENV = { ROS_DOMAIN_ID: ROS_DOMAIN };
module.exports = {
  apps: [{
    name: "cell-collector",
    script: "services/collectors/run_collector.sh",
    interpreter: "bash",
    cwd: require("path").resolve(__dirname, "../.."),
    env: ROS_ENV,
    autorestart: true,
    exp_backoff_restart_delay: 1000,   // DB가 오래 꺼져 있으면 다시 켜는 간격을 늘림(최대 15 s)
    max_restarts: 100000,              // 연속으로 꺼져도 멈추지 않게
    min_uptime: "10s",
    stop_exit_codes: [3],              // 관제 PC(10.10.0.4)가 아니라서 스스로 끝냄(services/collectors/guard.py): 다시 켜지 않음
    kill_timeout: 15000,               // SIGINT 뒤 진행 중 실행을 aborted로 쓰고 남은 녹화를 올릴 시간(collector.py Uploader.close 10 s)
    time: true,                        // 로그에 시각
  }, {
    // 카메라 노드(2026-12-02): 인식 PC(10.10.0.4)에 상시. 대기 중엔 계산하지 않는다(요청·영상이 올 때만)
    name: "cn7-vision",                // 손목 카메라 비전(체결 D455·장착 D405) /cn7_vision/request → result
    script: "services/vision/vision_service/run_vision.sh",
    interpreter: "bash",
    cwd: require("path").resolve(__dirname, "../.."),
    env: ROS_ENV,
    autorestart: true,
    exp_backoff_restart_delay: 1000,
    min_uptime: "10s",
    kill_timeout: 5000,
    time: true,
  }, {
    name: "tire-judge",                // 배출구 타이어 판별(YOLO) /tire_inspection/image → verdict
    script: "services/vision/tire_judge/run_judge.sh",
    interpreter: "bash",
    cwd: require("path").resolve(__dirname, "../.."),
    env: ROS_ENV,
    autorestart: true,
    exp_backoff_restart_delay: 1000,
    min_uptime: "10s",
    kill_timeout: 5000,
    time: true,
  }],
};
