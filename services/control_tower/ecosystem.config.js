// pm2 설정: 관제 화면 서버(수신 전용) 상시 실행
//   처음 한 번: pm2 start services/control_tower/ecosystem.config.js && pm2 save
//   띄우기 전: ros2 node list 로 가짜 셀·다른 관제 서버가 없는지 확인(같은 도메인에 중복 금지)
//   인스턴스는 1개만: 알람 이력·실시간 값이 메모리에 있어 늘리면 화면마다 값이 달라진다.
//   서버를 다시 켜면 알람 이력이 사라진다(DB에 알람 표 없음) → 재시작 횟수를 제한하고 로그를 같이 본다.
const ROS_DOMAIN = process.env.CN7_ROS_DOMAIN || "103";   // 운영 셀 도메인. 바꿀 때는 services/set_domain.sh <번호>
module.exports = {
  apps: [{
    name: "cn7-tower",
    script: "services/control_tower/run_tower.sh",
    interpreter: "bash",
    cwd: require("path").resolve(__dirname, "../.."),
    env: { ROS_DOMAIN_ID: ROS_DOMAIN, CN7_TOWER_BIND: "0.0.0.0" },   // 다른 PC에서 접속(로그인 없음: 셀 내부망에서만 열 것)
    instances: 1,
    exec_mode: "fork",
    autorestart: true,
    exp_backoff_restart_delay: 1000,
    max_restarts: 20,
    min_uptime: "10s",
    kill_timeout: 5000,
    time: true,
  }],
};
