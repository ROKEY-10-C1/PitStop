# 문제 해결 기록 (troubleshooting)

레일 셀(omnigraph) GUI 시험에서 나온 문제, 원인, 수정과 측정값을 기능별로 남긴다. 각 항목은 **증상 → 원인(측정) → 수정 → 확인**
순서다. 공정 기준은 [공정 시나리오](../PROCESS_SCENARIO.md), 실행법은 [omnigraph README](../../omnigraph/README.md).

| 문서 | 내용 |
|---|---|
| [display.md](display.md) | GUI 표시: 허브 스터드 각도, 재장전 너트 위치(USD·Fabric), 출발 뒤 바퀴 사라짐, 입고 차체, 펜스 관통, 센서 외형·손목 RGB 창 |
| [vision_bench.md](vision_bench.md) | 장착 반복 벤치(2026-12-01 지움, 결과는 남김), 손목 카메라·레이저 측정, **정답 대신 실제 센서로 장착·시험 셀(22절)**, **AMR 도킹 오차(진입 각·x·y·z) 흡수: 레이저 탐색 접근·D405 스터드 위상, 20회 40/40(23절)**, **스터드 각도를 모를 때 찾으며 돌리기·넓은 슈, 레이저 치우침 원인 = 파일럿 끝 모따기 쿠킹(24절)**, 파일럿 쿠킹·부채꼴, 레이저 기울기 보정, 모따기·모깎기, 순응 제어 시험, 슈 연장 |
| [mount_errors.md](mount_errors.md) | 장착 오차 목록(단계별 원인·지표·현재 값), 셀이 결정적이라 반복 분포가 없다는 점, 분포 그림, 반복 벤치 계획 |
| [mount.md](mount.md) | 장착 로봇: 착좌 판정 진동, 후륜 느린 접근, 판정 대기, 미리 세워 대기, 세 번째 손가락, 웹 푸셔, 속도 |
| [fastening.md](fastening.md) | 체결 로봇: 스핀들 정지(RUN_DOWN timeout), -x 방향 체결, 체결 캐리지 분리, 일찍 시작, 재장전 미리 이동 |
| [conveyor.md](conveyor.md) | 공급 벨트: 평벨트·끝 센서, 다음 타이어가 안 옴(절전) |
| [process.md](process.md) | 공정·시퀀서·AMR: 순서 변경, 충전 칸 주차, 시퀀서 재시작 버그, 레일 대기, 조기 출발, 라이다가 고정 구조물에서 멈춤, 2번 AMR 겹침 |
| [performance.md](performance.md) | 실행 속도: 원칙(물리 변화 금지), USD vs Fabric, FPS와 시뮬 배수, 프로파일(느린 이유 순위), 1배가 안 되는 이유 |

## 시험 방법 (2026-12-01 기준)

```bash
# 터미널 1: Fabric 실행기(속도 설정은 여기만). USD 실행기는 ./omnigraph/run.sh
CN7_ROS_DOMAIN=102 ./omnigraph/run_fabric.sh --build --gui --play       # 전체 공정(AMR 2대, 셀 입구 시작)
# 터미널 2: 시퀀서(Stop → Play마다 처음부터)
CN7_ROS_DOMAIN=102 ./omnigraph/tools/cell_sequencer.sh --loop
```

- 기본 domain은 102(2026-12-01 177에서 바꿈). 같은 LAN 다른 PC가 102·177을 쓰므로 혼자 시험할 때는 빈 도메인(예: 197)을 쓴다. 같은 도메인에 셀이 둘이면
  다른 PC의 실패 메시지를 시퀀서가 받아 공정을 끝낸다(2026-12-01: FL이 멈춤). `ros2 topic info /amr/state -v`로 발행자가 하나인지 본다.
  Isaac·시퀀서는 하나씩만.
- 진단 스위치(동작은 바꾸지 않음): `CN7_VIS_DIAG=2`(2 s마다 휠·너트 보임/USD−PhysX 위치, 로봇 헤드 위치, 언도크 때 바퀴 사본),
  `MOUNT_INS_LOG=1`(삽입 단계별 명령 위치·엔코더·힘 → `omnigraph/output/plant/insert_log_*.json`), `MOUNT_DIAG_INSERT=1`(삽입 접촉).
- 이벤트 기록: `omnigraph/output/plant/events.jsonl`(장착 단계 이벤트, 시뮬 시간 t).
