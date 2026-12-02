# 실제 DB·MCAP·모니터 통신 대조 결과

확인일: 2026-12-01. 중앙 DB 읽기 전용 조회와 MCAP 원본 74개 전체 검증. 기존 모니터 정규화 파서를 사용하지 않고 CDR을 독립적으로 해석했다. 이 조사에서는 모니터/Publisher/ROS 설정을 변경하지 않았다.

## 저장 구조와 조사 범위

- DB 조회 시 실행 31개. 실행 31은 진행 중(result/complete 미정)이며 연결된 MCAP은 아직 0개였다. 기존 로컬 저장본은 이전 시점의 실행 30개이므로 자동으로 같은 목록이 되지는 않는다.
- MCAP 등록은 실행 28(14개), 29(14개), 30(46개)에 있다. 74개 모두 DB의 SHA256 및 MCAP CRC 검증을 통과했다.
- PostgreSQL의 recordings.topics는 토픽 이름 목록이다. 타입은 실제 MCAP 채널/schema와 CDR 메시지에서 확인해야 한다.
- runs/step_results/wheel_results/events는 실행·공정·결과 요약이다. 현재 step_results.metrics에서 확인된 키는 체결 레일의 from뿐이며, 관절 배열은 여기에 저장되어 있지 않다. JSON/CSV가 별도 중앙 관절 DB라는 가정은 맞지 않는다.

## 실제 토픽과 타입

| 실제 토픽 | 실제 schema 타입 | 메시지 수(녹화 창 중복 포함) |
|---|---|---|
| /fasten_robot/left/cmd | std_msgs/msg/String | 11 |
| /fasten_robot/left/feedback | std_msgs/msg/String | 1,208 |
| /fasten_robot/left/joint_states | sensor_msgs/msg/JointState | 6,045 |
| /fasten_robot/left/state | std_msgs/msg/String | 10 |
| /fasten_robot/right/cmd | std_msgs/msg/String | 11 |
| /fasten_robot/right/feedback | std_msgs/msg/String | 1,249 |
| /fasten_robot/right/joint_states | sensor_msgs/msg/JointState | 6,238 |
| /fasten_robot/right/state | std_msgs/msg/String | 10 |
| /mount_robot/left/cmd | std_msgs/msg/String | 94 |
| /mount_robot/left/feedback | std_msgs/msg/String | 1,835 |
| /mount_robot/left/joint_states | sensor_msgs/msg/JointState | 9,167 |
| /mount_robot/left/state | std_msgs/msg/String | 81 |
| /mount_robot/right/cmd | std_msgs/msg/String | 105 |
| /mount_robot/right/feedback | std_msgs/msg/String | 2,141 |
| /mount_robot/right/joint_states | sensor_msgs/msg/JointState | 10,674 |
| /mount_robot/right/state | std_msgs/msg/String | 94 |
| /wheel_cell/events | std_msgs/msg/String | 0 |

실제 메시지가 있는 토픽은 16개다. /wheel_cell/events는 채널/schema만 등록되어 있고 실제 메시지는 0개다. /clock, /amr/*, 레일 cmd/state는 이 74개 로봇 단계 MCAP에 없으므로 이 파일만으로 현재 발행 부재를 단정할 수 없다.

## 관절 메시지 내부 구조

| 구분 | 실제 name 배열 | 배열 길이 |
|---|---|---|
| 장착 좌·우 | joint1, joint2, joint3, joint4, joint5, joint6, JawRSlide, JawLSlide, JawBSlide | name/position/velocity/effort 모두 9 |
| 체결 좌·우 | joint_4, joint_5, joint_3, joint_6, joint_2, Bearing ×5, joint_1 | name/position/velocity/effort 모두 11 |

**체결 배열의 길이가 잘못됐다는 이전 설명은 정정한다. 실제 길이는 일치한다.** 반복되는 Bearing 이름 때문에 기존 전역 중복 거절이 팔 관절까지 버렸던 문제다. 팔 관절은 이름별로 식별해야 하며 앞 6개를 잘라서는 J1~J6이 되지 않는다. 장착의 joint1/joint_1 대응과 비팔 중복 제외는 앞선 보완에 반영되어 현재 파일 파싱은 가능하다.

관절 원본 메시지는 총 32,124개다. 모든 메시지의 Effort 배열이 채워져 있고, Effort 벡터 전체가 0인 메시지는 없다. 개별 관절값이 0인 경우까지 미지원이라고 판단해서는 안 된다. 실제 구동 토크/solver Effort 구분은 타입 이름만으로 확정하지 않는다.

## 데이터 개수와 시간 기준

| 실행 | MCAP 원본 출현 수 | 중복 녹화 제거한 원본 프레임 | DB 작업 시작/종료 안의 시점 |
|---|---:|---:|---:|
| 28 | 3,946 | 2,757 | 2,056 |
| 29 | 5,486 | 3,652 | 3,239 |
| 30 | 22,692 | 14,379 | 13,646 |

- MCAP의 작업 전후 녹화 창이 겹치므로 여러 파일에 같은 원본 메시지가 들어 있다. 32,124와 18,941은 같은 범위의 개수가 아니다.
- JointState.header.stamp와 MCAP log_time은 원본에서 사실상 일치한다(차이 최대 약 1ns). 이 파일의 MCAP log_time은 벽시계가 아닌 시뮬레이션 시각이다.
- feedback JSON의 t는 MCAP 시각보다 약 8.33ms 앞선 시각이다. 완전히 동일한 timestamp라고 가정해서는 안 된다.
- 파일 내부 JointState 시각 역행과 중복 시각은 이번 범위에서 0건. 서로 다른 파일의 겹치는 녹화는 별도 중복이다.
- 관측된 양의 관절 표본 간격 중앙값은 약 20.83ms. 설정상 50Hz와 특정 간격의 역수로 얻은 순간 빈도를 동일시하지 않는다.

## cmd/state/feedback 실제 데이터 의미

- cmd/state의 ROS 타입은 std_msgs/msg/String이며 data는 FL:pick, RL:tighten, FR:reload:done 같은 일반 문자열이다.
- feedback도 ROS 타입은 std_msgs/msg/String이다. data 안에 JSON 객체가 들어 있으며 별도 사용자 정의 ROS 메시지 타입이 아니다.
- 장착 feedback 필드: t, slot, job, busy, held, last, rail_x. 이 범위에서 위치·속도·Effort는 feedback이 아닌 JointState에 있다.
- 체결 feedback: t, slot, job, busy, held, elapsed, rail.{pos,x,moving}, ctrl.{state,operation,corner,...}. F/R은 이 피드백의 레일 위치 이름으로 실제 확인된다.
- 체결 ctrl에서 실제 관측한 상태: PARK, DONE, RELOAD_MOVE, RELOAD_CHECK, RELOAD_CLEAR, SETTLE, APPROACH, ALIGN, ENGAGE, RUN_DOWN, SEAT, RETRACT, IDLE.
- 관절 목표각/목표속도는 이 MCAP의 JointState 및 feedback JSON에서 확인되지 않았다. 실제 관절각을 목표값이라고 다루어서는 안 된다.

## 아직 남은 모니터와 데이터 해석 불일치

### 1. 기본 Domain 값 불일치

- 사용자 기준과 확인한 Isaac Sim GUI 프로세스 환경: ROS_DOMAIN_ID=101.
- 모니터 __main__.py와 ui.py의 환경변수/옵션이 없을 때 기본값: 177. desktop_launcher.py는 이를 101로 지정하지 않는다.
- 따라서 환경변수/옵션 없이 실행하면 사용자 기준과 다른 Domain을 선택할 수 있다. 이번 조사에서 설정을 바꾸지는 않았다.
- IsaacSim03에서 동일 FastDDS 프로필로 읽기 전용 그래프 탐색을 했지만 Domain 101/177 모두 프로젝트 토픽을 발견하지 못했다. 이것만으로 다른 PC의 Publisher 중단이나 DB에 기록된 과거 토픽 부재를 단정하지 않는다. 현재 DDS 발견/장면 실행 상태 검증은 별도로 필요하다.

### 2. 현재 job과 ctrl 안의 이전 작업 결과를 구분하지 않음

실제 원본 예:

```json
{
  "t": 50.7,
  "slot": "fasten_left",
  "job": "RL:tighten",
  "busy": true,
  "held": false,
  "ctrl": {
    "state": "DONE",
    "operation": "reload",
    "corner": "FL",
    "message": "",
    "magazine_error_mm": 0.31393,
    "magazine_pattern_error_mm": 0.02678,
    "loaded_nuts": 5
  },
  "elapsed": 0.0,
  "rail": {
    "pos": "R",
    "x": 0.0,
    "moving": false
  }
}
```

job은 RL:tighten인데 ctrl.operation=reload, ctrl.corner=FL, ctrl.state=DONE이다. 외부 작업은 시작됐지만 내부 ctrl에는 이전 전륜 재장전 결과가 남아 있는 과도 구간이다. 이것을 후륜 체결 완료나 후륜 현재 측정값이라고 바로 연결하면 잘못된다.

전체 녹화 출현 기준 job/ctrl.corner 불일치는 좌 151회, 우 178회다. 창 중복이 포함된 메시지 수이며 독립적인 실패 횟수가 아니다.

현재 live.py와 mcap_import.add_metrics는 ctrl.corner/operation과 job의 문맥 호환을 검사하지 않고 지원 숫자 필드를 평탄화한다. 이 위험은 이름 매핑 수정과 별개이며 아직 남아 있다.

### 3. 실시간의 유휴 상태를 이전 단계와 분리하지 않음

원본 feedback은 busy=false, job=null을 보낸다. LiveHub는 이때 기존 job/phase를 명시적으로 지우지 않으므로 실시간 관절 부하가 마지막 작업 단계로 계속 분류될 수 있다. DB 작업 경계로 잘라낸 과거 MCAP 분석과 실시간 분석을 같은 범위라고 가정하면 안 된다.

### 4. 원본 피드백의 일부 필드가 정규화 저장에서 빠짐

현재 whitelist는 gap/tilt/seat_error/axis_error/pattern_error/nut_drift/turns/required_turns 등을 읽는다. 실제 존재하는 position_error_mm, pattern_phase_deg, min_stud_protrusion_mm, retract_clearance_mm, magazine_error_mm, magazine_pattern_error_mm, loaded_nuts, attached_nuts와 상세 ctrl.state/operation/corner 등은 동일하게 보존하지 않는다. 원본 파일에 데이터가 없다는 뜻이 아니라 모니터의 정규화 범위가 좁다는 뜻이다.

### 5. 비교 범위 차이가 전체 비교 불가로 번짐

joint_load.py는 두 실행의 작업·바퀴·시도·시간 기준 집합이 완전히 같아야 전체 행 변화량/변화율을 계산한다. 공통 작업이 있어도 다른 작업이 하나 섞이면 전체 행이 N/A가 된다. 현재 실행 30/29의 부하 비교 행 전체 변화율은 이 조건으로 막히지만, 같은 실행의 관절 시간 비교에서는 공통 문맥의 54개 유효 통과 행을 계산할 수 있다. 이 상황을 단순히 원본 데이터 없음이라고 표시해서는 안 된다.

### 6. 잡기 성공을 held만으로 판단할 수 없음

이번 MCAP의 네 로봇 feedback.held는 모두 false였다. 이 필드가 실제 그리퍼 파지 판정을 구현한 값인지 확인되지 않았으므로 false를 실제 파지 실패라고 해석할 근거가 없다.

## DB의 공정 식별 데이터

events.source는 원본 ROS 토픽명 대신 amr/work_station/amr_release 같은 수집기 내부 출처 라벨이다. DB source 라벨을 ROS 토픽명/타입으로 오해하면 안 된다.

work_station detail에는 amr, order, cycle, station=B, pose가 실제 보존되어 있다. amr_release에는 같은 식별자 및 work_complete, robots_clear, load_retained, route_clear가 있다. 출고 허용과 실제 차량 출발은 별개 이벤트다. /amr의 docked/undocked 이벤트 존재는 SQL로 확인했지만 이 74개 MCAP 안에서 해당 ROS 메시지 타입을 직접 읽은 것은 아니다.

## 원본 감사 파일

- outputs/ros_contract_audit/actual_ros_contract.json: DB 스키마, 74개 파일별 메타데이터, 전체 토픽·타입·필드 및 데이터 품질.
- semantics_counts.json: 겹친 녹화/고유 프레임/작업 범위 및 feedback 값 분포.
- feedback_context_mismatch.json: job과 ctrl 작업 대상이 어긋난 실제 예 및 수.
- db_signal_details.json: DB 이벤트의 실제 식별 JSON과 metrics 키.

우선순위는 Domain 통일 확인, 관절 이름 계약 명시, 현재 작업/이전 ctrl 결과 및 유휴 구간 분리, 원본 필드 보존, 공통 문맥만 비교하는 처리로 재정렬하는 것이다. 이 보고서는 현재 관측된 사실과 코드의 차이를 정리한 것이며 전체 모니터가 정상이라고 판정한 문서가 아니다.
