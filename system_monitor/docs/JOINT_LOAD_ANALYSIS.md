# 관절 부하 분석 구현·검증 기록

작성일: 2026-12-01 (한국시간)

## 1. 기존 ROS2 신호와 발행 경로

토픽을 새로 만들거나 Publisher를 수정하지 않았다.

| 로봇 식별자 | 기존 관절 토픽 | 메시지 |
|---|---|---|
| mount_left | /mount_robot/left/joint_states | sensor_msgs/msg/JointState |
| mount_right | /mount_robot/right/joint_states | sensor_msgs/msg/JointState |
| fasten_left | /fasten_robot/left/joint_states | sensor_msgs/msg/JointState |
| fasten_right | /fasten_robot/right/joint_states | sensor_msgs/msg/JointState |

기존 수집 설정의 arm_joint_names와 실제 메시지의 name을 기준으로 J1~J6을 대응한다. 기본 설정은 joint_1~joint_6이다. 집게/스핀들 관절은 팔 관절 24개에 포함하지 않는다.

작업 단계·바퀴는 같은 로봇의 기존 cmd/state/feedback 및 관측 문맥을 재활용한다. 실행 UUID, vehicle, attempt, clock epoch와 시간 기준을 유지한다. 신뢰할 수 없는 공정 문맥은 별도 표시하며 알려진 다른 문맥을 같은 작업으로 비교하지 않는다.

검토한 Git 참조는 origin/main 02b5e31ee6beb4dac192b522d026707d2d00ada6의 다음 파일이다.

- omnigraph/build_cell_graph.py: joint_graph가 네 팔의 isaacsim.ros2.bridge.ROS2PublishJointState를 생성한다.
- omnigraph/cell_runtime/feedback.py: Feedback._bind가 실제 articulation의 targetPrim을 지정하며 CN7_JOINT_HZ 기본 50Hz로 발행을 구동한다. 이는 발행 설정 확인이며 현재 실시간 수신을 확인한 것은 아니다.
- collectors/collector.py, recorder.py: 기존 JointState CDR을 MCAP에 보존하고 recordings에서 MinIO 경로를 참조한다. PostgreSQL 공정 요약은 연속 Effort 저장소가 아니다.

## 2. Effort 의미·단위와 사용할 수 있는 원본

JointState.effort의 유효한 수치를 읽고 이름별로 저장·분석한다. 위치·속도·Effort 쌍은 같은 메시지의 같은 관절·시각에 실제 기록된 값만 사용한다. 위치/속도만으로 토크를 역산하지 않는다.

현재 확인한 프로젝트 코드는 내장 PublishJointState 노드의 targetPrim 경로를 사용한다. 발행값이 구동 토크인지, solver가 계산한 관절 방향 Effort인지, 명령 Effort인지 원본 실행에서 검증하지 못했다. 따라서 새 화면은 **관절 Effort / 단위 미확인**으로 표시한다. 기존 호환 필드 joint_torque_nm이라는 이름 자체를 Nm 확인 근거로 삼지 않는다.

NVIDIA API도 이 값들을 구분한다.

- [Isaac Sim 5.1 Core API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.api/docs/index.html): get_applied_joint_efforts는 set_joint_efforts로 설정한 값, get_measured_joint_efforts는 물리 solver가 관절 운동 방향으로 계산한 값, get_measured_joint_forces는 링크 관절 반력/토크이다. 이 구분을 프로젝트의 내장 노드가 어느 경로로 채우는지 확인한 결과로 오해하면 안 된다.
- [Isaac Sim 5.1 PublishJointState 노드](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.ros2.bridge/docs/ogn/OgnROS2PublishJointState.html): 사용하는 내장 발행 노드의 공식 참고 문서.

최대 구동 Effort 설정과 solver/반력 기반 Effort를 같은 물리량이라고 가정하지 않는다. 제조사 정격 토크도 임의로 대입하지 않는다.

## 3. 추가·수정한 파일

추가:

- cn7_monitor/actuator_web/joint_load.py: 원본 선택, 관절 식별, 데이터 품질 진단, 통계, 시간 가중 적분, 필터, 실시간 창, 그래프 캐시, 공통 각도 통과 분석.
- cn7_monitor/actuator_web/static/joint_load.js: 네 번째 분석 메뉴와 화면, 두 실행 선택, 24관절 히트맵, 상세·그래프·산점도·공정별 표·공통 각도 구간.
- tests/test_joint_load.py: 계산·데이터 연결·결측/0·시간 경계·공통 각도·실시간 체크포인트 검증.
- docs/JOINT_LOAD_ANALYSIS.md: 이 문서.

수정:

- joint_data.py: Effort 상태 missing/empty/invalid_length/unidentified/valid/all_zero와 출처·미확인 물리량을 보존. Effort 길이가 잘못되어도 유효한 위치/속도는 보존.
- importers.py: 위 Effort 진단 메타데이터를 MCAP/JSON 정규화 뒤에도 보존.
- live.py: 위치 없이 Effort만 있거나 진단할 JointState 원본이 있는 경우도 체크포인트에 저장.
- joint_analysis.py: 기존 통과 계산에 선택한 실제 joint_name 필터만 추가. 기존 시간 비교 계산 유지.
- server.py: 기존 loopback 서버에 /api/joint-load/runs, analyze, trace 연결. DB/MinIO 원본 조회는 기존 joint_sources를 재사용.
- static/analysis.js, index.html, style.css: 기존 메뉴·디자인 유지하며 관절 부하 분석 추가. 파일 가져오기 후 새 페이지 목록도 갱신.
- actuator_view.py: 페이지 설명에 관절 부하 분석 표시.
- tests/test_mcap_import.py: 실제 CDR MCAP에서 Effort 및 상태 보존, 잘못된 Effort 길이로 위치가 사라지지 않는지 검증.
- README.md: 새 기능 안내 추가.

## 4. 구현한 기능과 사용 방법

액추에이터 분석 → **관절 부하 분석**으로 이동한다.

1. 원본을 로컬 기록 / 중앙 DB 실행 / ROS2 실시간 중 선택한다.
2. 기록 분석은 기준 실행을 선택한다. 비교 실행을 추가하면 동일한 로봇·관절의 통계와 그래프를 함께 표시한다.
3. DB 실행의 MCAP 조회는 기존 recordings→MinIO→로컬 정규화 저장 경로를 사용한다. 저장소 주소·키는 관절 시간 비교 페이지의 MCAP 저장소 접속 설정을 재사용한다. DB 주소는 기존 DB 조회 탭과 공유한다.
4. 로봇·관절·작업·바퀴·시간 범위를 필터링할 수 있다. 시간 필터는 원본의 시각 기준이며 epoch 경계는 합치지 않는다.
5. 4×6 히트맵에서 관절을 클릭하면 상세 통계와 그래프가 나온다. 두 실행의 히트맵은 공통 색 범위를 사용한다. 최대/평균/RMS/P95·시간 가중 지표·최대값 변화량/변화율을 선택한다.
6. Effort 원본/절대값과 관절 위치·속도를 공통 시간축으로 표시한다. 원본 시각 또는 각 실행 첫 관측 0초 정렬을 선택한다. 그래프의 실제 표본을 클릭하면 시각·위치·속도·Effort·작업을 함께 확인한다.
7. 위치↔Effort, 속도↔Effort 산점도는 같은 메시지에 실제 값 쌍이 있을 때만 활성화한다.
8. 공정별 최대/평균/RMS/P95, 연속 관측 시간 및 표본 수를 표시한다. 명시된 단계가 없으면 미확인으로 남긴다.
9. 동일 방향·동일 각도 통과 분석은 기존 관절 시간 비교 모듈을 재사용한다. 자동/수동 각도 범위를 선택할 수 있고 시간 필터도 적용한다. 통과 경계 안의 실제 Effort 표본만 사용하며 표본 없는 경계 값을 만들어내지 않는다. 여러 통과 사이를 시간 가중 계산으로 연결하지 않는다.
10. 실시간 분석은 기존 ROS2 수신 허브의 관측 창을 약 1.5초마다 읽는다. 기본 창은 60초이며 전체 실행 통계라고 표시하지 않는다. 미연결/오래된 상태를 명시하고 마지막 기록을 새 데이터로 꾸미지 않는다.

색은 상대적 기록값의 크기다. 높은 절대값만으로 위험/과부하를 판정하지 않는다. N/A는 누락/비교 불가이며 숫자 0과 구분한다. 모두 0이면 초기값·미지원인지 실제 0인지 확인되지 않았다는 문구를 표시한다.

## 5. 지표 계산 방식

| 지표 | 계산 |
|---|---|
| 최대 절대 Effort | max(abs(e)); 같은 실제 표본의 시각·공정·관절 위치·속도를 함께 기록 |
| 평균 절대 Effort | mean(abs(e)) |
| RMS Effort | sqrt(mean(e²)) |
| P95 절대 Effort | 정렬된 abs(e)의 95% 위치를 인접 순위 사이 선형 보간 |
| 시간 가중 평균 절대 Effort | 허용 간격 내 인접 표본의 선형 Effort 모델에서 abs(e) 적분 / 유효 관측 시간. 부호가 바뀌면 0 교차를 나눠 계산 |
| 시간 가중 RMS | sqrt(선형 Effort 모델의 e² 적분 / 유효 관측 시간) |
| 변화량 | 비교−기준 |
| 변화율 | (비교−기준)/기준×100. 기준 0/결측/문맥 불일치면 N/A |
| 관측 시간 | 동일 출처·epoch·구간·작업·바퀴·차량·시도·시간 기준 내 허용 간격의 합. 전체 실행 소요 시간과 다름 |

자동 허용 간격은 해당 관절의 양의 표본 간격 중앙값×3이다. 간격이 3개 미만이면 시간 가중 값은 계산하지 않으며 사용자가 최대 간격을 지정할 수 있다. 구동 제한 사용률, 기준 초과 시간/비율은 물리량·단위가 호환되는 실제 제한값이 없으므로 현재 비활성화했다.

RMS는 모터의 실제 온도/열적 부하 측정값이 아니다. Effort 감소를 성공률·정밀도 개선이라고 자동 판정하지 않는다. 기록된 조건은 표시하지만 미기록 조건을 같다고 가정하지 않는다.

## 6. 검증 결과

- Python 회귀 테스트 **163개 통과**. 부하 신규 테스트와 기존 MCAP/관절/공정/원격 실험 테스트를 포함한다.
- 압축 MCAP에 실제 ROS2 CDR을 직렬화한 격리 시험: 위치·속도·Effort 단위 처리/이름 매핑/상태 보존 및 Effort 길이 오류 분리 통과.
- 새 Qt 내장 화면: 두 실행 선택, 24×2 히트맵, 0과 N/A 구분, 공통 색 범위, 20% 수치 변화, 클릭 상세·3개 시계열·2개 산점도, 동일 30→60° 구간 비교, 요약-only 시 가상 그래프 없음, 실시간 미연결 표시 통과. 이 수치는 시험용 fixture이며 사용자 실행 결과가 아니다.
- 기존 공정 시간 GUI: 실제 로컬 29개 실행 요약 조회, 얇은 단일 막대, 1→5→4개 공유 누적 선그래프, 대기 미측정 표시 통과.
- 기존 관절 시간 GUI: 자동/수동 구간·그래프 유지 통과.
- 원격 실험 GUI: 새 메뉴 이후 기존 연결 전 보호·연결 실패 표시 유지 통과. Isaac 실험을 실행하지 않았다.
- 깨끗한 패키지 설치 확인: 새 Python/JS 포함, 기존 폐기 UI·측정 DB·접속 설정·백업 제외.

### 실제 중앙 서버 확인 (이전 시간 비교 보고서 이후 갱신)

이번 재시도에서는 PostgreSQL 172.18.0.221:5432 연결이 성공했다. 읽기 전용 쿼리에서 recordings **74개, 실행 3개**를 확인했다.

- 실행 30: ok, complete=true, MCAP 46개
- 실행 29: ok, complete=true, MCAP 14개
- 실행 28: aborted, complete=false, MCAP 14개

MinIO 172.18.0.221:9000은 health 200을 반환했다. **MCAP 원본 익명 읽기는 AccessDenied로 거절되었다.** 따라서 현재 검증은 DB의 파일 경로/메타데이터와 실제 저장소의 인증 실패 구분까지이며, 실제 원본에 Effort가 있는지·비어 있는지·모두 0인지 확인하지 못했다. 채널 목록에 joint_states가 있다는 사실만으로 실제 메시지 존재를 주장하지 않는다.

프로젝트 문서 collectors/minio/README.md에는 setup.sh가 임의 비밀번호와 업로드 계정을 로컬 .env에 만들며 .env는 커밋하지 않는 구조로 설명되어 있다. 접근 가능한 서비스라고 해서 익명 읽기 가능한 버킷은 아니다. 임의 비밀번호 시도나 서버 권한 변경은 하지 않았다.

실제 원본 조회 시도는 outputs/joint_load_actual_validation의 격리 SQLite와 report.json에 상태만 남겼으며, 사용자 분석 DB에 시험 데이터를 넣지 않았다. DB 및 원본 파일을 원격에서 수정하지 않았다.

## 7. 현재 한계

- 실제 ROS2 연결 중 Effort 발행/수신과 실제 MCAP 수치 분석은 아직 검증하지 못했다.
- 현재 로컬 분석 DB의 29개 실행은 공정 요약이다. 이 요약만으로 관절 부하를 복원할 수 없다.
- 물리량·단위 미확인으로 토크(Nm) 단정, 제조사 한계, 최대 구동 제한 사용률·고부하 지속 시간은 제공하지 않는다.
- 실시간은 제한된 관측 창이다. 전체 실행 결과는 저장된 실행/MCAP으로 분석해야 한다.
- 관절 부하 원인을 산점도만으로 확정하지 않는다. 같은 각도라도 다른 관절 자세·하중·대상이 다를 수 있다.

## 8. 추가로 필요한 데이터

새 토픽이나 Publisher 변경을 요구하지 않는다. 먼저 기존 MinIO의 읽기 권한/Access Key·Secret Key를 설정해 실제 MCAP을 읽어야 한다. 이후 다음을 확인한다.

1. 각 로봇 name/position/velocity/effort와 header timestamp가 실제 채워져 있는지.
2. 비어 있거나 모두 0인 Effort의 실제 지원 여부 및 내장 노드의 수치 출처.
3. 구동 토크/단위로 표시하려면 사용 중인 Isaac 버전·발행 구현에서 그 물리량을 확인할 근거.
4. 제한 사용률이 필요하면 그 측정 물리량과 호환되는 실행 시점별 실제 구동 제한·출처. 제조사 정격 토크와 구분해야 한다.

원본에 Effort가 기록되지 않았다면 기존 위치/속도로 임의 복원하지 않는다. 기존 노드의 지원/설정을 확인한 뒤 필요한 최소 보완을 별도로 제안한다.

## 9. 기존 시스템에 미치는 영향

추가 기능은 기존 로컬 분석 서버의 읽기/분석 API이다. 원격 DB 스키마·ROS2 토픽명·메시지 타입·QoS·로봇 제어·Publisher를 변경하지 않았다. 기존 공정/관절 시간 분석과 원격 실험 메뉴를 유지했다. 원격 시뮬레이션을 새로 실행하거나 정지하지 않았다. Git 커밋/푸시는 하지 않았다.

## 2026-12-01 추가 검증: 로컬 초기화 후 실제 원본 재수집 완료

이전의 인증 실패 상태 이후 사용자가 MinIO 인증 정보를 설정했다. 저장소 주소가 웹 콘솔 `http://10.10.0.4:9001`로 입력되어 있어 확인된 파일 API `http://172.18.0.221:9000`으로 수정했으며 키는 유지했다.

로컬 분석 DB는 SQLite 백업 후 중앙 DB의 실행 30개로 다시 구성했다. 등록된 MCAP **74개 전체**를 새로 다운로드하고 SHA256을 확인했다. 실행 1~27은 DB에 연결된 MCAP 등록이 0개이며, 실행 28/29/30에 각각 14/14/46개가 있다.

실제 데이터로 두 파싱 문제도 확인·보완했다.

- 장착 팔의 실제 이름은 joint1~joint6이다. 수집 설정의 joint_1~joint_6과 검증된 이름 대응을 적용하며 원본 이름과 대응표를 보존한다. 배열 앞 6개를 임의로 팔 관절이라고 간주하지 않는다.
- 체결 팔은 Bearing이라는 비팔 관절 이름이 5번 반복된다. 분석 대상인 팔 관절 이름은 각각 유일하므로 중복 비팔 관절만 제외하고 정상 팔 데이터를 보존한다. 팔 관절 자체가 중복되면 계속 식별 실패로 처리한다.
- 원본 중 해당 로봇 메시지가 없는 MCAP도 빈 녹화로 보존하고 나머지 파일 처리를 중단하지 않도록 했다. 관측값은 생성하지 않는다.

최종 관절 상태 시점: 실행 28 **2,056**, 실행 29 **3,239**, 실행 30 **13,646**개, 총 **18,941**개. 부하 분석의 실행 30/29에서 각각 **24개 관절**, **81,876 / 19,434개 관절별 Effort 표본**을 확인했다. 실제 비영(0이 아닌) Effort 값도 기록되어 있다. 다만 그 물리량·단위와 구동 토크/제한값 호환성은 여전히 별도 확인 대상으로 남긴다.

실제 실행 30과 29의 관절 시간 비교는 문맥별 행 264개 중 유효 공통 통과 행 **54개**를 계산했다. 작업 구성이 다른 행은 강제로 비교하지 않았다. 재수집된 MCAP 조각이 공정 시간 화면에서 별도의 실행으로 늘어나지 않도록 원본 실행 30개로 유지했다.

이름·중복 비팔 관절·원본 미등록 표시 회귀 시험 추가 후 Python 테스트 **166개 통과**. 실제 분석 결과는 `outputs/actual_monitor_after_reset.json`에 보존했다. 원격 DB/원본/로봇 제어 코드는 변경하지 않았다.
