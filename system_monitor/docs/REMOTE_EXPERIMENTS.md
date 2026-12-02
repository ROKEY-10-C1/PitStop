# 원격 Isaac Sim 액추에이터 실험

## 구현 범위와 확인 상태

기존 관리자 화면은 변경하지 않고 액추에이터 분석 안에 세 번째 메뉴를 추가했다. 기존 공정 시간 분석·관절 시간 비교와 같은 PySide6/QWebEngine 화면 및 로컬 HTTP 서비스에서 동작한다. 기존 두 화면이나 바탕화면으로 분리한 옛 화면을 복원하는 기능이 아니다.

- 구현: 연결 설정, SSH 환경 확인, 실제 관절 설정 조회 요청, 기준 실행, 한 관절·한 파라미터 변경 실행, 적용값 재조회, 중단, MCAP 회수, 기존 분석기에 가져오기, 실제 그래프·지표 비교.
- 로컬 검증: 허용 명령·입력 검증, 실행 상태, 설정 조회와 실행 가능 여부 구분, 적용값 재조회, 시드 적용 범위, MCAP 코덱과 저장, GUI의 미연결·실패 상태. SDK 부분은 실제 Isaac PC에서 미검증이다.
- 실제 연동: **아직 확인하지 못했다.** 2026-12-01 이 PC에서 문서상 Isaac PC인 `10.10.0.2:22` TCP 연결이 2.5초 안에 성립하지 않았다. 이는 SSH 접근을 확인하지 못했다는 뜻이며 서버가 존재하지 않는다는 뜻이 아니다.
- 자동 반복 실험, 자유로운 새 관절 궤적, 목표값 기반 RMSE/오버슈트/정착 시간, 에너지 분석은 이번 초기 구현에 포함하지 않는다. 없는 값을 채우지 않는다.

## 기존 코드·신호 조사

조사 기준은 cn7-map main `02b5e31ee6beb4dac192b522d026707d2d00ada6`이다. 모니터는 로컬 변경본을 기준으로 한다.

| 항목 | 현재 구현 및 재사용 범위 |
|---|---|
| 모니터 진입 | `run.py` → `cn7_monitor.__main__`, GUI는 `ui.py` |
| 관리자 화면 | `ui.py`, `cell_progress.py`, `cell_widgets.py`, `rail_positions.py`; 변경하지 않음 |
| 개발자 화면 | `actuator_view.py` → QWebEngine → `actuator_web/static/analysis.js`의 메뉴·렌더링 |
| 기존 수신 | `ros_bridge.py`의 QThread에서 rclpy 구독·큐 처리; 메인 UI를 막지 않음. 기존 토픽 그대로 사용 |
| 기존 저장 | `actuator_web/live.py`의 실제 관측 → `server.Store`의 SQLite imported 기록. 중앙 DB는 별도 읽기 전용 조회 |
| MCAP | `mcap_import.py`: ROS2 CDR 해석, 관절 이름 매핑, rad→deg, cmd/state 매칭. 새 실험도 이 코드로 읽음 |
| 기존 비교 | `timing.py`, `joint_timing.py`와 SVG 화면. 새 실험 기록도 imported이므로 기존 목록에서 분석 가능 |
| 외부 실행 | 기존 모니터에는 Isaac 원격 실행·관절 설정 변경 서비스가 없음. 승인받은 SSH 전용 모듈 추가 |
| Headless | `omnigraph/run.sh`, `run_headless.py`가 기존 장면과 Runtime·컨트롤러를 재사용. 새 어댑터도 같은 Python 환경·진입점을 사용 |
| Isaac 버전 | 저장소 문서의 검증 기준은 5.1 계열. 실제 설치 버전은 원격 VERSION 파일이 있을 때만 표시; 없는 경우 미확인 |
| USD·모델 | `scene/wheel_cell.usda`, `wheel_fasten_sim/wheel_fasten_compact.usda`, Kawasaki RS080N 및 공용 모델 재사용 |
| 제어 | 장착 `cn7_common/mount/side.py`의 PhysX tensor position targets·기존 Lula IK, 체결 `wheel_fasten_sim/fastening.py`의 Drive target position 사용. 새 제어 알고리즘 없음 |
| Prim·관절 | 동적 캐리지 부착 뒤 `CellPlant.units/fasten`과 실제 tensor `dof_names`에서 조회. 런타임 Prim을 상수로 추측하지 않음 |
| 파라미터 | PhysX tensor의 stiffnesses, dampings, max_forces, max_velocities 중 실제 API와 angular force drive가 있는 값만 변경 허용. 관절 목표는 기존 컨트롤러가 소유하므로 변경 후보로 제공하지 않음 |

### 실제 ROS2 계약과 분석 가능 범위

`kind=mount/fasten`, `side=left/right`. 아래 형식은 기존 `contract.py`, `build_cell_graph.py`, `feedback.py`에서 확인했다. 새 토픽·서비스·액션·커스텀 메시지는 추가하지 않는다.

| 토픽 | 타입 | 기존 생산자·소비자 | 데이터·재사용 |
|---|---|---|---|
| `/<kind>_robot/<side>/joint_states` | sensor_msgs/msg/JointState | Isaac 그래프 → 모니터·녹화기 | name, position, velocity, effort, header.stamp. 기본 50 Hz, 실제 발행·배열 채움은 실행 시 확인 |
| `/<kind>_robot/<side>/feedback` | std_msgs/msg/String | Isaac Feedback → 모니터·녹화기 | JSON t, slot, job, busy, held, ctrl/last, 레일 정보 등. 기본 10 Hz |
| `/<kind>_robot/<side>/cmd` | std_msgs/msg/String | 기존 셀 시퀀서 → Isaac 로봇 칸, 모니터·녹화기는 관측 | `<wheel>:<step>`; 목표 관절각 명령이 아님 |
| `/<kind>_robot/<side>/state` | std_msgs/msg/String | Isaac 로봇 칸 → 시퀀서·모니터·녹화기 | done/fail/busy; 성공 판정의 물리적 의미는 기존 제어기 결과와 함께 확인 |
| `/wheel_cell/events` | std_msgs/msg/String | Isaac 런타임 → 모니터·녹화기 | 기존 실제 이벤트·측정값이 있는 경우만 사용 |
| `/clock` | rosgraph_msgs/msg/Clock | Isaac 그래프 → 기존 ROS 노드·rosbag2 | 시뮬레이션 시간. rosbag2 --use-sim-time으로 기록 |
| `/amr/work_station`, `/wheel_cell/amr_release` | std_msgs/msg/String | 기존 AMR/런타임·시퀀서 | 공정 단계와 출차 허가. 새 실행기도 기존 시퀀서를 그대로 실행 |

| 분석 지표 | 필요한 데이터·기존 신호 | 계산·가능 여부 | 부족한 데이터·한계 |
|---|---|---|---|
| 실제 관절각 | joint_states.position + stamp | 이름 매핑 후 deg, 실제 시계열 비교 | 기록이 없으면 비활성 |
| 최대·평균 실제 속도 | joint_states.velocity + stamp | 절댓값 최댓값, 유효 인접 구간의 시간 가중 평균 | 각도 차로 계산된 속도는 실측 속도와 분리 |
| 가속도 | 실제 velocity + stamp | 같은 관절 인접 시각 차분; 0.25초 초과 공백은 제외 | 노이즈 확대, 충분한 표본 필요 |
| 관절 구간 시간 변화율 | position, stamp, 로봇/작업 식별 | 기존 관절 시간 비교 페이지 사용 | 동일 방향·단계·구간 통과 필요 |
| 공정 시간 | cmd/state 및 실제 실행 결과 | 기존 공정 시간 분석 재사용 | 관측 범위와 전체 공정 시간 구분 |
| 선행 작업 대기 | 대기 준비·시작·해제·차단 작업 | 현재 별도 기록 없어 미측정 | 일반 명령 공백으로 대체하지 않음 |
| Effort | JointState.effort | 값이 실제 있으면 원시값 시계열 표시 | 실제 applied/measured 의미 미확인, 에너지·실제 모터 토크 단정 안 함 |
| 추종 오차·RMSE | 목표 관절각 + 실제각, 동기 시각 | 현 토픽에는 목표값이 없어 제외 | 제어 코드의 내부 목표가 ROS로 발행되지 않음 |
| 오버슈트·정착 시간 | 적절한 고정 목표 입력·변경 시점·허용 오차 | 현 범위에서 제외 | 기존 작업 궤적을 step 입력으로 간주하지 않음 |
| TCP·자세 오차 | 같은 좌표계의 실제/목표 pose | 현재 비교 기능에서 제외 | 필요한 pose·좌표 변환·동기 자료 미확보 |
| 성공률 | 여러 실제 실험의 성공 판정 | 단일 실행에는 표시하지 않음 | route_done은 실행 종료 근거이며 임의로 성공률 100%로 바꾸지 않음 |

## SSH 연결과 최초 사용

1. 메뉴 **원격 파라미터 실험**에서 SSH 접속 이름 또는 IP, 필요 시 사용자·포트·원격 경로를 저장한다. OpenSSH 클라이언트를 사용하며 기존 SSH 설정/키 인증과 등록된 호스트 키를 사용한다. 비밀번호를 웹 화면에 받지 않는다.
2. Git에서 확인한 Isaac PC 후보는 10.10.0.2다. 계정은 문서에서 확정하지 못했다. `~/project/cn7-map`은 collector 설명의 경로 예시여서 Isaac PC 경로로 단정하지 않는다. 저장소 경로를 비우면 이 경로와 `~/cn7-map`만 검사한다. Isaac 설치는 기존 run.sh와 같이 ISAAC_SIM 또는 `~/isaacsim`을 검사한다.
3. SSH·실행 파일 확인을 누른다. 성공해도 파일 존재만 확인한 단계이며 GPU·Isaac·관절 초기화 성공을 뜻하지 않는다. ROS2 Jazzy 환경 및 rosbag2 MCAP 플러그인도 필요하다.
4. 기존 공정을 종료한 뒤 종료 확인란을 체크한다. 실제 로봇을 선택하고 동일 조건 실험용 시드를 정한다. 설정 조회도 잠시 Isaac을 실행한다.
5. **실제 관절 설정 조회**가 완료되어야 실제 Prim, 관절 이름, 기준값, 변경 가능한 파라미터가 표시된다. 단위가 확인되지 않은 stiffness/damping은 PhysX tensor API 원시값이라고 명시하며 USD의 degree 기준 값과 섞어 변환하지 않는다. API·drive가 지원하지 않으면 비활성이다. 근거 없는 물리적 최솟값·최댓값은 지정하지 않고 숫자 유효성·API 표현 범위만 검사한다.
6. **기준 설정으로 실행**을 먼저 완료하고 실제 MCAP을 확보한다. 같은 초기 지문을 가진 기준 기록이 있어야 변경 실험이 가능하다.
7. 관절 하나·파라미터 하나·변경값을 지정하여 **변경 설정으로 실행**한다. 읽은 실제 적용값이 요청값과 다른 경우 즉시 중단한다.
8. 완료하면 실제 ROS2 MCAP을 SSH로 회수해 기존 importer로 읽는다. 표에서 기준·비교 기록과 분석 관절을 선택한다. 실제 존재하는 항목만 동일 그래프·비교표에 나타난다. 초기 지문이 없거나 다르면 조건 미확인으로 표시한다.

Windows 모니터에서 직접 rclpy를 사용할 수 없더라도 원격 PC의 ROS2가 신호를 기록하고 MCAP을 SSH로 가져오는 경로를 사용할 수 있다. 이는 관절을 Windows에서 실시간 DDS로 직접 수신했다는 뜻이 아니다. 그래프 비교는 회수 완료된 기록을 대상으로 하며 진행 상태만 SSH로 갱신한다. 이미 ROS2로 직접 수집하는 기존 백그라운드 기능은 유지한다.

## 원격 모듈의 실제 동작

네트워크 상에 새로운 HTTP 서버를 열지 않는다. 모니터의 기존 127.0.0.1 내장 서비스가 SSH 클라이언트를 호출한다. 서버 컴퓨터의 SSH 서비스와 인증은 별도 필요하다. 고정 bootstrap이 패키지에 포함된 신뢰 코드와 JSON 요청을 stdin으로 전달한다. GUI의 문자열을 시스템 명령으로 실행하지 않는다.

- 허용 동작: 환경 확인, 관절 설정 조회, 기존 셀 실행, 본 실험 중단, 본 실험 MCAP 회수.
- 실행 파일은 원격 `~/.local/state/cn7_remote_experiments/<실험 ID>/` 아래에 둔다. 원본 저장소에 배포 코드를 덮어쓰지 않는다.
- 기존 `run_headless.py`를 기존 Isaac Python 환경에서 실행한다. 그래프만 별도 scene 디렉터리에서 다시 만들어 도메인 101을 반영한다. 원본 USD·생성 그래프를 덮어쓰지 않는다. 카메라가 필요한 경우 원래 렌더링 경로를 유지한다.
- 첫 범위는 기존 **AMR plan 모드**와 기존 `cell_sequencer.sh`다. ros 모드의 별도 mission 실행기는 확인되지 않아 지원한다고 가정하지 않고 거부한다. 로봇 4대와 기존 셀은 그대로 로드하되 변경 대상만 로봇 1대·관절 1개다. 새 공정 순서를 만들지 않는다.
- 실행은 기존 시퀀서를 같은 도메인에서 함께 띄우고, 기존 `CN7_AUTO_RELEASE=none` 모드를 사용한다. 관절 동작은 기존 제어기가 결정한다. Headless 진입점만 켜서는 로봇 작업 명령이 나오지 않는 점을 반영했다.
- 최신 CellPlant.build는 secrets.randbits(31)로 매번 배치를 바꾼다. 요청한 시드를 적용하기 위해 해당 한 식만 실험 프로세스 내 AST에서 교체하고 원본 파일은 저장하지 않는다. 원래 식을 확인할 수 없으면 실행하지 않는다. 기존 배출구 결함 시드 환경변수도 동일 시드로 설정한다.
- CellPlant.bind 뒤의 실제 tensor view에서 읽고 적용한다. ScriptNode가 모듈을 다시 읽는 구조를 고려해 import hook으로 실험 프로세스에만 어댑터를 연결한다. 다른 팀원의 제어 파일·모델·기존 ROS2 계약은 수정하지 않는다.
- 매번 새 프로세스를 실행한다. 시드, 실제 초기 관절 상태, 읽은 기준 파라미터, 원본 주요 레이어 해시, Git 버전·작업 변경, 설정·환경 지문을 기록한다. 기준 조회와 다르면 실행을 거부한다. 이는 가능한 초기 조건을 확인하는 절차이며 GPU/접촉 해석의 완전한 결정성을 보장하지 않는다.
- 실험 종료·중단 시 본 작업의 Isaac/rosbag2/기존 시퀀서 프로세스 그룹만 종료한다. 변경값은 PhysX 런타임 소멸로 폐기하며 원본 주요 USD 해시를 정상 종료 시 재검사한다. 프로세스 밖의 원본 설정에 변경값을 저장하지 않는다.
- 원격 파일·메타데이터는 유지한다. 400 sim초 및 40분 wall 제한은 초기 구현의 실행 정책이며 물리 모델의 한계가 아니다. 초기화/실행 단계를 알 수 있는 만큼만 표시하고 가짜 진행률을 만들지 않는다.

## 동시 실행·도메인 주의

사용자의 기존 지정에 따라 실험은 ROS_DOMAIN_ID와 CN7_ROS_DOMAIN을 **101**로 맞춘다. 조사한 Git 그래프의 기본값은 102이고 운영 collector·일부 모니터 기본값은 177이어서 환경변수 하나만 바꾸고 기존 생성 그래프를 그대로 읽으면 일치하지 않을 수 있다. 그래서 실험용 그래프만 별도 생성한다. 관리자 모니터의 도메인 설정을 몰래 바꾸지 않는다.

같은 계정의 기존 Isaac 프로세스, SSH 실험 잠금, 도메인 101의 /clock 발행자를 확인하고 충돌 시 거부한다. 이 검사는 분산 환경 전체를 예약하는 잠금이 아니므로 다른 PC가 뒤늦게 같은 도메인에 시뮬레이션을 띄우지 않도록 팀의 실험 시간을 맞춰야 한다. 관절 상태·피드백·작업 명령 토픽 이름과 메시지 타입은 그대로다.

## 소스 변경과 테스트

새 코드: `cn7_monitor/remote_isaac/{client,agent,adapter}.py`, `actuator_web/static/remote_experiments.js`. 기존 수정은 서버 라우팅·개발자 메뉴·스타일·ActuatorPage 수명 관리와 패키지 내부 문서에 한정한다. 관리자의 ui.py, ros_bridge.py, 기존 중앙 제어기·시퀀서·Isaac 모델 파일은 변경하지 않았다.

실제 환경에서는 먼저 SSH 확인 → 설정 조회만 → 기준 1회 → 같은 시드 변경 1회 → 적용값 재조회·원본 해시·MCAP·작업 결과를 확인한다. 이후에만 다른 로봇·관절로 확대한다. SSH만 연결되거나 GUI가 뜬 상태를 전체 시뮬레이션 연동 완료로 보고하지 않는다.

공식 API 참고: [SimulationApp 5.1](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.simulation_app/docs/index.html), [PhysX tensor API](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/107.3/extensions/runtime/source/omni.physics.tensors/docs/api/python.html). 설치 버전에서 API 존재·실제 적용을 확인해야 한다.
