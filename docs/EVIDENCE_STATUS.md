# 체결 발표 근거 자료

> 2026-12-04: Isaac PC(IsaacSim04)의 git 밖 옛 폴더(`wheel_mount_sim/`, `wheel_fasten_sim/`, `wheel_cell/` 등)는 `~/cn7_archive/map_old_20261204/` 아래로 옮겼다. 아래 옛 경로는 그 폴더 기준으로 찾는다.

## 나중에 다시 찾는 경로

- 이 PC의 전체 원본 경로는 `/home/rokey/cobot3_ws/map/wheel_fasten_sim/benchmark_results/presentation_evidence/raw/`다. 표의 경로는 `raw/` 기준이다.
- 같은 상위 폴더의 발표용 ZIP(`wheel_fasten_sim/benchmark_results/presentation_evidence/CN7_체결_발표_근거자료.zip`, 저장소에 없음)은 공유본이다. 전체 RGB-D 프레임과 일부 대형 NPZ는 `raw/`에 있다. 전체 원본과 ZIP은 Git에 포함되지 않는 이 PC의 산출물이다.
- 원본 위치와 해시를 찾을 때는 FILE_INDEX.jsonl(`wheel_fasten_sim/benchmark_results/presentation_evidence/FILE_INDEX.jsonl`, 저장소에 없음)의 `path`, `source`, `sha256`을 확인한다. 실행 조건은 RUN_INDEX.jsonl(`wheel_fasten_sim/benchmark_results/presentation_evidence/RUN_INDEX.jsonl`, 저장소에 없음)의 `commit`, `config`, `seed`, `conditions`, `result`에서 찾는다. `null`이면 해당 실행의 `meta.json`, `manifest.json`, `*.out`, `isaac.log` 순으로 확인한다.

| 찾을 지표 또는 자료 | 회수본 위치 | 확인할 열·항목 |
| --- | --- | --- |
| 발표 대응표, 7부 리포트, PPT 원본 | `00_references/` | `00_PPT_대응표_및_검증_보완.md`, 리포트 ZIP, 발표 PPTX |
| 스핀들 RPM·감속 게인, 결합 수, 이탈, 단계 시간, 안착·진입 오차 | `01_offline_fasten/spindle_benchmark_results/<실행>/` | `trials.csv`, `trials.jsonl`, `manifest.json`. `rpm`, `decel_gain`, `status`, `quality_pass`, `attached_nuts`, `nut_drift_mm`, `time_*_s`, `entry_max_position_mm`, `seat_max_position_mm` |
| 체결 반복 시험, TCP 경로·축 오차, 시험 조건 | `01_offline_fasten/benchmark_results/<실행>/` | `trials.csv`, `trials.jsonl`, `manifest.json`. `scenario`, `repetition`, `tcp_path_mm`, `entry_axis_deg`, `seat_axis_deg`, `sim_time_s` |
| 관절 게인과 스텝 응답, 좌우 정렬·안착, 코너별 성공·실패 | `02_fasten_bench/20261202-16*-trace*/`와 `02_fasten_bench/*fasten*/`, `02_fasten_bench/*final-main/` | `step_trace_1.npz`의 `trace`, `columns`, `joints`, `sides`. `runs.jsonl`의 `seed`, `gain_profile`, `gains_physx`, `corners.*.{states,result,entry,seat,tracking,tighten_s}`. 실행 설정·커밋은 같은 폴더의 `meta.json` |
| v1–v7 표준 경로 비전 오차·검출·처리 시간 | `03_vision/recordings/standard/wheel/versions-20261202-103402/frames.csv`, `03_vision/recordings/standard/bare/versions-20261202-103420/frames.csv` | `version`, `segment_kind`, `frame_id`, `center_mm`, `stud_mm`, `axis_deg`, `phase_deg`, `detected`, `output`, `success`, `time_ms`. `success`는 프레임 판정 |
| RGB-D 원본, 카메라 파라미터, 허브 참값 | `03_vision/recordings/standard/{wheel,bare}/hub-*/` | `frame-*.npz`의 `rgb`, `depth_m`. `recording.json`의 `intrinsics`, `hub_trajectory`. 캡처는 `03_vision/recordings/frame-check/20261202-102820/{wheel,bare}.png` |
| 비전 합의·재관측, 깊이 재검출 전후, 실패 프레임 | `02_fasten_bench/*vision-ab/{baseline,recovery}/`, `02_fasten_bench/*hub-lock-vision/`, `03_vision/live_fail/` | `runs.jsonl`의 `corners.*.{frames,vision_trace,result,message}`, `vision_fail/*.npz`, `vision_recovered/*.npz`, `meta.json`, `isaac.log` |
| 고정 캐리지 자세 후보의 시간·관절 이동량·간격 | `04_fixed_carriage/` | `experiment_results.csv`의 `id`, `repeat`, `success`, `sim_s`, `joint_travel_deg`, `seat_error_mm`, `min_lane_clearance_mm`, `phase_s`. 후보 설정은 `checkpoint.jsonl`, `search_plan.json`, `optimized_config.json` |
| 통합 셀 4륜 체결·재장전, 공정 결과 및 AGV 경로 | `05_integrated/amr_logs/dockfix_2.out`와 `05_integrated/amr_logs/dockfix_2/` | stdout의 `RESULT`에서 `end`, `sim_s`, `wall_s`, `wheels`, `fasten`. `isaac.log`에서 설비 시드, `seat_error_mm`, `attached_nuts`, `nut_drift_mm`, `loaded_nuts`. `lane_trace.jsonl`, `sequencer.log`, `task.log`, `mission.log`, `nav2.log` |
| 이전 통합 시험 로그·화면과 리플레이 | `05_integrated/{archives,home_logs,rail,plant,tmp}/`, `06_media/`, `07_recovered_tmp/` | 이전 stdout·ROS 로그·plant 이벤트, 셀 캡처 PNG/GIF, 녹화 WEBM과 리플레이 NPZ·SQLite |

### 수집 전 원본과 이후 실행 로그

- 체결 반복 시험의 신규 결과는 `wheel_fasten_sim/bench/results/`에 남긴다. 이전 체결 시험 저장소와 결과는 `/home/rokey/cn7_fasten_archive/cn7_fasten_bench/`에 보관했다(마지막 커밋 `e191370`, 로컬 미추적 결과 포함). RGB-D `/home/rokey/cn7-vision-recordings/`, 비전 실패 `isaac/output/vision_fail/`(예전 `~/cn7_vision_fail/`), 고정 캐리지 `/home/rokey/cn7_opt/wheel_fasten_sim/optimization/results/`.
- AGV 및 통합 로그 `isaac/output/cycle_logs/`(12/04에 `~/cn7_amr_logs/`에서 옮김). 새 사이클은 `services/amr/run_cycle.sh`가 `CN7_AMR_LOG` 또는 기본 `isaac/output/cycle_logs/cycle_<시각>/`에 남긴다. OmniGraph 설비 이벤트는 `CN7_OUT_DIR/plant/events.jsonl`을 우선 확인한다. 임시 진단은 `/tmp/cn7-*`, ROS2 노드 로그는 `/home/rokey/.ros/log/`에 남을 수 있다.
- 과거 묶음 `/home/rokey/cn7_logs.tar.gz`, `/home/rokey/cn7_amr_logs_1202.tar.gz`, `/home/rokey/rail_runs.tgz`. 각 묶음은 `raw/05_integrated/archives/`에도 있다.
- 중앙 수집기 기록은 [실행·수집 문서](RUNTIME_STRATEGY.md)의 PostgreSQL `runs`, `step_results`, `wheel_results`, `events`를 확인한다. 원본 MCAP 위치는 `recordings.bucket`과 `recordings.object_key`로 찾는다. 중앙 저장소의 실제 보유 파일은 이번 로컬 회수에서 확인하지 않았다.

## 2026-12-02 기존 자료 회수

- 기준 자료는 `/home/rokey/Downloads/CN7_체결파트_리포트_7부.zip`의 `00_PPT_대응표_및_검증_보완.md`와 같은 폴더의 `타이어 교환 및 체결 자동화 시스템.pptx`다. 회수 시 저장소 HEAD는 `730ada2be2fa161428ef5a2b6b8684ad1abe6c83`이다.
- 원본은 presentation_evidence/raw(`wheel_fasten_sim/benchmark_results/presentation_evidence/raw`, 저장소에 없음)에 1,149개를 복사했다. 여기에는 CSV 25개와 NPZ 699개가 포함된다. USD 및 대형 모델 자산은 제외했다. FILE_INDEX.jsonl(`wheel_fasten_sim/benchmark_results/presentation_evidence/FILE_INDEX.jsonl`, 저장소에 없음)에 원본 절대 경로·크기·SHA-256을 남겼다.
- RUN_INDEX.jsonl(`wheel_fasten_sim/benchmark_results/presentation_evidence/RUN_INDEX.jsonl`, 저장소에 없음)에 원본의 커밋·설정·시드·시험 조건·판정을 연결했다. 벤치의 `meta.json`·`runs.jsonl`, 과거 스핀들 벤치의 `manifest.json`·`trials.csv`, 비전의 `recording.json`·`frames.csv`, 통합 셀의 stdout·Isaac 로그가 원본이다. 확인되지 않은 값은 `null`로 표시했다. 기록된 dirty 상태는 보존했다.

| 항목 | 확보한 원본 | 부족한 원본 |
| --- | --- | --- |
| T01 | `01_offline_fasten`의 결합·회전·안착 계측, `05_integrated/amr_logs/dockfix_2`의 바퀴 4개와 너트 20개 결합 로그 | 아래 I01의 실물 계측 |
| T02 | `02_fasten_bench`의 관절 스텝 응답 NPZ, 안착 및 정렬 회별 JSONL, 게인 비교 로그·설정 | 일부 과거 실행의 커밋·설정·시드 |
| T03 | `03_vision/recordings/standard`의 휠 장착·미장착 각 100 RGB-D 프레임, 자세 참값·내부 파라미터·프레임별 CSV, `frame-check`의 카메라 캡처 | 일부 촬영의 실행 커밋·시드 |
| I01 | `01_offline_fasten`의 안착·너트 유지 계측, 통합 4륜 결합 로그, 당시 실패 구현은 Git `48cbf7f`에서 확인 | 당시 물리 실패 원본 로그·캡처, 실물 토크·나사산 접촉·축력 |
| I02 | `04_fixed_carriage`의 16.633→16.200초 후보별 CSV·JSONL·설정, `01_offline_fasten/spindle_benchmark_results`의 RPM/gain별 원본, `dockfix_2.out`의 B 단일 도킹부터 충전 복귀 판정 | 과거 B→C 69.50→46.03초 양쪽 회별 로그와 촬영본. 개선판 구현은 Git `0619568`, 개선 전 전체 버전의 커밋은 미확인 |
| I03 | 표준 경로 v1–v7 프레임별 오차 CSV와 대응 RGB-D NPZ | 일부 프레임 비교 도구의 정확한 실행 커밋 |
| I04 | 합의·재관측·실패 로그와 성공·실패 NPZ, 깊이 재검출 A/B의 `meta.json`·`runs.jsonl` | 일부 과거 실패 촬영의 실행 메타데이터 |

- 과거 B→C 독립 시험, 고정 캐리지 후보 시험, 현재 B 단일 도킹 통합 셀을 구분했다. `dockfix_2.out`은 `route_done`과 4륜 완료를 남겼으며 실행 커밋·설정은 미확인이다. `cea335f`는 고정 캐리지 CSV의 Git 저장 출처다. 비전 CSV의 프레임 판정과 통합 셀의 체결 판정은 각각 원본의 정의를 따른다.
- 공유용 ZIP에는 회별 로그와 CSV·JSONL, 참조 문서, 사진·영상과 소형 NPZ가 있다. `raw/03_vision/recordings/**/frame-*.npz`와 16 MiB 초과 NPZ는 전체 원본 폴더에 있다.
- 이번 회수에서는 기존 로그와 수집 기능으로 필요한 시뮬레이션 기록을 찾았다. 계측·제어 코드 및 파라미터 변경과 재실험은 없었다.

## 2026-12-02 공유 ZIP 정리

- 빈 로그와 내용이 같은 AGV 로그의 여분을 공유본에서 제외했다. 실행별 시드와 촬영 메타데이터는 해당 조건에 남겼다. ZIP 안의 `ZIP_EXCLUDED.jsonl`에 제외 사유와 동일 로그가 있는 경로를 기록했다. `FILE_INDEX.jsonl`과 `RUN_INDEX.jsonl`은 전체 원본의 인덱스다.
- 영상과 자세 기록의 시점 차이가 확인된 초기 640×480 촬영과 그 비교 CSV는 전체 원본에 보관했다. 발표의 비전 정량 비교에는 `raw/03_vision/recordings/standard/`의 휠 장착·미장착 CSV를 사용한다. 검출·체결 실패와 재관측 로그는 공유본에 포함했다.

## 2026-12-02 현재 통합 셀 계측

- 이후 통합 실행의 원본은 `raw/08_current_integrated/<실행>/`에 둔다. `meta.json`에 기준 커밋과 설정, `instrumentation.patch`에 실행 전 계측 변경, `mount-config.json`과 `cell-runtime.json`에 설정 사본을 남긴다.
- `fasten.jsonl`의 `plant`, `job_requested`, `controller_state`, `vision`, `job_result`에서 시드·로봇·코너별 시도·성공/실패를 확인한다. `sim_s`는 설비가 시작한 뒤의 물리 시간이다. `isaac.log`와 `result.json`은 전체 실행의 종료 판정과 함께 확인한다.
- 5축 동시 구동은 `fasten.jsonl`의 `spindle_sample`에서 코너별 `phase_s`, `command_deg_s`, `turns`, `axial_feed_error_mm`를 확인한다. 배열은 스핀들 0–4 순서다. `turns`는 관측 회전량이며 속도 명령은 `command_deg_s`다. `cell_phase`에 B 도킹 시점을 기록하고, `timeline_s`는 전체 실행의 `RESULT.sim_s`와 같은 Isaac 타임라인을 사용한다.
- `20261202-193020-5iVp0x` (`730ada2`, 시드 `1350363886`): AGV는 B 도킹까지 완료했다. `sequencer.log`의 FL 집기 `fail:vision` 이후 출고 대기가 시간 초과됐다. `fasten.jsonl`에는 설비 시드와 체결 로봇의 초기 상태 두 건이 있다. 체결 요청과 Isaac 최종 `RESULT`는 기록되지 않았다.
- `20261202-195834-GHT3eT` (`e67008f`, 같은 시드): 별도 작업 트리에 로컬 RS080N 장착 자산이 없어 설비 생성 중 종료됐다. 실패 원인과 초기 기록은 해당 실행 폴더의 `result.json`, `isaac.log`, `fasten.jsonl`에 있다.
- `20261202-204451-rcdOXt` (`f14ee3c`, 같은 시드): 새 `bring` 요청이 기존 `discharge` 시간 초과 상태 때문에 거절됐다. `task.log`에 거절 사유, `fasten.jsonl`에 초기 상태와 체결 요청 두 건만 기록됐다.
- `20261202-210349-uR90Qd` (`f14ee3c` + 계측 패치, 시드 `1350363886`, ROS 도메인 197): 4륜 체결과 좌우 재장전 모두 `done`. `fasten.jsonl`에 비전 시도 4건, 스핀들 샘플 540건, 작업 판정 6건을 확보했다. 21:24에 요청에 따라 중단했다(종료 코드 143). 전체 사이클 최종 `RESULT`는 기록되지 않았으므로 전체 복귀 시간의 근거로 사용하지 않는다. `result.json`과 상위 인덱스에 종료 기록을 보관했다.

## 2026-12-03 체결 반복 시험 이전 검증

- 원본 `wheel_fasten_sim/bench/results/20261203-095928-vIQHNW/`. 기준 `2edc105` 작업 트리에서 새 시험 스크립트와 구형 코드 정리 적용 상태로 실행했다. 시드 `1350363886`, 도메인 `199`, D455 로컬 계산, 기본 자산 게인, `--runs 1 --corners all`. `meta.json`에 실행 설정과 생성 장면 해시가 있다.
- `runs.jsonl`의 최종 상태는 `done`이다. `fasten.jsonl`에서 4륜 체결과 좌우 재장전 완료 6건을 확인했다. 완료 시각은 시뮬레이션 48.75초였고, 코너별 참값 기준 최대 안착 오차는 FL 0.0793, FR 0.0980, RL 0.1224, RR 0.1372 mm였다. 시험 전후 통합 셀 생성 파일 세 개의 SHA-256이 일치했다.

## 다음 작업 우선순위

1. B→C 두 조건의 원본 stdout·영상과 물리 체결 실패 기록을 당시 시험 장비의 백업에서 회수한다.
2. 통합 셀 및 과거 벤치의 미확인 커밋·설정·시드를 런처 기록과 대조한다.
3. 실물 토크·나사산 접촉·축력은 별도 실물 계측이 필요한 항목으로 표시한다.
