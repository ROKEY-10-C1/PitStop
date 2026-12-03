# CN7 휠 조립 셀

Isaac Sim에서 CN7 차체 이송, 휠 장착, 너트 체결을 개발하고 검증하는 저장소다. 장착·체결·AMR은 통합 셀(`isaac/run.sh`)에서 검증한다.

## 프로젝트 구조

| 경로 | 역할 |
|---|---|
| [`isaac/data/mount/`](isaac/data/mount/README.md) | 장착 데이터(티칭·설정)와 장착 자산. 제어 코드는 `isaac/cell_runtime/mount/` |
| [`isaac/data/fasten/`](isaac/data/fasten/README.md) | 너트 체결 자산(RS080N)과 체결 실행 안내. 체결 제어 코드는 `isaac/cell_runtime/fasten/` |
| [`isaac/scene_build/`](isaac/scene_build/README.md) | 전체 조립 셀 생성 코드와 데이터(Isaac 전용 제어 코드는 `isaac/cell_runtime/`, Isaac 밖에서도 쓰는 코드는 `common/`) |
| [`isaac/scene_build/HANDOVER.md`](isaac/scene_build/HANDOVER.md) | 장착 완료 휠의 허브 기준 상태, 스터드 데이터와 체결기 설계 사양 |
| [`isaac/scene/`](isaac/scene/README.md) | 전체 조립 셀의 USD 시작 장면과 공장·재질·주문별 레이어 |
| [`isaac/assets/`](isaac/assets/README.md) | 차체, 휠, AMR, 카메라 공용 USD 모델 (RS080N은 `isaac/data/fasten/assets/`) |
| [`docs/`](docs/PROGRESS.md) | 공정 검증 기록과 참고 이미지 |
| [`docs/EVIDENCE_STATUS.md`](docs/EVIDENCE_STATUS.md) | 체결 발표용 로그, 정량 지표, 사진과 실행 메타데이터 위치 |
| [`docs/RUNTIME_STRATEGY.md`](docs/RUNTIME_STRATEGY.md) | 시스템 아키텍처, 실행 모드, ROS2·데이터 수집 구조 |

초기 체결 시험과 이전 비전 관측 시험은 [Git 커밋 `b5e5e373`](https://github.com/ROKEY-10-C1/cn7-map/tree/b5e5e373)의 `map_fasten/` 및 `visual_pose_sim/`에서 재현할 수 있다.

## Isaac Sim 실행

저장소 루트에서 실행한다. Isaac Sim 설치 경로가 다르면 해당 설치의 `python.sh`를 사용한다.

```bash
# 통합 셀(장착·체결·AMR): Isaac 내장 ROS
./isaac/run.sh --build --gui --play
# 다른 터미널(시스템 ROS): 지도·mission·셀 시퀀서
services/amr/run_cycle.sh --nodes-only
```

## 커밋 메시지

사람과 LLM 모두 **영어 접두사 뒤에 무엇을 바꿨는지 설명하는 한국어 문장**을 쓴다. 서로 다른 목적의 변경은 커밋을 나누고, 커밋 전에 스테이징된 파일을 확인한다.

| 접두사 | 사용 시점 | 예시 |
|---|---|---|
| `feat:` | 기능이나 시험 진입점을 추가할 때 | `feat: RS080N 기반 너트 체결 시험을 추가한다` |
| `docs:` | 실행 안내, 설계 자료, 작업 규칙을 정리할 때 | `docs: 조립 셀 구조와 커밋 규칙을 정리한다` |
| `fix:` | 기존 동작의 결함을 수정할 때 | `fix: 체결기 접근 중 차체와의 간섭을 줄인다` |

LLM 작업을 시작할 때 저장소 루트의 [AGENTS.md](AGENTS.md)를 읽도록 안내한다. 작업을 맡길 때는 변경할 폴더와 완료 기준을 함께 적는다.
