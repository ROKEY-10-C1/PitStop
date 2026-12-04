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
| `common/` | Isaac 밖 프로세스도 쓰는 공용 코드(셀 배치·AMR 경로·장착 비전 계산·경로 상수 `paths.py`) |
| `services/` | Isaac 밖 서비스: AMR(Nav2·mission), 판별·비전, collector, 관제 |
| [`setup.sh`](setup.sh), [`docs/ENV_SETUP.md`](docs/ENV_SETUP.md) | 새 PC 설정·점검과 명령 모음, [`docs/env/`](docs/env/)는 ROS 통신·셸 설정 예시 |

초기 체결 시험과 이전 비전 관측 시험은 [Git 커밋 `b5e5e373`](https://github.com/ROKEY-10-C1/cn7-map/tree/b5e5e373)의 `map_fasten/` 및 `visual_pose_sim/`에서 재현할 수 있다.

## 처음 설정 (새 PC)

git에는 코드와 대부분의 USD 자산이 있지만, **시스템 설치(Ubuntu·드라이버·ROS 2·Isaac Sim)와 git에 없는 파일(장착 로봇 USD, ROS 통신 설정, Python 가상환경)은 PC마다 준비**해야 한다. 자세한 버전 표·PC 역할별 설명·문제 해결은 [환경 설정과 명령 모음](docs/ENV_SETUP.md).

**1. 시스템 설치 (한 번, 검증한 버전)**

| 항목 | 버전 | 비고 |
|---|---|---|
| Ubuntu | 24.04 LTS | |
| NVIDIA 드라이버 | 580 이상 (CUDA 12.8 이상) | Isaac Sim·판별 torch(cu128) |
| ROS 2 | Jazzy (desktop) + Nav2 | [docs.ros.org](https://docs.ros.org/en/jazzy/Installation.html) 절차 |
| Isaac Sim | **5.1.0** | `~/isaacsim`에 풀거나 `ISAAC_SIM=<경로>` 지정 |

**2. 저장소 받기와 설정**

```bash
git clone https://github.com/ROKEY-10-C1/cn7-map && cd cn7-map

bash setup.sh apt                          # 빠진 apt 패키지(venv·colcon·Qt·Nav2) 설치(sudo)
cat docs/env/bashrc_cn7.sh >> ~/.bashrc    # ROS·Isaac 셸 설정. ROS_DOMAIN_ID를 PC 번호로 고친 뒤 새 터미널
bash setup.sh                              # 자산 받기 → ROS 통신 설정 → venvs/app → venvs/judge → 점검
bash setup.sh check                        # 빠진 것만 다시 점검(설치하지 않음)
```

`bash setup.sh`가 하는 일(단계별로 `bash setup.sh assets|ros|app|judge`도 된다):

| 단계 | 만드는 것 | 왜 |
|---|---|---|
| `assets` | `isaac/data/mount/assets/rs080n/` 장착 로봇 RS080N USD | NVIDIA Isaac Sim 자산 조건 때문에 공개 저장소에 넣지 않고 NVIDIA 공개 주소에서 받는다 |
| `ros` | `~/.ros/fastdds_whitelist.xml` | 팀 PC 유선 IP(10.10.0.1~4)만 쓰는 ROS 통신 설정. 새 PC IP가 다르면 모든 PC의 이 파일에 더한다 |
| `app` | `venvs/app` | 관제·collector·맵 도구·시험(pytest) |
| `judge` | `venvs/judge` | 타이어 판별·장착/체결 비전 서비스(torch, 수 GB) |

- 가상환경은 PC마다 새로 만든다(git 제외, 폴더째 복사하면 깨진다). 통합 셀(`isaac/run.sh`)은 venv 없이 Isaac 내장 Python과 시스템 ROS로 돈다.
- 관제 PC는 `.env`(`CELL_DB_URL`)와 pm2가 더 필요하고, 판별 patchcore 모델은 쓰는 PC만 따로 복사한다([ENV_SETUP](docs/ENV_SETUP.md)).
- 통합 셀 장면(`isaac/scene/cell_*.usda`)은 첫 `isaac/run.sh --build`가 만든다. 첫 실행은 셰이더 캐시 때문에 몇 분 걸린다.

**3. 설치 확인**

```bash
source /opt/ros/jazzy/setup.bash
venvs/app/bin/python -m pytest -q common/tests isaac/tests services/amr/tests   # 폴더별로 돌린다
```

## Isaac Sim 실행

저장소 루트에서 실행한다. Isaac Sim 위치는 `ISAAC_SIM`(기본 `~/isaacsim`) 하나로 읽는다.

```bash
# 통합 셀(장착·체결·AMR): Isaac 내장 ROS
./isaac/run.sh --build --gui --play
# 다른 터미널(시스템 ROS): 지도·mission·셀 시퀀서
services/amr/run_cycle.sh --nodes-only
```

녹화·재생·영상(mp4) 만들기: [환경 설정 2-1절](docs/ENV_SETUP.md#2-1-녹화재생영상-isaac-pc), [녹화·재생](docs/replay/README.md).

## 커밋 메시지

사람과 LLM 모두 **영어 접두사 뒤에 무엇을 바꿨는지 설명하는 한국어 문장**을 쓴다. 서로 다른 목적의 변경은 커밋을 나누고, 커밋 전에 스테이징된 파일을 확인한다.

| 접두사 | 사용 시점 | 예시 |
|---|---|---|
| `feat:` | 기능이나 시험 진입점을 추가할 때 | `feat: RS080N 기반 너트 체결 시험을 추가한다` |
| `docs:` | 실행 안내, 설계 자료, 작업 규칙을 정리할 때 | `docs: 조립 셀 구조와 커밋 규칙을 정리한다` |
| `fix:` | 기존 동작의 결함을 수정할 때 | `fix: 체결기 접근 중 차체와의 간섭을 줄인다` |

LLM 작업을 시작할 때 저장소 루트의 [AGENTS.md](AGENTS.md)를 읽도록 안내한다. 작업을 맡길 때는 변경할 폴더와 완료 기준을 함께 적는다.
