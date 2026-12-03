# 녹화·재생 (replay)

레일 셀(omnigraph) 시뮬레이션을 물리 결과 그대로 기록해 두었다가 **실제 시간(1.0배)** 으로 다시 보는 기록 파일을 둔다.
시뮬레이션은 정밀 조립 검증용이라 실시간보다 느리다(실시간 0.15–0.35배, [성능 기록](../troubleshooting/performance.md)).

## 녹화

```bash
# 터미널 1: 녹화하며 시뮬레이션 → 공정 끝(충전 칸 주차)에 이 폴더에 <날짜-시각>.npz로 저장하고 바로 실시간 재생(반복)
CN7_RECORD=1 CN7_ROS_DOMAIN=102 ./omnigraph/run.sh --build --gui --play
# 터미널 2: AMR 노드, 시퀀서, 주문 실행
CN7_ROS_DOMAIN=102 ./amr_nav/run_cycle.sh --nodes-only
```

## 저장된 파일 재생

```bash
CN7_ROS_DOMAIN=102 ./omnigraph/run.sh --build --gui --play --replay-file docs/replay/<파일>.npz
```

- 장면을 열고 설비(물리 차·로봇)가 만들어지면 물리를 멈추고 파일을 재생한다. 시퀀서는 필요 없다.
- 녹화 때와 같은 구성(`CN7_TWO_AMR` 등)으로 빌드해야 같은 물체가 있다. 파일의 `meta`에 녹화 때 `CN7_*`·`MOUNT_*` 환경값이 있다.
- 장착 센서 창('Wrist RGB', 'Laser')과 글자 수치, 센서 외형·레이저 빔도 기록·재생한다(2026-12-01부터, 그 전 파일은 창 없음).
- 새 녹화부터는 체결 창(`Fasten D455 L/R`)의 판정 프레임과 스터드 끝점도 재생한다. 12/1 기존 녹화에는 체결 판정 프레임이 없다.
- 녹화·재생에는 차량 왼쪽 앞에서 전륜을 보는 카메라와 작업 중인 장착·체결 센서 창을 사용한다. 켜진 창은 오른쪽 아래 모서리부터 채운다. GUI에서 같은 구도를 미리 보려면 `--capture-view`, 편집 패널을 보려면 `--no-capture-view`를 쓴다.
- `CN7_REPLAY_SPEED=2.0`: 2배속. 재생 중 Play/Stop을 누르면 재생을 끝내고 장면을 되돌린다.

## 단계 소요시간

실행 중 ROS2 수집기가 명령과 완료·실패 응답을 짝지어 PostgreSQL `step_results`에 `start_s`와 `duration_s`를 기록한다. 장착은 각 명령(`pick`, `align`, `insert` 등), 체결은 `tighten`과 `reload`가 단위다. 체결 명령을 먼저 받아 두는 경우 장착·캐리지 대기시간이 `duration_s`에 포함된다. `APPROACH`, `ENGAGE` 같은 체결 내부 상태는 `CN7_FASTEN_LOG=<JSONL 경로>`를 지정하면 전환 시각을 남긴다. NPZ의 `t`는 재생 프레임의 시각이며 단계별 소요시간은 수집기에서 조회한다.

## 파일 내용 (`omnigraph/replay.py save/load`)

| 키 | 내용 |
|---|---|
| `t` | 시뮬 시각(N, 30 Hz) |
| `paths`, `mats` | 강체·관절 링크(PhysX 자세)와 AMR·차(USD)의 경로, World 행렬(N, P, 4, 4, 없으면 NaN) |
| `vpaths`, `vis` | 공정 중 숨기고 보이는 prim(바퀴·차·바퀴 사본), 1 보임 / 0 숨김 / 255 없음 |
| `meta` | 녹화 설정(JSON) |
| `ui` | 센서 창 상태, 텍스트 및 체결 판정 프레임(JPEG, 중복 저장 생략) |

녹화 파일(10–20 MB)은 기본으로 git에 올리지 않는다(`.gitignore`). 공유할 것은 `git add -f`로 올린다.
