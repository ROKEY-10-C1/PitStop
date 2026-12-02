# 실시간 비전 ALIGN 데모

저장소 루트에서 수업용 Bash 별칭으로 Isaac Sim GUI를 실행한다. 기본 추적 대상은 허브다.

```bash
isaac_python -B vision_alignment_demo/main.py
```

휠 모드로 시작하려면 `--mode wheel`을 붙인다. Isaac Sim에서 NVIDIA GPU로 RGB·Depth를 렌더링한다.

## 촬영

1. `Vision ALIGN` 패널에서 **Track hub** 또는 **Track wheel**을 선택한다. 선택한 대상이 Stage에서 선택되고 화면에 표시된다. 두 대상은 각자 마지막으로 편집한 위치와 회전을 유지한다.
2. 뷰포트의 이동·회전 기즈모로 `/World/HubAssembly` 또는 `/World/TireAssembly`를 조작한다. 로컬 Z축을 중심으로 돌리면 오각형 위상이 바뀐다. 기울이거나 이동하면 로봇이 법선과 중심을 함께 추종한다.
3. RGB의 녹색 점은 검출점, 노란 오각형은 PCD 정합이다. 파란 십자는 영상의 광학 중심이고 흰 십자는 추정 중심이다. 패널에 추정 중심의 World XYZ, 오각형 프레임의 RPY, 중심·법선·위상 오차, 렌즈 관측 거리와 처리 FPS가 표시된다.

두 대상은 기존 시각 자산으로 만든 Xform이다. 각각의 피벗은 원본 허브와 휠의 회전축 중심을 사용한다. 허브 모드는 스터드 끝면, 휠 모드는 앞면 너트 시트 입구를 추적한다. D455는 기존 체결 장착 자세를 사용한다. 카메라 광학축은 검출 중심을 통과하고 대상 면에 수직으로 향하며, 렌즈와 검출 중심 사이의 목표 거리는 260 mm다. **Optical center**는 카메라 광학축과 검출 중심 사이의 횡방향 거리다. 손목의 D455와 소켓 축은 장착 오프셋만큼 떨어져 있다.

컬러와 깊이를 같은 렌더 프레임에서 읽고 촬영 시점 관절각의 FK와 손목 카메라 외부 파라미터로 World 좌표를 복원한다. 72° 대칭 후보의 IK를 현재 관절각 기준으로 비교하며 Drive에 보간한 관절 목표를 기록한다. 화면에 오각형 전체가 들어오도록 대상을 천천히 움직인다. **Hold**가 나타나면 카메라 시야 또는 로봇 도달 범위 안으로 대상을 되돌린다. 검출과 IK가 복구되면 추종이 재개된다. 데모는 관측 거리에서 정렬한다.

장면과 동작 설정은 [settings.py](settings.py)에 있다.

## 허브 경로 녹화와 재생

```bash
isaac_python -B vision_alignment_demo/main.py --resolution 640 480
```

Isaac Sim에서 Play를 누르고 **Record 15s**를 선택한다. 허브가 기준 위치로 돌아가고 카메라가 안정화되면 카운트다운이 시작된다. 뷰포트 기즈모에서 허브를 이동·기울임·회전하고 일부 구간에서는 정지 상태를 유지한다. 녹화 중 카메라 관절 목표는 고정되고 검출 화면은 갱신된다. 시간은 시뮬레이션 기준이며 Pause 중에는 흐르지 않는다. 저장 후 Follow가 재개된다.

실행마다 `~/cn7-vision-recordings/hub-*/` 아래 새 폴더를 사용한다. 터미널의 `VISION_RECORDING` 줄에 매니페스트 경로가 나온다. `recording.json`에는 초기 카메라 자세, 허브 경로, 5 Hz 프레임 목록과 카메라 자세·스터드 좌표가 들어간다. `frame-*.npz`에는 원본 RGB와 미터 단위 float32 Depth가 들어간다. 프레임 누락은 목록에서 확인한다. 출력 루트는 `--output`으로 바꿀 수 있다.

```bash
isaac_python -B vision_alignment_demo/main.py --resolution 640 480 \
  --replay /path/to/recording.json
```

재생은 허브 경로를 시간순으로 장면에 적용하고 RGB-D를 다시 렌더링해 새 폴더에 저장한다. 정식 해상도에서 렌더링하려면 `--resolution 960 720`을 지정한다.

## 비전 버전 비교

녹화한 허브 경로의 RGB-D로 스터드 비전의 역대 버전을 오프라인에서 비교한다. Isaac Sim은 필요 없다.

```bash
python3 -B vision_alignment_demo/version_benchmark.py \
  --recordings ~/cn7-vision-recordings/hub-*/recording.json
```

v1(`bece5eb`)~v3(`3c3f334`, 현재 `wheel_fasten_sim/pose_estimator.py`와 같은 알고리즘)은 해당 커밋의 `visual_pose_sim/` 원본을 Git에서 꺼내 별도 프로세스로 실행한다. v4는 v3 위에 체결 실행의 5프레임 중 3프레임 합의를 시간 창으로 적용하고, v5~v7은 이 데모의 `estimate_hub`(깊이 대체 경로), 예측 추적, `TargetFilter` 출력이다. 체결 실행의 중앙 보정 재관측은 로봇 이동이 필요해 포함하지 않는다.

정답은 각 프레임의 `hub_world`와 허브 자산의 스터드 배치(PCD 114.3 mm, 스터드 끝 z 76 mm, 0번 스터드 +X)로 계산한다. 매니페스트의 `studs_world_m`은 다섯 점이 모두 중심과 같아 쓰지 않는다. 성공은 체결 허용 오차(스터드 최대 오차 0.7 mm, 축·위상 0.5°)를 모두 만족한 출력이다. `성공(±1)`은 렌더와 허브 기록이 30 Hz 한 샘플 어긋나는 경우를 허용한 민감도 지표다. 결과는 `~/cn7-vision-recordings/benchmarks/versions-*/`의 `report.md`, `summary.json`, 프레임별 `frames.csv`에 저장한다. 정식 해상도 비교는 `--replay`로 960×720 녹화를 만든 뒤 그 매니페스트를 넘긴다.

2026-12-02 실행(640×480 원본 4개 253프레임, 960×720 재렌더 3개 225프레임)에서 v1~v4는 이 데모 장면의 허브 영상에서 스터드 끝면 후보를 5개 찾지 못해 출력이 거의 없다(후보가 깊이·직경 검사에서 탈락). 휠 없는 허브에서는 스터드 끝면과 뒤 플랜지의 밝기가 거의 같아 RGB 윤곽이 생기지 않기 때문이다. 같은 자세를 휠 장착으로 다시 렌더하면 v2·v3도 스터드 5개를 찾는다(아래 한 자세 확인). v5·v6은 960×720에서 성공률 97.3%(정지 100%), 스터드 최대 오차 중앙 0.10 mm·p95 0.62 mm다. v6은 기본 추정기가 실패해 깊이 대체 경로로 넘어가므로 예측을 써도 v5와 같다. v7은 `TargetFilter`의 급변 보류와 평활 때문에 이동 중 출력률이 낮다.

## 한 자세 확인과 휠 장착 렌더

`--mount-wheel`을 붙이면 휠을 가조립 위치(허브 좌표 z 0.3 mm, 회전 없음, `wheel_fasten_compact.usda` 기준)로 허브 아래에 복사해 허브와 함께 움직인다. 체결 단계(FASTEN_MODE)의 관측 조건이다. 녹화 매니페스트에 `wheel_on_hub`가 기록된다.

```bash
python3 -B vision_alignment_demo/frame_check.py [--source recording.json --frame 0]
```

녹화의 한 허브 자세를 960×720에서 1초(5프레임) 정지 재생으로 휠 없음·휠 장착 두 번 렌더하고 각각 `version_benchmark.py`를 실행한다. 결과는 `~/cn7-vision-recordings/frame-check/<시각>/`의 `report.md`, `bare.png`, `wheel.png`다. v4는 FULL 프레임 3개가 모여야 출력하므로 5프레임 중 최대 60%다.

2026-12-02 확인(`hub-kbml3gy6` 프레임 0, 정면 정지): 휠 장착 시 v2·v3 출력·성공 100%(스터드 최대 오차 중앙 0.31·0.04 mm), v4 60%(합의 대기 2프레임 제외 전부), v5~v7 100%(0.04 mm). v1은 휠 장착에서도 0%다. 휠 없음은 v1~v4 0%, v5~v7 100%다.

## 표준 경로 비교

손 녹화 대신 같은 허브 경로로 모든 버전을 채점한다. `standard_path.py`는 녹화의 정면 허브 자세에서 시작해 스터드 중심을 기준으로 움직이는 20초 경로를 만든다. 정지(정면·횡이동 10 mm·기울임 3°·위상 6°·복합), 느림(10 mm/s, 2°/s), 빠름(복합 이동 75 mm/s·101°/s, 1 Hz 흔들림 63 mm/s·64°/s, 복귀) 12구간이고 구간 이름은 재생 녹화의 `segments`에 남는다.

```bash
python3 -B vision_alignment_demo/standard_path.py
isaac_python -B vision_alignment_demo/main.py --resolution 960 720 --mount-wheel \
  --output ~/cn7-vision-recordings/standard/wheel --replay ~/cn7-vision-recordings/standard-path.json
python3 -B vision_alignment_demo/version_benchmark.py \
  --recordings ~/cn7-vision-recordings/standard/wheel/hub-*/recording.json --output ~/cn7-vision-recordings/standard/wheel
```

보고서에 구간 종류와 구간별 성공률이 추가된다. 녹화의 `studs_world_m`은 이제 허브 자세와 스터드 배치로 계산한 다섯 점이다.

2026-12-02 결과(960×720, 100프레임, 휠 장착): v1 0%, v2 100%(스터드 최대 오차 중앙 0.36·p95 0.48 mm), v3·v5 100%(0.06·0.12 mm), v6 99%(빠른 흔들림 1프레임 실패), v4 54%, v7 80%다. v4는 5프레임 창에서 일치하는 과거 정지 프레임으로 출력해, 움직이기 시작한 뒤 이동량만큼 늦은 자세(최대 51.7 mm)를 낸다. v7은 급변 보류와 평활로 빠른 구간 성공 8%다. 휠 없음에서는 v1~v4 0%, v5·v6 100%다.
