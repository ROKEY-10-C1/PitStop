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
