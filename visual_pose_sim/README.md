# CN7 스터드 포즈 검증

왼쪽 체결 로봇의 손목 D455로 전륜 왼쪽(FL)의 스터드 끝면 다섯 개를 관측한다. Isaac Sim은 센서 데이터와 평가용 기준점을 발행한다. 별도의 ROS 2 Jazzy 프로세스는 비전으로 추정한 World 포즈를 계산하고 OpenCV 창에서 기준값과 비교한다.

## 실행

Isaac Sim 5.1과 내장 Jazzy 브리지(Python 3.11), 시스템 ROS 2 Jazzy(Python 3.12)가 필요하다. 모니터는 시스템 Python의 NumPy, SciPy, GUI 지원 OpenCV, Pillow, Noto Sans CJK 한글 글꼴(`fonts-noto-cjk`), `rclpy`, `sensor_msgs`, `geometry_msgs`, `tf2_ros`, `message_filters`를 사용한다. 아래 명령은 수업 설정이 로드된 새 Bash 터미널 두 개를 기준으로 한다. 두 터미널은 Bash에 설정된 ROS 도메인과 RMW 구현을 그대로 사용한다.

**터미널 1 · Isaac Sim**

```bash
cd /home/rokey/cobot3_ws/map
bash visual_pose_sim/run_sim.sh
```

런처는 기존 장착 시험 런처와 같은 내장 Jazzy 라이브러리를 사용한다. 이 터미널에서는 시스템 Jazzy를 source하지 않는다. Isaac Sim 위치가 다르면 `ISAAC_SIM_ROOT`를 지정한다. 옵션 예시는 `--resolution 848 480 --camera-hz 5 --vehicle-offset 0.10 0 0`이다. 오프셋은 World XYZ 미터 단위이며 실험 시작 전 차량과 AMR을 함께 옮긴다.

**터미널 2 · Vision Monitor**

```bash
cd /home/rokey/cobot3_ws/map
ros_set
/usr/bin/python3 -B visual_pose_sim/vision_monitor.py --mode FASTEN_MODE --vision-hz 5
```

1. Isaac Sim에서 `/World/LeftFastenRobot`을 선택하고 Physics Inspector의 관절 드라이브 목표각을 조절한다. Viewport는 시작 시 **ColorOptics**로 열리고, 기본 차량 위치에서 왼쪽 로봇은 D455 렌즈가 FL 스터드 배열 중심을 약 0.26 m에서 바라보는 관절 자세로 시작한다. 더 가까이 보려면 터미널 1 명령에 `--observation-distance 0.19`를 붙인다. 두 자세는 스터드 영역을 우선하며 휠 전체가 화면에 들어오지 않을 수 있다. 차량 오프셋을 적용하면 Inspector에서 관측 자세를 조절한다. 외부에서 로봇을 보려면 **Cameras → Perspective**로 전환한다.
2. 뷰포트에서 카메라 시점을 선택한 상태로 카메라 이동 도구를 쓰면 실제 Camera Prim이 움직일 수 있다. 관측 거리와 각도는 로봇 관절이나 차량 오프셋으로 조절한다. 차량의 위치는 정지 상태에서 `/World/Live`의 Translate를 조절하거나 `--vehicle-offset`으로 다시 실행한다. 실행 중 개별 차체·휠 Prim을 이동하면 물리 제약과 충돌할 수 있다.
3. Inspector에서 설정한 자세의 프레임을 받으려면 시뮬레이션을 **Play**한다. 정지하거나 영상이 끊기면 모니터는 마지막 RGB-D 영상을 유지하고 **STALE**을 표시한다. **INVALID**이면 실패 사유와 후보 수를 확인한다. 모니터는 `q` 또는 `Esc`로 닫는다.

장면은 144 mm 소형 헤드와 Stop B의 기존 앞바퀴 가조립 상태를 불러온다. 세션 레이어에서 앞바퀴와 허브에 관절을 추가해 초기 상대 자세를 유지한다. 장착·체결 제어기는 만들거나 시작하지 않는다. 초기 관측 자세는 실험 세션에서 로봇 관절 상태와 드라이브 목표에만 적용된다. 카메라는 원래 손목 장착 자세로 로봇과 함께 움직인다. 렌더 종횡비에 맞는 수직 aperture는 세션 레이어에 설정한다.

기존 실행 창에서 Physics Inspector 메뉴가 열리지 않으면 **Window → Extensions**에서 `omni.physx.supportui`를 검색해 활성화한다. 런처로 새로 시작하면 이 확장을 시작 시 활성화한다.

## 모델과 기준 프레임

카메라 Prim은 `/World/LeftFastenRobot/link_6/WristD455Mount/D455/ColorOptics`다. 원래 마운트 위치인 손목 로컬 X 0, Y +117 mm, Z 0과 D455 에셋 방향을 사용한다. USD 카메라 축은 +X 오른쪽, +Y 위, −Z 전방이다. 발행하는 ROS 광학 프레임 `cn7_left_wrist_d455_optical`은 +X 오른쪽, +Y 아래, +Z 전방이다. `world`는 USD World와 같은 축·원점이고 단위는 m다. 쿼터니언 표기는 XYZW다.

| 조합된 USD에서 확인한 항목 | 값 |
|---|---:|
| FL 렌더 스터드 배열 | 5개, 72° 간격, PCD 114.3 mm |
| 스터드 몸통 충돌 실린더 | Ø12 mm |
| 렌더 끝면 / 충돌용 끝면 | Ø9.4 / 9.0 mm |
| 허브 로컬 플랜지 면 / 스터드 끝 | Z +46 / +76 mm |
| 허브 플랜지 면에서 돌출 | 30 mm |
| 휠 체결 구멍 / 너트 시트 입구 | Ø13.4 / 22.4 mm |
| 휠 로컬 후면 결합면 / 너트 시트 목 / 웹 전면 | Z +46 / +52 / +60 mm |
| 초기 앞바퀴–허브 축방향 간격 | 0.3 mm |

휠의 원추형 너트 시트에는 접촉 구간이 있다. 시트 목의 Z 좌표는 기하 기준이고 실제 너트 안착 위치는 별도 평가가 필요하다. 위 값은 시뮬레이션 메시와 충돌 형상에서 확인한 수치다.

| 모드 | 포즈 원점 | 상태 |
|---|---|---|
| HUB_MODE | 허브 결합면 중심 | 명시적 미지원 |
| WHEEL_MODE | 휠 후면 결합면 중심 | 명시적 미지원 |
| FASTEN_MODE | 스터드 끝면 중심 5개의 평균 | 구현 |

FASTEN_MODE의 +Z는 스터드가 돌출되는 방향이다. 관측에서는 카메라를 향하도록 법선 부호를 고르고 평가에서는 허브의 +Z를 사용한다. +X는 패턴의 한 스터드 쪽이며, 72° 간격의 동등한 자세가 있다. 위상은 접평면에 투영한 기준축에서 계산한다. 두 자세를 비교할 때 법선을 먼저 맞추고 회전 오차를 72° 주기로 접으며, 특징점은 다섯 가지 순환 대응 중 오차가 가장 작은 것으로 비교한다.

## 발행과 동기화

| 토픽 | 메시지 | 기본 주기 / 좌표 |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | 루프 렌더 구간, 기본 15 Hz 시뮬레이션 시간 |
| `/vision/camera/rgb` | `sensor_msgs/msg/Image` | 5 Hz, `rgb8`, 광학 프레임 |
| `/vision/camera/depth/compressed` | `sensor_msgs/msg/CompressedImage` | 기본 Depth, `32FC1` m를 zlib으로 무손실 압축 |
| `/vision/camera/depth` | `sensor_msgs/msg/Image` | 양쪽에 `--raw-depth`를 지정할 때, `32FC1` m |
| `/vision/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | 촬영마다 같은 stamp, 내참수는 시작 시 계산 |
| `/tf` | `tf2_msgs/msg/TFMessage` | 촬영마다 `world → cn7_left_wrist_d455_optical` |
| `/vision/ground_truth_features` | `geometry_msgs/msg/PoseArray` | 촬영마다 World 스터드 끝면 중심 5개, orientation은 허브 방향 |

물리 설정은 원본 240 Hz, GUI 렌더 목표는 15 Hz, RGB-D는 640×480·5 Hz다. 카메라 Render Product는 세션 동안 하나를 유지하고, 예정된 GUI 렌더 시점 중 시뮬레이션 시간과 벽시계 기준 모두 5 Hz 이하로 프레임을 읽고 발행한다. 시뮬레이션이 실시간보다 빠를 때도 DDS에 초당 5장 넘게 보내지 않는다. 현재 Kit에서 Hydra texture 업데이트를 촬영마다 껐다 켜면 뷰포트가 반복 생성·삭제되어, 카메라 렌더 자체는 GUI 렌더 구간에서 유지한다. RGB와 광축 Depth(`distance_to_image_plane`)는 동일 Render Product의 프레임 이벤트에서 읽는다. 렌더 중에는 물리를 진행하지 않으며, 렌더 전후 카메라와 평가 점이 달라진 프레임은 폐기한다. 센서·TF·Ground Truth는 해당 물리 틱에서 계산한 ROS 시각을 공유한다.

Depth는 기본적으로 부동소수점 바이트를 무손실 압축해 큰 UDP 메시지의 전송량을 줄인다. 기존 raw Depth 클라이언트를 사용하거나 A/B 비교할 때는 두 터미널 모두 `--raw-depth`를 사용한다. 이미지 QoS는 Best Effort / Volatile / Keep Last 3이다. 모니터는 Exact Time으로 RGB-D를 묶고 같은 stamp의 CameraInfo와 GT를 찾는다. TF2도 촬영 시각으로 조회한다. 데이터 도착 순서가 늦으면 최신 대기 프레임 하나에 한해 최대 180 ms 동안 이벤트 루프에서 재확인한다. 시간 역행 시 동기화 큐, 대기 프레임과 TF를 비우고 마지막 영상은 STALE로 유지한다. 공정 제어에 사용하는 추정 포즈 토픽이나 별도 Joint State 발행은 이번 실험에 필요하지 않다.

## 알고리즘과 화면

Canny RGB 윤곽에서 타원을 맞추고, 크기와 타원 면적 점유율을 검사한다. RGB만으로 다섯 점이 성립하지 않으면 휠 구멍 윤곽 내부에서 가까운 Depth 층을 찾고, 전체 영상의 국소 돌출 영역에서도 후보를 찾는다. 안쪽 Depth ROI만 역투영해 평면을 적합하고 타원 중심 광선과의 교점으로 끝면 중심을 구한다. 모델 끝면 지름과 3D PCD 현 길이로 후보를 걸러 다섯 점을 찾는다. Kabsch 정합으로 중심, 축, 회전과 모델에 맞춘 점을 계산한다. 직접 측정점과 피팅점의 오차는 각각 표시한다. Ground Truth는 추정 이후 평가와 빨간 재투영 표시에만 사용한다.

창 왼쪽은 RGB와 검출 타원·번호(초록), PCD·중심(노랑), Depth ROI(파랑) 및 추정 축을 표시한다. 오른쪽은 Depth 컬러맵과 유효 ROI다. 하단에 World XYZ·Quaternion, 축과 위상 오차, 점별 오차, PCD·평면 및 패턴 RMSE, 시각·수신률·동기화율·처리시간·폐기 횟수를 표시한다. Isaac Sim 터미널에는 물리, 렌더, 캡처·발행 구간별 누적 시간, RTF 및 캡처 폐기 사유를 출력한다.

휠 평면 및 Offset 방식과 IPPE 방식은 향후 대안이다. 허브 결합면과 휠 후면은 각 모드의 추정 및 검증 기준으로 따로 연결한다. 이번 FASTEN 결과는 정지 상태나 접근 자세에서의 관측 성능 평가에 사용한다. 자동 정렬, 체결 시작, 너트 안착 깊이와 접근 거리 산출은 후속 범위다.

실제 Isaac Sim 실행, Inspector 편집, RGB-D 수신, TF 회전·시각 일치, 가조립 관절의 물리 안정성, 검출 성공률·정확도·FPS·RTF는 런타임 확인이 필요하다. 초기 목표는 5/5 검출, 성공률 ≥95%, 위치 ≤1 mm, 축 ≤0.5°, 위상 ≤0.3°, 최대 스터드 위치 오차 ≤0.5 mm, 순수 처리 ≤50 ms다. 스터드가 너무 작거나 헤드에 가려질 때는 관측 거리를 먼저 조정하고, 그다음 해상도를 비교한다.
