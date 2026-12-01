# 타이어 배출구 합성 데이터와 결함 검사

셀 장면의 `/World/TireOutletCam`과 **같은 위치**에서 배출구 벨트 위 타이어를 내려다보며, 불량 4종을 3D로 렌더링해 YOLO 이미지·라벨을 만든다. 배경은 벨트·센서·바닥만 담은 가벼운 장면이다.

## 방식

- `scene.py`: pxr 기반 USD 장면. 카메라 위치는 `wheel_cell/build.py`와 같고, 초점거리는 기본 23 mm(셀 카메라 18 mm보다 확대, `--focal`로 변경)다. 해상도는 기본 1920×1080이다. 흠집이 5~14 mm라 18 mm·720p에서는 3~8 px밖에 안 됐다. 타이어와 림(배럴·센터웹·스포크) 메시는 `assets/vehicle/CN7_Wheel_205-55R16.usd`에서 가져온다. `omni`를 import하지 않아 Isaac 없이 구조 검사가 가능하다.
- `generate.py`: Isaac Replicator로 `rgb`와 `bounding_box_2d_tight`를 프레임별 읽어 PNG + YOLO txt + `metadata.jsonl`을 쓴다.
- 물리 스텝 없이 파라미터만 바꿔 곧바로 렌더한다.

## 재질과 결함 형상

원본 휠 USD에는 UV가 없어, 위에서 내려다보는 평면 투영으로 `st`를 만들어 CC0 러버 PBR 텍스처(`assets/textures/`, ambientCG Rubber004)를 입힌다. 색·법선·거칠기 맵으로 옆면 요철과 금속 림의 대비가 살아난다. 실제 타이어 사진은 textures에 넣지 않는다.

결함은 붕 뜬 상자가 아니라 옆면 반경별 곡면 높이를 따라 만든 메시다. 표면에서 1~1.5 mm 위에 붙어 스티커처럼 보이지 않는다. 긁힘은 폭이 흔들리는 호, 구멍은 불규칙한 다각형, 이질 재질은 곡면을 따르는 부채꼴이다. 형광색 대신 고무 톤의 색·광택 차이를 쓴다. 긁힘은 표면보다 밝은 회색, 이질 재질은 갈색 톤의 광택 고무다.

흠집·구멍의 그림자와 반사가 보이도록 낮은 각도(10~30°)로 비추는 사광 조명(`/World/RimLight`)을 둔다. 방위·세기는 프레임마다 바꾼다.

결함 위치: 림 플랜지가 반경 약 0.22 m까지 덮으므로 긁힘·구멍·이질 재질은 그 바깥 옆면 고무에만 둔다. 이질 재질 띠는 `WRONG_R0`~`WRONG_R1`이다.

## 클래스

`data.yaml`의 `names` 순서가 고정이다. 정상 프레임은 빈 라벨 파일로 저장한다.

0. `scratch` — 옆면 긁힘(폭이 흔들리는 얇은 벗겨진 띠)
1. `hole` — 옆면 검은 구멍(불규칙한 가장자리)
2. `wrong_material` — 림 쪽 이질 재질 부채꼴(곡면 밀착)
3. `deformation` — 불량 각도 주변 타이어 메시 변형(바깥·안쪽 20~45 mm, 윗면 눌림). 변형 구간 면만 `DeformPatch` 메시로 떼어 라벨을 붙이므로, bbox가 타이어 전체가 아니라 찌그러진 구간만 감싼다.

매 프레임 조명 강도·색·위치, 타이어 규격(R15/R16/R17)·위치·회전, 불량 종류·각도·크기를 바꾼다. 모든 값은 `metadata.jsonl`의 `params`에 기록된다.

## 실행

Isaac Sim이 설치된 PC에서:

```bash
isaac_python -B tire_anomaly/generate.py --frames 2000 \
  --output tire_anomaly/output/run1 --seed 42
```

`isaac_python`은 `$ISAAC_SIM_ROOT/python.sh`의 별칭이다. `generate.py`가 standalone용 `SimulationApp`을 직접 띄우므로 별도 부트스트랩 스크립트는 필요 없다.

```bash
"$ISAAC_SIM_ROOT/python.sh" -B tire_anomaly/generate.py --frames 2000 \
  --output tire_anomaly/output/run1 --seed 42
```

다른 Isaac 프로세스 안에서 실행할 때는 GUI 쪽 환경 변수를 물려받지 않도록 별도 터미널에서 실행한다. 환경을 그대로 상속하면 두 번째 Kit 인스턴스가 뜰 때 크래시할 수 있다.

출력 구조:

```text
output/run1/
├── images/train/000000.png ...
├── labels/train/000000.txt ...
├── classes.txt
├── data.yaml
└── metadata.jsonl
```

라벨은 정규화된 `cls cx cy w h` 형식이다. 이미지와 txt의 프레임 번호가 같다.

`--masks`를 주면 Replicator `semantic_segmentation`으로 결함 픽셀 마스크(`masks/<split>/NNNNNN.png`, 결함 255)도 저장한다. 아래 [이상 탐지 모델 비교](#이상-탐지-모델-비교)의 정답으로 쓴다.

## 검증

Isaac 없이 USD 구조·카메라 포즈·visibility·bbox 파싱을 검사한다.

```bash
python3 -m pytest tire_anomaly/tests -q
```

## 이상 탐지 모델 비교

검은 고무 위의 검은 결함은 색만으로 구분하기 어렵다. 그래서 **정상 타이어로만 학습**해, 정상과 다른 부분을 히트맵으로 찾는 이상 탐지 모델을 [Anomalib](https://github.com/open-edge-platform/anomalib) 2.x로 비교한다. 결함 종류를 분류하는 일은 위 YOLO 데이터가 맡고, 이 모델은 "정상인가"를 먼저 거르는 단계로 본다.

### 비교 모델

| 키 | Anomalib 클래스 | 특징 |
|---|---|---|
| `patchcore` | `Patchcore` | 정상 패치 특징 메모리 뱅크와의 최근접 거리. 학습 1 epoch, coreset 1% |
| `padim` | `Padim` | 위치별 특징 가우시안 분포와의 마할라노비스 거리 |
| `efficient_ad` | `EfficientAd` | 교사·학생 네트워크와 오토인코더. 추론이 빠르다. 3000 step |
| `fastflow` | `Fastflow` | 2D normalizing flow로 정상 특징 분포를 학습. 30 epoch |
| `dinomaly` | `Dinomaly` | DINOv2 ViT 특징 재구성(2025 SOTA 계열). 518 px, 2000 step |

### 데이터

1. 정상 학습셋: `generate.py --normal-fraction 1`
2. 시험셋: `generate.py --masks --normal-fraction 0.25`. 결함 픽셀 마스크(`masks/<split>/`)를 함께 저장한다.
3. `prepare.py`: 1920×1080 이미지 가운데를 1080 정사각형으로 자르고 512로 줄인다. 그 뒤 Anomalib `Folder` 구조(`train/good`, `test/good`, `test/defect`, `mask/defect`)와 종류표 `test_classes.csv`를 만든다. bbox가 없는(가려진) 결함 프레임은 정상으로 분류한다.

### 실행 (Isaac PC)

```bash
~/anomaly_venv/bin/python -B tire_anomaly/anomaly/prepare.py --train-src <정상 SDG> --test-src <시험 SDG> \
  --out ~/anomaly_data/folder512 --size 512
~/anomaly_venv/bin/python -B tire_anomaly/anomaly/benchmark.py --data ~/anomaly_data/folder512 \
  --out ~/anomaly_data/bench512 --models patchcore,padim,efficient_ad,fastflow
```

venv: `torch`·`torchvision`(cu128, RTX 50 시리즈), `anomalib[core]`.

### 결과물

- `results.md`, `results.json`: 전체 image AUROC, 결함 종류별 image AUROC(정상 대 해당 종류), Anomalib pixel AUROC 등 시험 지표, 학습 시간, 장당 추론 시간
- `<model>/heatmaps/`: 종류별 3장의 원본 | 히트맵 | 정답 마스크

### 검증

```bash
python3 -m pytest tire_anomaly/tests/test_anomaly.py -q   # AUROC 계산, crop, Folder 변환
```

## 범위와 미검증 항목

- 실제 타이어 사진은 학습셋에 쓰지 않는다. 구도·조명 참고용으로만 사용하고 저장소에 포함하지 않는다.
- 개정 전 이미지·라벨 형식은 Isaac PC에서 검증했다(2·40·2000프레임, 정규화 `cls cx cy w h`, 빈 라벨 약 15%). 개정판은 10.10.0.1에서 4종 미리보기를 눈으로 확인했다(2026-11-30). 긁힘·구멍·변형은 보인다. 이질 재질은 아직 대비가 약하다.
- 오른쪽 분기 불량 타이어를 빼낼 곳이 없는 문제는 이 SDG 범위 밖이다.

## 판별 모델: YOLO, 맵 카메라 데이터 (2026-12-01)

배출구 판별은 이상 탐지(PatchCore) 대신 **YOLO11n 결함 검출**을 쓴다. 종류와 박스를 바로 내고, 맵의 타이어 위치와 배경 변화에 강하다. PatchCore 코드는 남겨 둔다(`--backend anomalib`).

### 왜 맵 카메라 데이터가 필요했나

| 학습 데이터 | 맵 사진 시험 결과 | 원인 |
|---|---|---|
| SDG 2000장만 | 정상 타이어 12/12를 NG로 판정 | 벨트 옆 바닥을 wrong_material, 휠 볼트 구멍을 hole로 잡음. 학습 장면에 없던 것 |
| + 맵 정상 사진 396장(배경) | 바닥 오검출은 사라짐. 불량 장과 정상 장의 검출 비율이 비슷함 | 맵 결함(옆면 긁힘)이 SDG 결함과 모양이 달라 못 잡음 |
| **+ 맵 카메라 촬영 1800장(박스 라벨)** | **불량 41/41, 정상 오검출 0/19, 종류 41/41** | 아래 |

SDG 단계의 모델 비교(검증 200장, mAP50/mAP50-95/ms)는 YOLO11n 1.000/0.821/1.4, YOLO11s 0.992/0.795/3.9, YOLO11m 0.999/0.810/10.6, RT-DETR-l 1.000/0.901/16.1이다. 그중 가장 빠른 YOLO11n을 골랐다.

### 맵 결함 (`wheel_cell/visuals.py`, 빌드 `--random-rejects`)

| 클래스 | 위치 | 모양 |
|---|---|---|
| `scratch` | 타이어 옆면 | 거의 검은 홈(0.004) + 살짝 밝게 쓸린 가장자리(0.055), 12 cm 호. 검은 고무의 긁힘은 하얗지 않다 |
| `hole` | 타이어 옆면 | 검은 원 지름 44 mm |
| `wrong_material` | 타이어 옆면 | 갈색 띠 60° |
| `deformation` | (SDG에만) | 옆면 부풀음 |
| `wheel_scratch` | 휠 림 플랜지 윗면 | 어두운 회색 선 10 cm(연석 긁힘) |
| `wheel_hole` | 휠 림 플랜지 윗면 | 어두운 찍힘 지름 14 mm |

- 클래스 순서는 `train_yolo.CLASSES`다. 뒤에만 더해서 SDG 라벨 번호는 그대로다.
- 결함 prim(`.../OutletDefect`)에는 `cell:defectKind`가 달려 있다.
- 불량 타이어의 종류는 타이어 ID crc32로 정한다(`visuals.outlet_defect_kind`). 같은 빌드에서는 늘 같은 종류다.

![맵 촬영 사진과 라벨](docs/map_capture_labels.jpg)
![결함 확대: 휠 긁힘, 타이어 긁힘, 구멍, 휠 찍힘](docs/map_capture_defects_zoom.jpg)

### 데이터 만들기와 학습 (`capture_map.py`, `capture_pipeline.sh`)

공정 리플레이를 돌리지 않고, 배출구 카메라 아래에 타이어만 놓고 찍는다.

1. 맵을 빌드한다. `--mode baked`일 때만 모든 첫 타이어를 불량으로 빌드한다: `build.sh --random-rejects 1.0 --reject-seed 12`
2. `capture_map.py`(헤드리스)
   - 불량 타이어(`OutletReject_*`) 또는 정상 타이어(`SupplyWheel_*`)를 **세션 레이어에서 시각 0에만** 카메라 아래로 옮긴다.
   - 회전·좌우 위치(±0.05 m)·조명을 무작위로 바꾸고, 진행 방향 ±0.20 m 구간에서 6장을 찍는다.
   - 512 모델 입력과 YOLO 라벨(Replicator `bounding_box_2d_tight`, 결함 prim semantics)을 같이 저장한다.
3. 학습용과 시험용(다른 시드)을 찍는다. 1차는 300/60개(빌드에 구운 결함, `--mode baked`), 2차는 400/80개(무작위 덮기, `--mode overlay`)다.
4. 기준 모델(SDG + 맵 정상 배경으로 학습한 YOLO11n)에서 40 epoch 이어서 학습한다(`train_yolo.py --extra --background`).
5. `eval_map.py`로 타이어 단위로 평가한다(판별 노드와 같은 규칙, NG 장 2장 이상이면 NG).

```bash
# Isaac PC (GUI 불필요). 빌드 -> 촬영 -> 학습 -> 시험. 로그 ~/tire_capture_pipeline.log, 결과 ~/<모델 이름>_eval.md
bash tire_anomaly/capture_pipeline.sh                 # 빌드부터
SKIP_BUILD=1 bash tire_anomaly/capture_pipeline.sh    # 빌드된 장면으로
```

촬영 주의(2026-12-01에 겪음)
- 타이어 prim이 인스턴스라 결함은 `Usd.TraverseInstanceProxies()`로 찾는다.
- 촬영 중에 prim을 지웠다 만들거나 보였다 숨기면 렌더러(Fabric 장면 전달)가 죽었다. 모든 타이어를 보이게 두고 카메라 밖에 세워 둔 뒤 옮기기만 한다.
- Fabric 장면 전달을 끄면 박스 라벨이 엉뚱한 메시(타이어 전체, 스포크)에 붙었다. 끄지 않는다.
- 전체 촬영 전에 타이어 10여 개로 찍고, 박스를 그려 눈으로 확인한다.

### 1차 결과: 고정 모양 결함 (`yolo11n_mapcap`, 지금은 쓰지 않음)

| 시험 | 결과 |
|---|---|
| 검증(촬영 데이터 10%) | mAP50 1.000, mAP50-95 0.873 |
| 맵 촬영 시험셋(타이어 60개, 360장), conf 0.25~0.6 | 불량 타이어 41/41, 정상 오검출 0/19, 종류 41/41 |
| 맵 리플레이 + ROS2 판별 노드(10.10.0.2, 도메인 102) | 차 3대 불량 12개 모두 NG(NG 9~11/11장), 종류 12/12 정답, 교체 12개 모두 OK(NG 0/11장) |

이 시험셋은 학습과 같은 생성기(종류마다 모양 하나)로 만든 것이라 쉬웠다. 아래 2차 시험에서 모양이 바뀌면 불량 7개를 놓치고 정상 22개 중 10개를 NG로 판정했다.

![리플레이 판별 화면](docs/yolo_replay_sim.jpg)

### 2차: 결함 다양화 + 헷갈리는 정상 무늬 (`yolo11n_mapcap2`, 현재 판별 모델)

빌드에 구운 결함은 종류마다 모양이 하나라 모델이 그 모양만 외운다. 그래서 `capture_map.py --mode overlay`(기본)로 바꿨다. 정상 타이어 위에 **타이어마다 다른 결함 메시**를 덮어 찍는다(`map_defects.py`). 메시는 렌더 시작 전에 모두 만들어 카메라 밖에 세워 두고, 찍을 때 타이어와 같은 위치·회전으로 옮긴다. 다시 빌드할 필요가 없다.

| 결함 | 무작위로 바꾸는 것 |
|---|---|
| 타이어 긁힘 | 길이 3~16 cm, 홈 굵기 1~3 mm, 쓸림 폭, 진하기(0.035~0.10), 반지름 위치, 구불거림, 끝이 가늘어짐. 20%는 홈 없이 쓸림만 |
| 타이어 구멍 | 지름 12~50 mm, 타원·불규칙 테두리, 위치 |
| 이질 재질 | 폭(옆면의 25~100%), 길이 15~90°, 색(갈색·회색·붉은색·푸른 회색) × 밝기 0.5~1.2 |
| 휠 긁힘 | 길이 3~15 cm, 굵기 1.6~6 mm, 어두운 회색(60%) 또는 밝은 생알루미늄(40%) |
| 휠 찍힘 | 지름 6~20 mm, 진하기 0.02~0.15 |
| 결함 2개 | 불량 타이어의 15% |

헷갈리는 정상 무늬는 라벨 없이 타이어당 0~3개를 붙인다: 먼지(밝은 흐린 덩어리), 물 얼룩, 각인 글자 줄, 휠 얼룩. 결함과 색이 비슷해서 모양으로 구별해야 한다.

![2차 촬영 사진과 라벨](docs/map_capture_v2_labels.jpg)
![2차 결함 확대](docs/map_capture_v2_zoom.jpg)

학습: `yolo11n_mapcap`에서 시작해 40 epoch를 학습했다. 데이터는 2차 촬영 학습용 2400장(불량 1680, 박스 1890), 1차 촬영 1800장, 맵 정상 배경 396장이고, 9:1로 검증을 뗐다(`capture_pipeline.sh`). 10.10.0.2 RTX 5080 Laptop에서 촬영 15분, 학습 14분이 걸렸다.

| 시험 (conf 0.25) | 새 모델 `yolo11n_mapcap2` | 1차 모델 `yolo11n_mapcap` |
|---|---|---|
| 2차 시험셋(다른 시드, 타이어 80개 480장): 불량 검출 | **58/58** | 51/58 |
| 2차 시험셋: 정상 오검출 | **0/22** | 10/22 |
| 2차 시험셋: 종류 정확 | 52/58 | 32/51 |
| 1차 시험셋(고정 모양, 타이어 60개): 불량 / 오검출 / 종류 | 41/41 / 0/19 / 41/41 | 41/41 / 0/19 / 41/41 |

- 검증(박스 312개): 정밀도 0.976, 재현율 0.963, mAP50 0.987, mAP50-95 0.783
- 종류별 재현율: 긁힘 0.967, 구멍 0.905, 이질 재질 1.000, 휠 긁힘 1.000, 휠 찍힘 0.942. 작고 흐린 구멍·찍힘이 가장 어렵다.
- conf 0.1~0.5에서 불량 검출이 57~58/58이다. 0.7이면 43/58로 떨어진다. 판별 노드 기본값은 0.25다.
- 종류 정확 52/58: 시험은 라벨 파일 첫 줄의 종류만 정답으로 본다. 결함이 2개인 타이어에서 다른 쪽을 고르면 틀린 것으로 센다(미확인).

![학습 곡선](docs/yolo11n_mapcap2_results.png)
![혼동 행렬](docs/yolo11n_mapcap2_confusion_matrix_normalized.png)

모델: `tire_anomaly/models/yolo11n_mapcap2/weights/best.pt`(5.5 MB, git에 있음). 학습 기록은 10.10.0.2 `~/yolo_runs/yolo11n_mapcap2`에 있다.

미검증
- 실제 카메라 사진(sim-to-real)
- 위에서만 보므로 아랫면 옆면과 트레드 결함은 볼 수 없다.
- 변형(deformation)은 맵 데이터에 없다(SDG 학습분만).

## 배출구 판별 맵 연결

맵의 배출구 카메라 `/World/TireOutletCam`이 **타이어가 센서 구간에 있는 동안만** 이미지를 보내고, 관제 PC(10.10.0.4)의 판별 노드가 판정을 돌려준다. 불량이면 그 타이어를 벨트에서 빼고 같은 자리 교체 타이어를 내보낸다(2026-11-30, 연속 촬영 2026-12-01).

```text
타이어 X 11.20에서 나타남 (카메라 화면 위쪽 밖)
   │ 0.30 m/s, -x
   ▼
센서 구간 X 10.30~10.70 (센서·카메라 중심 X 10.50 ± 0.20)  ── 이 구간에서만 10 Hz 촬영(약 13장)
   │
   ▼  구간을 나가면 inspect_end

Isaac PC (OutletStation)                                   관제 PC 10.10.0.4 (judge_node, YOLO11n)
  /tire_inspection/image   Image 512x512, frame_id=car1/FL#0@3  ──────▶  장마다 판정
  /tire_inspection/event   {"event":"inspect_end","tire_id","frames"} ─▶  모은 장으로 최종 판정
                                                                          NG 장 ≥ 2 → NG
  ◀──────────────  /tire_inspection/verdict  {"tire_id","ok","score","frames","ng_frames","frame"}
  ok=false → 타이어 숨김 + 교체 타이어                       collector → tire_inspections + MinIO(고른 장)
```

- 모두 ROS2 토픽이다. 같은 `ROS_DOMAIN_ID`(운영 177)와 RMW(fastrtps)면 PC가 달라도 된다.
- Isaac은 학습과 같은 방식(18/23 화각 맞춤 → 가운데 정사각형 → PIL bilinear 512)으로 만든 이미지를 보낸다. 장당 약 0.8 MB, 타이어 하나에 약 10 MB다(원본 1920×1080이면 약 80 MB).
- 판정이 `timeout_s`(3 s) 안에 오지 않으면 통과로 본다. 판별 노드가 꺼져 있어도 공정은 멈추지 않는다.
- 진입 구간을 늘리면서 타이어가 2 s 일찍(`process.OUTLET_LEAD`) 나온다. 브리지·B1 도착 시각과 사이클은 그대로다.

| 파일 | 내용 |
|---|---|
| `inspection/contract.py` | 토픽·JSON 규약, `frame_id`, 상태기계 `OutletInspector`(구간 안 10 Hz 촬영, 나가면 end, 판정 대기, 불량이면 reject+replace) |
| `inspection/view.py` | 모델 입력 만들기(Isaac·판별 노드 공용) |
| `inspection/outlet_station.py` | Isaac 쪽: Replicator 촬영, 내장 rclpy 송수신, 불량 prim 숨김(리플레이는 키프레임) |
| `inspection/replay_station.py` | 리플레이 맵에 붙이기: Isaac GUI에서 `start()` |
| `inspection/live.py` | 라이브 셀(`omnigraph/cell_runtime/plant.py`)에 붙이기 |
| `inspection/judge_node.py` | 판별 노드(관제 PC). 장별 판정 → `FrameVote`(NG 2장 이상) |
| `inspection/setup_judge.sh`, `run_judge.sh` | 관제 PC venv 설치·실행 |
| `wheel_cell/build.py --outlet-rejects` | 리플레이에 불량·교체를 미리 굽기 |
| `collectors/inspection.py` | 판정 기록: `tire_inspections`(장 수·NG 장 수) + MinIO 이미지(판정이 고른 장) |

### 판별 노드 (ROS2 Jazzy가 있는 PC — 관제 PC 또는 아이작 PC)

```bash
bash tire_anomaly/inspection/setup_judge.sh          # 한 번: ~/.cn7/judge_venv (torch cu128 + ultralytics + anomalib 2.7.1)
bash tire_anomaly/inspection/run_judge.sh             # YOLO (models/yolo11n_mapcap2), 판정에 kind·box를 싣는다
CN7_JUDGE_BACKEND=anomalib bash tire_anomaly/inspection/run_judge.sh   # PatchCore
STUB=1 bash tire_anomaly/inspection/run_judge.sh --reject-ids car1/FL#0   # 모델 없이 통신만 시험
```

별도 터미널에서 시스템 ROS를 쓰고, omnigraph 그래프와 도메인·RMW를 맞춘다. `setup_judge.sh`는 venv를 `--system-site-packages`로 만들고, `run_judge.sh`는 기존 venv에서도 `rclpy`를 찾도록 ROS 경로를 넣는다.

가상환경은 **저장소 밖에 두고 PC마다 새로 만든다**. venv 안에는 절대경로와 플랫폼별 바이너리가 들어 있어 통째로 복사하면 다른 PC에서 깨진다. 기본 경로도 `~/.cn7/judge_venv`이고, 저장소 안에 만들더라도 `.gitignore`가 막는다. 모델 파일도 마찬가지로 각 PC에서 복사하거나 경로를 지정한다.

| 환경변수 | 기본값 | 의미 |
| --- | --- | --- |
| `CN7_JUDGE_VENV` | `~/.cn7/judge_venv` | 판별 venv 경로. `setup_judge.sh`가 이 폴더를 만들고 `inspection/requirements.txt`의 패키지를 설치한다 |
| `CN7_JUDGE_MODEL` | yolo: `tire_anomaly/models/yolo11n_mapcap2/weights/best.pt`, anomalib: `tire_anomaly/models/patchcore/model.pt` | 모델 경로 |
| `CN7_JUDGE_MODEL_SRC` | 없음 | 주면 `setup_judge.sh`가 이 파일을 모델 경로로 복사 |
| `CN7_JUDGE_BACKEND` | `yolo` | `yolo`, `anomalib` 또는 `stub` (`STUB=1`이면 stub 우선). yolo는 `--conf`(기본 0.25) |
| `CN7_ROS_SETUP` | `/opt/ros/jazzy/setup.bash` | source할 ROS 설정 파일 |
| `CN7_ROS_DOMAIN` / `CN7_JUDGE_DOMAIN` | 셸 값(없으면 177) | 그래프와 같은 도메인. 그래프가 `CN7_ROS_DOMAIN`으로 빌드됐다면 그 값을 쓴다 |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | 그래프와 같은 RMW |

아이작 PC에서 바로 쓰려면 예를 들어 이렇게 한다.

```bash
CN7_JUDGE_MODEL_SRC=~/anomaly_data/bench512/patchcore/export/weights/torch/model.pt \
  bash tire_anomaly/inspection/setup_judge.sh
export CN7_ROS_DOMAIN=177
bash tire_anomaly/inspection/run_judge.sh
```

모델은 git에 없다(135 MB, sha256 `1e5339…417f`). 위 소스 경로가 없으면 학습 PC에서 만든 `model.pt`를 `CN7_JUDGE_MODEL`이 가리키는 곳에 복사해야 한다.

### Isaac 쪽 (리플레이 맵)

장면(배출 벨트 1.90 m, 카메라 X 10.50)을 새로 빌드한 뒤 GUI에서 연다. Script Editor에서:

```python
import sys; sys.path.insert(0, "<repo>")
from tire_anomaly.inspection import replay_station
replay_station.start()      # 재생하면 센서 구간의 타이어만 보낸다. 끄기: replay_station.stop()
```

라이브 셀은 기본으로 켜진다(`CN7_OUTLET_INSPECT=0`이면 끔).

문제 부분 표시: YOLO는 가장 신뢰도 높은 박스와 그 종류(`kind`)를 싣는다. anomalib는 불량 판정에 점수가 가장 높은 장의 이상 맵에서 가장 센 덩어리를 감싼 박스 `box` [x0, y0, x1, y1] (0~1, 512 모델 입력 기준)를 싣는다. Isaac의 `Tire Inspection` 패널은 왼쪽에 지금 보내는 사진, 오른쪽에 마지막 불량 사진과 빨간 박스를 보여 준다. stub 판별은 박스가 없어 사진 테두리 전체를 빨갛게 칠한다.

라이브 셀 배출구의 첫 타이어(`#0`)는 `CN7_OUTLET_DEFECT_RATE` 확률(기본 0.25, 0이면 모두 정상)로 학습 장면과 같은 결함(흠집·구멍·이질 재질·변형, `scene.add_defect`)을 달고 나온다. 교체 타이어는 정상이다. `CN7_OUTLET_DEFECT_SEED`를 주면 차마다 같은 결함이 반복된다. 정답은 프록시 prim의 `cn7:defect` 속성과 `[CellGraph] 배출구 판별 시작: 차 N, 결함 타이어 {...}` 로그에 남고, 판정이 정답과 다르면(불량 통과 포함) `배출구 판별 pass: ... (정답 hole)`처럼 찍힌다.

검증(2026-12-01): 한 PC(10.10.0.2)에서 Isaac 리플레이 촬영 → ROS2 → YOLO 판별 노드 → 숨김·교체까지 동작한다. 미검증: 두 PC 사이 ROS2, 관제 PC venv, 라이브 셀.
