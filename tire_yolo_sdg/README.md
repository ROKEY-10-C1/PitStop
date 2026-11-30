# 타이어 배출구 YOLO 합성 데이터 생성

셀 장면의 `/World/TireOutletCam`과 **같은 위치·화각**에서 배출구 벨트 위 타이어를 내려다보며, 불량 4종을 3D로 렌더링해 YOLO 이미지·라벨을 만든다. 배경은 벨트·센서·바닥만 담은 가벼운 장면이다.

## 방식

- `scene.py`: pxr 기반 USD 장면. 카메라 수식·렌즈(18 mm)는 `wheel_cell/build.py`에서, 타이어와 림(배럴·센터웹·스포크) 메시는 `assets/vehicle/CN7_Wheel_205-55R16.usd`에서 가져온다. `omni`를 import하지 않아 Isaac 없이 구조 검사가 가능하다.
- `generate.py`: Isaac Replicator로 `rgb`와 `bounding_box_2d_tight`를 프레임별 읽어 PNG + YOLO txt + `metadata.jsonl`을 쓴다.
- 물리 스텝 없이 파라미터만 바꿔 곧바로 렌더한다.

## 클래스

`data.yaml`의 `names` 순서가 고정이다. 정상 프레임은 빈 라벨 파일로 저장한다.

0. `scratch` — 트레드 표면 긁힘(밝은 얇은 띠)
1. `hole` — 트레드 표면 검은 구멍
2. `wrong_material` — 림 쪽 이상 재질 부채꼴
3. `deformation` — 불량 각도 주변 타이어 메시 변형

매 프레임 조명 강도·색·위치, 타이어 규격(R15/R16/R17)·위치·회전, 불량 종류·각도·크기를 바꾼다. 모든 값은 `metadata.jsonl`의 `params`에 기록된다.

## 실행

Isaac Sim이 설치된 PC에서:

```bash
isaac_python -B tire_yolo_sdg/generate.py --frames 2000 \
  --output tire_yolo_sdg/output/run1 --seed 42
```

`isaac_python`이 없으면 프로젝트의 다른 스크립트처럼 `$ISAAC_SIM_ROOT/python.sh`를 쓴다.

```bash
"$ISAAC_SIM_ROOT/python.sh" -B tire_yolo_sdg/generate.py --frames 2000 \
  --output tire_yolo_sdg/output/run1 --seed 42
```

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

## 검증

Isaac 없이 USD 구조·카메라 포즈·visibility·bbox 파싱을 검사한다.

```bash
python3 -m pytest tire_yolo_sdg/tests -q
```

## 범위와 미검증 항목

- 실제 타이어 사진은 학습셋에 쓰지 않는다. 구도·조명 참고용으로만 사용하고 저장소에 포함하지 않는다.
- 이 저장소 터미널에는 `isaac_python`과 `$ISAAC_SIM_ROOT`가 없어 실제 렌더·YOLO 라벨 좌표는 아직 검증하지 않았다. Isaac 환경에서 소수 프레임을 먼저 생성해 bbox가 정규화 `xywh`인지 확인한 뒤 본 생성할 것.
- 오른쪽 분기 불량 타이어를 빼낼 곳이 없는 문제는 이 SDG 범위 밖이다.
