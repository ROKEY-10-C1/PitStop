# common — Isaac 밖 프로세스도 쓰는 공용 코드

배치 규칙(2026-12-03): `services/{amr,collectors,control_tower,vision}`(판별 포함)처럼 **Isaac 밖에서 도는 프로세스가 import하는 코드만** `common/`에 둔다. Isaac 안에서만 쓰는 코드(pxr·omni 필요)는 `isaac/cell_runtime/`에 있다.

| 모듈 | 내용 |
|---|---|
| `common.cell` | 공정·배치·치수 순수 데이터: `process`, `layout`, `fitment`, `physical_data`, `cell_config`, `robot`, `live_params` |
| `common.mount` | 장착 손목 D405 비전(`vision/`)만 남음 |
| `common.fasten` | 체결 비전·설정: `config`, `vision`, `pose_estimator`, `vision_geometry` |
| `common.contract` | 레일 셀 이름·명령 계약: 바퀴, 장착·체결 단계, 캐리지 위치, 로봇 칸 토픽. 순수 파이썬(시퀀서도 import) |
| `services.vision.vision_service` | 손목 카메라 비전 서비스: 체결 D455·장착 D405 RGB-D를 `/cn7_vision/request`로 보내 인식 PC 노드(`run_vision.sh`)가 계산해 `/cn7_vision/result`로 돌려준다. `CN7_VISION_REMOTE=0`이면 Isaac 안에서 같은 함수(`compute.py`) |
| `services.vision.tire_judge` | 타이어·휠 결함 판별(YOLO11n), 학습·계약 |
| `common.paths` | 데이터 폴더 위치(`CELL_DATA`, `CELL_ASSETS`, `MOUNT_DATA`, `FASTEN_DIR`). 데이터를 옮길 때 여기만 고친다 |

## Isaac 전용 코드는 어디에

| 내용 | 위치 |
|---|---|
| 물리 설비(컨베이어·허브·차체·AMR 클램프·PhysX) | `isaac/cell_runtime/physics/` |
| 장착 로봇 제어(`mount_control`, `cell_mount`, `cell_layout`, `params`, `scene`, `geom`, `sensors`) | `isaac/cell_runtime/mount/` |
| 체결 로봇 제어(`fastening`, `vision_session`, `vision_fasten`) | `isaac/cell_runtime/fasten/` |
| AMR 구동·라이다·안전 정지 | `isaac/cell_runtime/amr_sim/` |
| 레일 캐리지 | `isaac/cell_runtime/rail/` |

```python
sys.path.insert(0, "<repo>")            # SimulationApp을 만든 뒤 (pxr·omni 필요)
from common.cell import process
from cell_runtime.mount import mount_control as MC
from cell_runtime.fasten import fastening
```

- 데이터(티칭 `isaac/data/mount/teach/`, 설정 `isaac/data/mount/config/`, URDF `isaac/scene_build/assets/`, `isaac/scene_build/calibration.json`, 체결 자산 `isaac/data/fasten/`)의 위치는 `common/paths.py` 한 곳에서 정한다.
- `common/fasten/vision.py`는 순수 계산(관측 합의·진단·허브 중심)만 둔다. 체결 시작(`start_fastening`)은 `isaac/cell_runtime/fasten/vision_capture.py`에 있다(2026-12-03). Isaac 밖에서는 `config`·`pose_estimator`·`vision_geometry`·`vision`만 쓴다.
- 패키지 안에서는 상대 import를 쓴다.
