# cn7_common — CN7 휠 조립 셀 공용 패키지

통합 공정(`omnigraph/` 레일 셀)과 각 단독 시험이 함께 쓰는 제어·설비 코드(2026-11-29 정리).

| 모듈 | 내용 | 예전 위치 |
|---|---|---|
| `cn7_common.cell` | 물리 셀 설비: 컨베이어 타이어 공급·픽업 구역·허브·차체·AMR(B 도킹·클램프), 셀 치수(`process`, `layout`) | `wheel_cell/*.py` 19개 |
| `cn7_common.mount` | 장착 로봇 제어 `mount_control`(`MountSide`, `CellEnv`)과 장착 물리 `cell_mount`, `cell_layout`, `params`, `scene`, `geom` | `wheel_mount_sim/` |
| `cn7_common.fasten` | 체결 로봇 제어 연결. `wheel_fasten_sim/fastening.py`(`FastenController`)를 그대로 불러 준다 | 파일은 `wheel_fasten_sim/`에 그대로 |
| `cn7_common.contract` | 레일 셀 이름·명령 계약: 바퀴, 장착·체결 단계, 캐리지 위치, 로봇 칸 토픽. 순수 파이썬(시퀀서도 import) | `omnigraph/` 여러 파일, `cell_sequencer.py` |
| `cn7_common.vision_service` | 손목 카메라 비전 서비스(2026-12-02): 체결 D455·장착 D405가 찍은 RGB-D를 `/cn7_vision/request`로 보내 인식 PC 노드(`run_vision.sh`)가 계산해 `/cn7_vision/result`로 돌려준다. `CN7_VISION_REMOTE=0`이면 Isaac 안에서 같은 함수(`compute.py`) | Isaac 안 `estimate`·`estimate_shot`·`stud_phase.measure` 직접 호출 |
| `cn7_common.paths` | 데이터 폴더 위치(`CELL_DATA`, `CELL_ASSETS`, `MOUNT_DATA`, `FASTEN_DIR`). 데이터를 옮길 때 여기만 고친다 | 모듈마다 `parents[2]/...` |

```python
sys.path.insert(0, "<repo>")            # SimulationApp을 만든 뒤 (pxr·omni 필요)
from cn7_common.cell import process
from cn7_common.mount import mount_control as MC
from cn7_common import fasten
```

- 데이터(티칭 `wheel_mount_sim/teach/`, 설정 `wheel_mount_sim/config/`, URDF `wheel_cell/assets/`, `wheel_cell/calibration.json`, 출력)는 원래 폴더에 남는다. 위치는 `cn7_common/paths.py` 한 곳에서 정한다(모듈의 `HERE`).
- 원래 폴더의 같은 이름 파일(`wheel_cell/process.py` 등)은 호환용 연결이다. 예전 `import process`도 같은 모듈 객체를 돌려주므로 단독 실행기·체결 코드·`map_fasten`이 그대로 동작한다. 새 코드는 `cn7_common`을 import한다. 체결 코드(`wheel_fasten_sim/fastening.py`)도 `cn7_common.cell`을 직접 import한다(`sys.path`에 `wheel_cell`을 넣지 않음).
- 패키지 안에서는 상대 import(`from .process import ...`, `from ..cell import process`)를 쓴다.
