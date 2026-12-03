"""CN7 휠 조립 셀 공용 패키지.

배치 규칙: Isaac 밖의 프로세스(amr, collectors, control_tower, vision_service, 판별)도
import하는 코드만 `control/`에 둔다. Isaac 안에서만 쓰는 코드는 `isaac/cell_runtime/`에 있다.

- `control.cell`   공정·배치·치수 순수 데이터(process, layout, fitment, physical_data, cell_config 등)
- `control.mount`  손목 D405 비전(`vision/`)만 남음. 장착 제어는 `cell_runtime.mount`
- `control.fasten` 체결 비전·설정(config, vision, pose_estimator, vision_geometry). 체결 제어는 `cell_runtime.fasten`
- `control.contract`, `control.paths`, `control.vision_service`, `control.tire_judge`

Isaac 전용(pxr·omni 필요): `isaac/cell_runtime/{physics,mount,fasten,amr_sim,rail}/`.
데이터는 isaac/scene_build/, isaac/data/mount/, isaac/data/fasten/에 둔다.
"""
