"""CN7 휠 조립 셀 공용 패키지 (2026-11-29).

통합 공정(isaac/ 레일 셀)과 시험이 함께 쓰는 제어·설비 코드를 한 곳에 둔다.

- `control.cell`   물리 셀 설비: 컨베이어 타이어 공급·픽업·허브·차체·AMR 
- `control.mount`  장착 로봇 제어: MountSide, CellEnv
- `control.fasten` 체결 로봇 제어: fastening(상태 머신·모션), config, vision 등 체결 코드 본체

데이터(티칭·설정·URDF·보정값·에셋)는 isaac/scene_build/, isaac/data/mount/, isaac/data/fasten/에 둔다.
Isaac Sim 모듈(pxr, omni)이 필요하므로 SimulationApp을 만든 뒤 import한다.
"""
