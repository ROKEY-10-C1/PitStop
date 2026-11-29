"""CN7 휠 조립 셀 공용 패키지 (2026-11-29).

통합 공정(omnigraph 레일 셀)과 각 단독 시험이 함께 쓰는 제어·설비 코드를 한 곳에 둔다.

- `cn7_common.cell`   물리 셀 설비: 컨베이어 타이어 공급·픽업·허브·차체·AMR (예전 wheel_cell 라이브러리)
- `cn7_common.mount`  장착 로봇 제어: MountSide, CellEnv (예전 wheel_mount_sim/mount_control.py 등)
- `cn7_common.fasten` 체결 로봇 제어: wheel_fasten_sim/fastening.py를 연결만 한다(파일은 담당자 폴더에 그대로)

데이터(티칭·설정·URDF·보정값·출력)는 원래 폴더(wheel_cell/, wheel_mount_sim/)에 남는다. 원래 폴더의 같은 이름
파일은 호환용 연결이라 예전 `import process` 같은 코드도 같은 모듈 객체를 쓴다.
Isaac Sim 모듈(pxr, omni)이 필요하므로 SimulationApp을 만든 뒤 import한다.
"""
