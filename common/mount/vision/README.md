# 장착 로봇 비전 (visual_pose_sim 복사본, 2026-11-30)

`visual_pose_sim/`(체결 로봇 손목 D455, 스터드 끝면 FASTEN_MODE)의 추정 코드를 장착 쪽에 맞게 고쳐 쓰려고 복사했다.
원본은 그대로 두고(담당자 코드), 여기서만 고친다. 복사한 원본: `da6c01c fix: 비전 RGB-D 캡처를 안정화한다`.

| 파일 | 원본 | 장착용으로 고칠 것 |
|---|---|---|
| `vision_config.py` (원본 `config.py`, cv2 안의 config와 이름이 겹쳐 바꿈) | 모드·기하·카메라 이름 | 장착 카메라(집기 위·허브 앞), WHEEL 모드 기하(체결 구멍 Ø13.4, PCD 114.3) |
| `pose_estimator.py` | FASTEN_MODE 추정 | WHEEL_MODE: 벨트 위 타이어의 구멍 5개 → 중심·회전각(구멍 위치). 개구부 후보(`cap_from_opening`) 재사용 |
| `evaluator.py` | 정답과 비교(72° 주기) | 장착 벤치 지표로 연결 |
| `capture_rgbd.py` | RGB-D 캡처 | 벤치에서 측정 순간에만 렌더 |

쓰는 곳: 반복 벤치 C 단계(`isaac/data/mount/bench`, [장착 오차](../../../docs/troubleshooting/mount_errors.md) 5절)에서
`MountSide.measure_pick`의 정답 자세 대신 이 추정값을 쓴다.

## 배치(2026-12-03)
Isaac 캡처 코드(`gripper_camera.py`·`laser_profiler.py`)는 `isaac/cell_runtime/mount/`로 옮겼다. 이 폴더에는 비전 노드(`services/vision/vision_service`)가 받은 영상으로 계산하는 순수 코드(`wrist_estimate`·`wheel_mode`·`stud_phase`·`pose_estimator`)만 둔다.
