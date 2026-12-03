# 개인 시험 (`lab/`)

통합 셀(`isaac/`, `common/`, `services/`)과 별개로 각자 시험 스크립트를 두는 곳이다(2026-12-02).

- 하위 폴더는 사람 또는 주제별로 만든다(예: `lab/mount_bench/`, `lab/fasten_vision/`).
- 통합 셀 코드는 `lab/`을 import하지 않는다. `lab/` 코드가 `common/`을 import해 쓰는 것은 된다.
- 공정 값을 바꾸려면 `lab/`에서 시험한 뒤 `common/`의 상수를 고친다. 통합 셀에 환경변수로 덮어쓰는 설정은 만들지 않는다.
- 결과·출력은 `lab/**/output/`(git 무시)에 둔다.
- 예전 단독 실행기·벤치·최적화·비전 데모는 git 이력에 있다: `git show c5196dd:<경로>` (예: `wheel_mount_sim/mount_test.py`,
  `wheel_fasten_sim/main.py`, `vision_alignment_demo/`). 꺼내 쓰려면 `lab/` 아래로 복사하고 import 경로를 `common.*`로 고친다.
