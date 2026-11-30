# 장착·체결 IK Lula 통합 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 장착·체결 로봇 4대가 같은 Lula IK 모듈(`cn7_common/kinematics.py` `LulaArm`)로 관절 해를 구한다.

**Architecture:** `LulaArm`은 Lula 풀이기(`LulaKinematicsSolver`)를 감싸고, 장착 `MountSide`의 검증된 절차(시드 → Lula IK → refine → 1 mm·0.5° 거르기 → 가까운 해)를 옮긴 것이다. 풀이기는 주입할 수 있어 Isaac 없이 가짜 풀이기로 순수 시험한다. 장착은 `MountSide`가, 체결은 `FastenController.solve`·재장전 IK가 `LulaArm`을 부른다. Isaac 밖 도구는 수치 `Arm`을 그대로 쓴다.

**Tech Stack:** Python 3.11(Isaac 5.1), numpy, scipy, `isaacsim.robot_motion.motion_generation.LulaKinematicsSolver`, pytest(`~/.cn7/collector-venv/bin/python -m pytest`)

**Spec:** `docs/superpowers/specs/2026-11-30-lula-ik-unify-design.md`

## Global Constraints

- Isaac 안에서만 Lula를 import한다(지연 import). `cn7_common/kinematics.py`는 numpy·scipy만으로 import되어야 한다
- 수치 `Arm`(`cn7_common/cell/robot.py`)은 지우거나 바꾸지 않는다(`wheel_cell/build.py`, `map_fasten`, 최적화 벤치)
- 장착: 같은 시드·같은 입력이면 지금과 같은 해. 거르기 기준 위치 1 mm, 자세 0.5°, 시드 J1 −170°~170° 20° 간격, 무작위 n=40, Lula 허용 오차 위치 2e-4, 자세 2e-3
- 체결 Lula 설명 파일: cspace `joint_1~6`, `default_q` = `FastenController.park`, 충돌 구 없음, 끝 링크 `link6`
- `fastening.py`는 담당 팀원 코드: 고치기 전 `git pull`, 바꾸는 곳은 생성자 IK 한 줄·`solve`·재장전 `reload_at` 한 곳뿐
- Isaac 시험은 10.10.0.1 `~/cn7_build_claude`, 도메인 103(운영 셀 177·collector와 안 섞이게)
- 커밋 메시지 `feat:`/`fix:` + 한국어 문장, 이번 작업 파일만 골라 커밋(작업 트리에 다른 세션 변경 있음)

## Review Focus

- 체결 Lula가 지금과 다른 팔꿈치·손목 가지를 고름 → 같은 목표에서 지금 해와 관절 차이가 크면 `nearest`가 warm(지금 자세)에 가까운 해를 골라야 한다 (Task 1 `test_nearest_prefers_warm_branch`)
- Lula가 "ok"를 내지만 180° 뒤집힌 해 → 거른다 (Task 1 `test_flipped_solution_rejected`)
- 손이 닿지 않는 목표 → `nearest`가 `None`, 체결은 지금처럼 `RuntimeError` (Task 1 `test_unreachable_returns_none`)
- 캐리지 이동 뒤 베이스가 바뀜 → `set_base` 뒤 해가 새 베이스 기준 (Task 1 `test_set_base_moves_solution`)
- 체결 URDF ↔ Lula 모델 불일치(관절 순서·부호) → 무작위 200자세 FK 비교 (Task 3 Isaac 검증)

---

### Task 1: `LulaArm` 공용 모듈

**Files:**
- Create: `cn7_common/kinematics.py`
- Test: `cn7_common/tests/test_kinematics.py`

**Interfaces:**
- Produces:
  - `quat_wxyz(R: np.ndarray) -> np.ndarray` — Lula 자세 입력(w, x, y, z)
  - `class LulaArm(solver, lo: np.ndarray, hi: np.ndarray, rng: np.random.Generator, ee: str = "link6")`
  - `LulaArm.lula(description: str, urdf: str, lo, hi, rng, ee="link6") -> LulaArm` (classmethod, 여기서만 Lula import)
  - `set_base(R: np.ndarray, p: np.ndarray) -> None` — `solver.set_robot_base_pose(robot_position=p, robot_orientation=quat_wxyz(R))`
  - `fk(q) -> (R 3×3, p 3)`
  - `refine(q, Rt, pt, iters=6) -> np.ndarray` — 지금 `MountSide.refine` 그대로
  - `candidates(Rt, pt, warm, n=40) -> list[np.ndarray]` — 지금 `MountSide.candidates`의 Lula 부분(flange_pose·bias 변환 제외), 거른 해 목록. 거른 개수는 `self.rejected`
  - `nearest(Rt, pt, warm, key=None) -> np.ndarray | None` — 지금 `MountSide.solve` 규칙: `candidates(n=0)` 중 `max|q-warm| < .5`이고 key 없으면 첫 해, 아니면 `candidates(n=40)`에서 `key`(기본 `max|q-warm|`) 최소. 없으면 `None`

- [ ] **Step 1: 실패하는 시험 쓰기** — 가짜 풀이기 `FakeSolver`(수치 `Arm`으로 `compute_forward_kinematics(ee, q) -> (p, R)`, `compute_inverse_kinematics(ee, p, quat, warm_start, position_tolerance, orientation_tolerance) -> (q, ok)`, `set_robot_base_pose(...)`)를 시험 파일에 둔다. `Arm(ASSETS/"rs080n.urdf")`, ASSETS = `wheel_fasten_sim/assets`

```python
def test_nearest_reaches_target():           # 무작위 q0의 FK 자세를 목표로 → 위치 < 1 mm, 자세 < .5°
def test_nearest_prefers_warm_branch():      # 같은 목표, warm을 q0 근처로 주면 max|q-q0| < .5
def test_flipped_solution_rejected():        # FakeSolver가 첫 해를 손목 180° 뒤집어 ok=True로 내면 결과에 그 해가 없고 rejected >= 1
def test_unreachable_returns_none():         # 베이스에서 5 m 떨어진 목표 → nearest is None
def test_set_base_moves_solution():          # set_base(I, (1,0,0)) 뒤 같은 World 목표의 해 ≠ 베이스 원점일 때 해, fk 위치는 목표와 1 mm 안
def test_quat_wxyz_identity_and_z90():       # quat_wxyz(I) == (1,0,0,0); z 90° == (cos45, 0, 0, sin45)
```

- [ ] **Step 2: 실패 확인** — Run: `~/.cn7/collector-venv/bin/python -m pytest cn7_common/tests/test_kinematics.py -q` / Expected: `ModuleNotFoundError: cn7_common.kinematics`
- [ ] **Step 3: `cn7_common/kinematics.py` 구현** — 위 Interfaces 그대로. `candidates`의 J1 시드·무작위 시드·중복 제거(`max|q-c| > 1e-3`)는 `MountSide.candidates`와 같은 순서·같은 rng 호출 순서
- [ ] **Step 4: 통과 확인** — 같은 명령 / Expected: `6 passed`
- [ ] **Step 5: 커밋** — `feat: 장착·체결이 같이 쓸 Lula IK 모듈 LulaArm을 cn7_common에 둔다`

### Task 2: 장착 `MountSide`가 `LulaArm`을 쓴다

**Files:**
- Modify: `cn7_common/mount/side.py:33-34`(생성), `:58-62`(`set_base`), `:177-230`(`fk`·`refine`·`candidates`·`solve`)
- Test: `cn7_common/tests/test_common_pure.py`(기존 유지), Isaac 검증

**Interfaces:**
- Consumes: Task 1 `LulaArm.lula`, `set_base`, `fk`, `refine`, `candidates`, `nearest`
- Produces: `MountSide.fk/refine/candidates/solve` 시그니처 그대로(18곳 호출 그대로). `MountSide.ik`는 `LulaArm`(`.solver`로 원래 풀이기)

- [ ] **Step 1:** `self.ik = LulaArm.lula(K_DIR/"rmpflow/rs080n_robot_description.yaml", K_DIR/"rs080n_onrobot_rg2.urdf", LO, HI, self.rng)` — `self.rng`를 먼저 만들도록 생성 순서를 바꾼다(지금 rng 시드 그대로)
- [ ] **Step 2:** `set_base` → `self.ik.set_base(S.rot((0,0,1), self.yaw_deg), self.base)`; `fk`·`refine` → `self.ik` 위임; `candidates(R_G, o_G, warm, n)` → flange_pose·bias 변환 뒤 `self.ik.candidates(Rf, of, warm, n)`, 반환 `(good, (Rf, of))` 그대로; `solve` → 변환 뒤 `self.ik.nearest(...)`, `None`이면 지금처럼 `StopSide(..., "ik")`
- [ ] **Step 3: 순수 시험** — Run: `~/.cn7/collector-venv/bin/python -m pytest cn7_common/tests -q` / Expected: 모두 통과
- [ ] **Step 4: Isaac 장착 같은 해 확인** — 10.10.0.1 headless(도메인 103, `CN7_START=B`, 시퀀서 `CN7_ROS_DOMAIN=103 ./omnigraph/tools/cell_sequencer.sh`)로 바꾸기 전·후 각각 한 번: 로그 `장착 로봇 … link6 실측-FK`가 5 mm 안, 4바퀴 `judge:done`, 장착 단계 시간(로그) 전·후 차이 ±0.5 s 안
- [ ] **Step 5: 커밋** — `feat: 장착 로봇 IK를 공용 LulaArm으로 옮긴다(같은 해)`

### Task 3: 체결 로봇이 `LulaArm`을 쓴다

**Files:**
- Create: `wheel_fasten_sim/assets/rs080n_lula.yaml`
- Modify: `wheel_fasten_sim/fastening.py:270`(생성자), `:329-339`(`solve`), `:724-726`(`reload_at`)
- Create: `wheel_fasten_sim/tools/lula_check.py`(Isaac에서 도는 비교 스크립트)

**Interfaces:**
- Consumes: Task 1 `LulaArm.lula`, `nearest`, `fk`
- Produces: `FastenController.ik: LulaArm`(베이스 원점·단위 자세로 둠 — 목표를 지금처럼 베이스 좌표로 바꿔 넣는다). `self.arm`(수치 `Arm`)은 `fk`·관절 한계·속도용으로 남긴다

- [ ] **Step 1:** `rs080n_lula.yaml` — Isaac `Kawasaki/rs080n/rmpflow/rs080n_robot_description.yaml` 형식(`api_version: 1.0`, `cspace: [joint_1 … joint_6]`, `default_q`, `acceleration_limits` 40×6, `jerk_limits` 10000×6), `cspace_to_urdf_rules`·`collision_spheres` 없음
- [ ] **Step 2:** `lula_check.py` — Isaac PC에서: 무작위 관절 200개(`Arm.lower~upper`)로 `LulaArm.fk` vs `Arm.fk(zeros(3), q)[-1]` 차이 최대값 출력, 기준 0.1 mm·0.01°. 체결 티칭 목표(PARK FK 자세, 너트 5개 접근 자세)에서 `Arm.solve` 해와 `LulaArm.nearest` 해의 관절 차이 출력
- [ ] **Step 3: Isaac 실행** — `isaac_run.py`로 10.10.0.1에서 `lula_check.py` / Expected: FK 차이 < 0.1 mm·0.01°. 넘으면 여기서 멈추고 설명 파일·관절 순서를 고친다
- [ ] **Step 4:** `git pull` 후 `fastening.py` 수정 — 생성자에 `self.ik = LulaArm.lula(ASSETS/"rs080n_lula.yaml", ASSETS/"rs080n.urdf", self.arm.lower, self.arm.upper, np.random.default_rng(41))`; `solve`는 `q = self.ik.nearest(base.rotation.T @ rotation, base.rotation.T @ (position-base.xyz), warm=self.q)`, `None`이면 `fallback`과 상관없이 지금 메시지로 `RuntimeError`(fallback=True 때 더 많은 시드는 `nearest`의 n=40이 맡음), 손목 ±2π 고르기 그대로; `reload_at`도 `self.ik.nearest(…, warm=self.reload_pre)`, `None`이면 지금 `RuntimeError("Magazine insertion IK failed")`
- [ ] **Step 5: Isaac 셀 시험** — Task 2 Step 4와 같은 방식: 4바퀴 `tighten:done`, 재장전 성공, B 허가 시간이 기준 `choongman/data/2026-11-29_rail_cell_B`(run5 109.3 s)와 같은 조건의 바꾸기 전 실행 대비 ±5 % 안. 로그에 `Pose IK failed` 없음
- [ ] **Step 6: 커밋** — `feat: 체결 로봇 IK를 장착과 같은 Lula(LulaArm)로 바꾼다`

### Task 4: 문서

**Files:**
- Modify: `cn7_common/README.md`(kinematics 한 줄), `wheel_fasten_sim/README.md`(IK = Lula, Isaac 밖 도구는 `Arm`), `docs/PROGRESS.md`(검증 결과: FK 차이, 셀 시간 전·후)

- [ ] **Step 1:** 위 세 곳에 사실만 적는다(수치는 Task 2·3 검증 출력 그대로)
- [ ] **Step 2: 커밋 후 push** — `docs: 장착·체결 IK를 Lula 하나로 통합한 내용과 검증 결과를 적는다`, `git pull --rebase` 뒤 push
