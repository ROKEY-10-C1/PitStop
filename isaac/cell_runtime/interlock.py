"""레일 셀 인터록 판정(순수 함수, Isaac 없이 시험). plant.CellPlant가 상태를 모아 부른다.

공정 규칙(AGENTS.md, docs/PROCESS_SCENARIO.md):
- 장착 캐리지: 전륜은 P+, 후륜은 P0에서 허브 작업. 체결 캐리지: 전륜은 F, 후륜·재장전은 R.
- 같은 레일의 장착·체결 베이스는 이동 전후 모두 min_gap(2.5 m) 이상, 장착이 항상 -x 쪽.
- 캐리지는 그 쪽 로봇이 쉬고 팔이 차 통과 영역 밖일 때만 움직인다.
- 출차는 4륜 장착·후륜 체결이 끝나고 모든 팔이 차 통과 영역 밖일 때.

팔 위치(arm_clear_y)는 PhysX 조회라 비싸다: 필요할 때만 부르도록 호출 가능한 값으로 받는다.
"""
CAR_CLEAR_Y = 1.06 + .05             # 차 통과 영역 |y| < 1.06 m + 여유: 이 밖이면 팔이 비켜난 것

# 장착 로봇이 이 단계를 마쳤으면 허브에 있지 않다(캐리지 이동 가능)
MOUNT_AWAY = (None, "prepare", "wait_tire", "pick", "release", "home", "judge")
# 캐리지 이동과 겹쳐도 되는 장착 작업: judge는 휠만 지켜보고, home은 관절 이동, stage는 타이어를 든 채 이동
MOUNT_MOVABLE_JOBS = ("judge", "home", "stage")
# 장착 로봇이 그 바퀴를 놓았다고 보는 마지막 단계
MOUNT_RELEASED = ("release", "home", "judge")


def mount_need(wheel):
    """장착 캐리지가 그 바퀴 허브 작업을 할 위치."""
    return "P+" if wheel.startswith("F") else "P0"


def fasten_need(wheel, step):
    """체결 캐리지가 그 작업을 할 위치(F 전륜, R 후륜·재장전)."""
    return "R" if step == "reload" or wheel.startswith("R") else "F"


MOUNTED = "mounted"                  # 장착 판정 결과 중 체결해도 되는 값(isaac/cell_runtime/mount/side.py judge)


def mount_failed(result):
    """그 바퀴의 장착 결과가 이미 나왔는데 장착이 아닌가(stopped: …, not_mounted). 결과가 없으면 아직 모른다."""
    return result is not None and result != MOUNTED


def wheel_released(result, station_name, wheel, last, arm_y):
    """장착 로봇이 그 바퀴를 놓았고(장착 판정 통과 또는 놓기 뒤 단계) 팔이 차 통과 영역 밖인가.

    result: 그 바퀴의 장착 결과(없으면 None). 장착이 실패해도 결과는 남으므로 결과가 있다는 것만으로
    놓았다고 보지 않는다: 집기 실패 뒤 휠 없는 허브를 체결하던 문제(2026-12-02 opt_check3 FL·FR)."""
    if result is not None:
        return result == MOUNTED
    if station_name != wheel or last not in MOUNT_RELEASED:
        return False
    return arm_y() >= CAR_CLEAR_Y


def hub_ready(kind, wheel, step, stationary, mount_pos, fasten_pos, released):
    """그 로봇(kind "mount"|"fasten")이 그 바퀴의 허브 쪽 작업을 지금 할 수 있는가.
    mount_pos·fasten_pos: 그 쪽 캐리지 위치(이동 중이면 None). released: wheel_released 결과를 주는 호출."""
    if not stationary:
        return False
    if kind == "mount":
        return mount_pos == mount_need(wheel)
    if step != "reload" and not released():
        return False                         # 장착 로봇이 그 바퀴를 놓고 팔이 차 옆을 벗어난 뒤
    return fasten_pos == fasten_need(wheel, step)


def gap_ok(cfg, mount_x, fasten_x, mount_target=None, fasten_target=None, mount_to=None, fasten_to=None):
    """같은 레일의 두 베이스가 지금·가는 중·가려는 위치 모두에서 min_gap 이상 떨어지고 장착이 -x 쪽인가.
    cfg: rail_config()(p0_x, fasten_p0_x, positions, fasten_positions, min_gap). *_x: 캐리지 이동량(원점 기준)."""
    pos, fpos = cfg["positions"], cfg["fasten_positions"]
    mounts = [mount_x] + [pos[p] for p in (mount_target, mount_to) if p is not None]
    fastens = [fasten_x] + [fpos[p] for p in (fasten_target, fasten_to) if p is not None]
    worst = (cfg["fasten_p0_x"] + min(fastens)) - (cfg["p0_x"] + max(mounts))
    return worst >= cfg.get("min_gap", 2.5) - 1e-6


def fasten_idle(state, operation, return_to_park):
    """체결 로봇이 캐리지를 옮겨도 되는 상태(쉬는 중, 재장전 끝, 또는 PARK로 돌아가는 체결 끝)."""
    return state == "IDLE" or (state == "DONE" and (operation == "reload" or return_to_park))


def can_move_rail(fault, ready, moving, busy, job, last, lifted, arm_y):
    """(ok, 사유). 장착 캐리지를 지금 움직여도 되는가. 체결 로봇은 다른 캐리지라 간격만 본다(gap_ok)."""
    if fault:
        return False, "fault"
    if not ready:
        return False, "not_ready"
    if moving:
        return False, "moving"
    if busy and job not in MOUNT_MOVABLE_JOBS:
        return False, "mount_busy"
    if job == "stage" and not lifted:
        return False, "mount_busy"           # stage: 타이어가 가이드 위로 올라간 뒤에 출발
    if last not in MOUNT_AWAY:
        return False, "mount_at_hub"
    if (job == "home" or last == "release") and arm_y() < CAR_CLEAR_Y:
        return False, "arm_not_clear"
    return True, ""


def can_leave(fault, docked, busy, results, fasten, arm_ys):
    """(ok, 사유). 차가 B를 떠나도 되는가(완료·안전·적재 유지).
    results: 바퀴별 장착 판정 목록을 주는 호출. fasten: [(state, operation, corner)]를 주는 호출(앞 조건을 통과해야
    체결 작업이 정해져 있다). arm_ys: 팔별 |y|를 주는 호출 목록."""
    if fault:
        return False, "fault"
    if not docked:
        return False, "not_docked"
    if busy:
        return False, "mount_busy"
    if not all(r == "mounted" for r in results()):
        return False, "mount"
    # 후륜 체결 뒤 R에서 다음 차 전륜용 재장전까지 끝나면(DONE·reload, 코너는 후륜 그대로) 팔이 차 통과 영역 밖인
    # 순간 출발한다(2026-12-05 차 여러 대: 재장전은 차가 B에 있을 때 한다, common/cell/process.py next_reload)
    if not all(s == "DONE" and op == "reload" and corner.startswith("R") for s, op, corner in fasten()):
        return False, "fasten"
    if any(y() < CAR_CLEAR_Y for y in arm_ys):
        return False, "arm_not_clear"
    return True, ""


TELEPORT_LIFT_TOL = .01   # m: 리프트가 entry보다 이만큼 넘게 올라가 있으면 순간이동 거절(차 밑에 들어가 있을 수 있음)


def can_teleport(physical, carried, lift, lift_entry):
    """AGV 순간이동(주문 시작 때 충전 칸 → 출발점, 2026-12-05) 거절 사유, 허용이면 None.
    빈 AGV가 운동학 상태로 서 있을 때만 옮긴다: 차를 실었거나 B 물리 설비와 교대 중이거나 리프트가 올라가 있으면 거절."""
    if physical:
        return "B 물리 설비와 교대 중"
    if carried is not None:
        return "차를 싣고 있음"
    if lift - lift_entry > TELEPORT_LIFT_TOL:
        return "리프트가 올라가 있음 (%.3f m)" % lift
    return None


def gate_clear(b_agv_x, exit_x, plant_ready):
    """다음 AGV가 게이트를 지나도 되는가(/cell/gate_clear, 2026-12-05 AGV 3대 주문 공정).
    b_agv_x: B를 마지막으로 쓴 AGV의 x(None = 아직 아무도 안 씀 → 설비 준비만 본다). 그 AGV가 출차 지점 exit_x를
    지났고 B 설비가 다음 차를 받을 수 있을 때 True."""
    if not plant_ready:
        return False
    return b_agv_x is None or b_agv_x >= exit_x
