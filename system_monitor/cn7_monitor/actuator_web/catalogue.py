"""Reviewed source metadata, UI units, and documented comparisons. Never simulated live data."""
COMMIT = "a9ee769769caae6a5329a1d1bf060a887c178d58"
GITHUB = f"https://github.com/ROKEY-10-C1/cn7-map/blob/{COMMIT}/"
MOUNT = "cn7_common/mount/"
FASTEN = "wheel_fasten_sim/fastening.py"

def param(key, name, value, unit, step, low, high, stage, source, variable, explanation,
          *, mode="code", env=None, native_scale=1, old=None):
    return dict(key=key, name=name, default=value, unit=unit, step=step, min=low, max=high,
                stage=stage, source=source, variable=variable, explanation=explanation,
                mode=mode, env=env, native_scale=native_scale, old=old)

PARAMETERS = {
    "fasten": [
        param("spindle_rpm", "너트 최고 회전 속도", 240, "RPM", 10, 1, 1000, "tighten", FASTEN,
              "Settings.spindle_deg_s", "최고 회전 속도. 남은 회전수가 줄면 자동 감속합니다. 내부 값은 RPM × 6인 도/초입니다.", native_scale=6, old=120),
        param("joint_ratio", "로봇 관절 이동 속도 비율", 70, "%", 5, 5, 100, "move", FASTEN,
              "FastenController.move: .70 * arm.speed", "로봇 모델의 관절 속도 한계에 적용하는 비율입니다. 실제 도달 속도는 별도 측정합니다.", native_scale=.01, old=55),
        param("min_move_s", "짧은 이동의 최소 배정 시간", 1.2, "초", .1, .1, 10, "move", FASTEN,
              "FastenController.move: max(1.2, ...)", "이동 각도가 작아도 이 시간보다 짧게 계획하지 않습니다.", old=1.6),
        param("settle_s", "관절 이동 후 확인 대기", .35, "초", .05, 0, 5, "move", FASTEN,
              "FastenController.move: duration + .35", "계획한 이동이 끝난 뒤 실제 관절이 따라올 시간을 둡니다."),
        param("align_step_mm", "정렬 목표의 최대 이동 간격", 6, "mm/명령", .5, .1, 20, "align", FASTEN,
              "FastenController.feed: ALIGN", "한 번에 갱신하는 목표 위치의 상한입니다. 실제 이동 속도를 뜻하지 않습니다.", native_scale=.001, old=4),
        param("entry_step_mm", "진입·체결 목표의 이동 간격", 4, "mm/명령", .5, .1, 20, "tighten", FASTEN,
              "FastenController.feed: ENGAGE / RUN_DOWN / SEAT", "나사봉 진입과 체결 중 목표 위치의 최대 변화입니다.", native_scale=.001),
        param("retract_step_mm", "후퇴 목표의 최대 이동 간격", 8, "mm/명령", .5, .1, 30, "retract", FASTEN,
              "FastenController.feed: RETRACT", "공구가 뒤로 빠질 때 목표 위치를 바꾸는 간격입니다.", native_scale=.001, old=4),
        param("control_hz", "위치 제어 명령 갱신 횟수", 30, "회/초", 5, 1, 240, "align", FASTEN,
              "Settings.control_period", "기본 주기는 1/30초입니다. 물리 계산 240 Hz와 구별합니다.", mode="setting"),
        param("pitch_mm", "나사 한 바퀴당 전진 거리", 1.5, "mm/회전", .1, .1, 5, "tighten",
              "cn7_common/cell/fitment.py", "PITCH", "나사 규격입니다. 속도 실험에서 바꾸지 않는 기준값입니다.", mode="fixed", native_scale=.001),
    ],
    "mount": [
        param("swing_ratio", "타이어를 든 회전 속도 비율", 70, "%", 5, 5, 100, "transfer", MOUNT+"control_base.py",
              "SWING_SPEED / MOUNT_SWING_SPEED", "관절 1번을 중심으로 타이어를 옮깁니다. 과거 60% 비교 결과와 현재 70% 기본값을 구분합니다.", mode="env", env="MOUNT_SWING_SPEED", native_scale=.01),
        param("stand_ratio", "타이어를 세우는 속도 비율", 45, "%", 5, 5, 100, "transfer", MOUNT+"control_base.py",
              "Profile.transfer", "타이어를 세우는 자세 변경 속도입니다. 빨라지면 집게 안 미끄러짐을 함께 봅니다.", native_scale=.01),
        param("empty_ratio", "빈 집게 이동 속도 비율", 80, "%", 5, 5, 100, "home", MOUNT+"control_base.py",
              "EMPTY_SPEED", "타이어를 잡지 않은 접근과 복귀에 사용하는 속도입니다.", native_scale=.01),
        param("descend_mm_s", "타이어를 잡으러 내려가는 속도", 250, "mm/초", 10, 5, 1000, "pick", MOUNT+"side_pick.py",
              "PickSteps.pick: move_line(..., .25)", "단축 프로필의 직선 하강 속도입니다.", native_scale=.001),
        param("lift_mm", "회전 전 들어 올리는 높이", 250, "mm", 10, 50, 500, "transfer", MOUNT+"side_pick.py",
              "PickSteps.pick: self.up", "뒤 타이어와 공급 장치를 피해 먼저 위로 들어 올리는 높이입니다. 속도가 아닌 경로 설정입니다." ,native_scale=.001),
        param("approach_mm_s", "허브 앞 자유 접근 속도", 100, "mm/초", 5, 5, 300, "insert", MOUNT+"side_insert.py",
              "InsertSteps.insert: move_line(..., .100)", "바퀴가 허브에 닿기 전 접근 속도입니다. 접촉 뒤 힘 제어와 구별합니다.", native_scale=.001),
        param("insert_mm_s", "힘 제어 삽입의 이동 기준", 20, "mm/초", 1, 1, 60, "insert", MOUNT+"side_insert.py",
              "InsertSteps.insert: force_insert(v=.020)", "실제 전진량은 누르는 힘 오차에 따라 바뀝니다. 항상 이 속도로 밀지 않습니다.", native_scale=.001),
        param("press_n", "바퀴를 밀어 넣는 목표 힘", 145, "N", 5, 10, 400, "insert", MOUNT+"params.py",
              "PRESS_FORCE", "위치만 밀어붙이지 않고 목표 힘에 맞춰 이동량을 조정합니다."),
        param("grip_hold_s", "집게가 닿은 뒤 잡고 기다리기", 1.2, "초", .1, .1, 4, "pick", MOUNT+"control_base.py",
              "GRIP_HOLD", "집게가 멈춘 뒤 타이어를 안정적으로 잡도록 기다리는 시간입니다."),
        param("grip_min_n", "들기 전에 필요한 최소 집는 힘", 200, "N", 10, 10, 2000, "pick", MOUNT+"control_base.py",
              "GRIP_MIN_N", "이 값보다 약하면 다시 잡고, 그래도 부족하면 빈손으로 출발하지 않습니다."),
        param("near_gain", "거의 다 끼운 뒤 보정 크기", .1, "배", .05, .01, 1, "insert", MOUNT+"control_base.py",
              "SEAT_GAIN", "마지막 구간에서 앞뒤로 흔들리지 않도록 보정 크기를 줄입니다."),
        param("force_band_pct", "목표 힘 근처의 추가 보정 정지 범위", 5, "%", 1, 1, 20, "insert", MOUNT+"control_base.py",
              "SEAT_BAND", "목표 힘의 ±이 범위 안에서는 추가 위치 보정을 멈춥니다.", native_scale=.01),
        param("retract_far_mm_s", "바퀴에서 떨어진 뒤 후퇴 속도", 500, "mm/초", 10, 10, 1000, "retract", MOUNT+"side.py",
              "release_retract: move_line(..., .50)", "처음 40 mm는 100 mm/초로 물러나고, 그 뒤에 적용하는 속도입니다.", native_scale=.001),
        param("laser_passes", "안정 여부를 확인할 최대 정렬 횟수", 5, "회", 1, 2, 10, "align", MOUNT+"control_base.py",
              "LASER_MAX_PASSES / MOUNT_LASER_MAX_PASSES", "현재 센서는 부품 좌표에 오차를 더한 모사입니다. 실제 레이저 측정 결과가 아닙니다.", mode="env", env="MOUNT_LASER_MAX_PASSES"),
    ],
}

STAGES = {
    "fasten": [{"id":a,"name":b} for a,b in [("move","접근·이동"),("align","위치 맞춤"),("tighten","너트 체결"),("retract","분리·후퇴")]],
    "mount": [{"id":a,"name":b} for a,b in [("pick","타이어 잡기"),("transfer","들기·운반"),("align","위치 맞춤"),("insert","밀어 끼우기"),("retract","놓기·후퇴"),("home","복귀")]],
}
REFERENCES = [
    dict(id="fasten_path", robot="fasten", name="체결 로봇 동선 개선", type="documented", scope="과거 B→C 단독 체결 · 235 mm 공구",
         before=69.50, after=46.03, unit="초", labels=["앞바퀴 체결 구간","차량 이동·너트 보충 구간","뒷바퀴 체결 구간"],
         before_segments=[25.96,19.04,24.50], after_segments=[18.52,9.45,18.06],
         note="단계 경계 시각에서 계산한 구간 길이입니다. 너트 20개 결합 유지. 회전 속도 변경 하나의 효과가 아닙니다.",
         source=GITHUB+"wheel_fasten_sim/README.md"),
    dict(id="fasten_compute", robot="fasten", name="Fabric 계산 처리 비교", type="documented", scope="과거 헤드리스 · 235 mm 공구 · 조건별 1회",
         before=145.09, after=122.33, unit="초", labels=["제어 처리","물리 단계 처리","기타"],
         before_segments=[17.59,127.13,.37], after_segments=[18.27,103.64,.42],
         note="실제 컴퓨터 실행 시간 비교입니다. 시뮬레이션 작업 시간은 양쪽 모두 33.15초입니다. 모터 속도 개선과 구별합니다.",
         source="https://www.notion.so/4275749b05438016b0c9f9f089456bb1"),
    dict(id="mount_path", robot="mount", name="장착 단계별 동선 개선", type="documented", scope="과거 두 손가락 집게 · 셀 단축 프로필",
         before=65.2, after=25.1, unit="초", labels=["바퀴 하나의 전체 작업"], before_segments=[65.2], after_segments=[25.1],
         note="여러 경로와 대기를 함께 바꾼 비교입니다. 이후 안정성 기능을 추가한 시험은 28~32초이며, 최신 세 손가락 구조의 시간은 아닙니다.",
         source=GITHUB+"wheel_mount_sim/docs/troubleshooting/장착로봇팔_트러블슈팅.md#L194"),
    dict(id="mount_return", robot="mount", name="빈 집게 복귀 경로 개선", type="documented", scope="과거 셀 단축 프로필 · TS-19",
         before=8.5, after=4.9, unit="초", labels=["빈 집게 복귀"], before_segments=[8.5], after_segments=[4.9],
         note="빈 집게 속도 비율 80%와 두 복귀 동작을 연결한 결과입니다. 속도 비율 하나의 단독 효과로 해석하지 않습니다.",
         source=GITHUB+"wheel_mount_sim/docs/troubleshooting/장착로봇팔_트러블슈팅.md#L200"),
]

def catalogue():
    return dict(commit=COMMIT, github=GITHUB, parameters=PARAMETERS, stages=STAGES, references=REFERENCES,
                robots={"fasten":"체결 로봇", "mount":"장착 로봇"},
                mappings={"env":"환경변수로 적용 가능", "setting":"제어기 설정 연결 필요", "code":"코드 상수 · 연결 작업 필요", "fixed":"규격 기준값 · 변경 안 함"})
