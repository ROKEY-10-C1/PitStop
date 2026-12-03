"""runs.jsonl → summary.md (Isaac 없이도 돈다).

    python3 summarize.py results/<폴더> [results/<폴더> ...]     # 여러 폴더를 합쳐 요약하면 첫 폴더에 쓰지 않고 출력만
"""
import json
import os
import sys
from collections import Counter


def workers(folder):
    """폴더 자신과 동시 실행 작업자 폴더(w1, w2, ...)."""
    subs = sorted(d for d in os.listdir(folder) if d[:1] == "w" and d[1:].isdigit()) if os.path.isdir(folder) else []
    return [folder] + [os.path.join(folder, d) for d in subs]


def load(folder):
    out = []
    for directory in workers(folder):
        path = os.path.join(directory, "runs.jsonl")
        if os.path.exists(path):
            with open(path) as f:
                out += [json.loads(line) for line in f if line.strip()]
    return sorted(out, key=lambda r: (r.get("run") or 0))


def stats(values):
    v = sorted(x for x in values if isinstance(x, (int, float)))
    if not v:
        return "–"
    p95 = v[min(len(v) - 1, int(round(.95 * (len(v) - 1))))]
    return "%.3f / %.3f / %.3f (n %d)" % (v[len(v) // 2], p95, v[-1], len(v))


def rows(runs):
    for run in runs:
        for corner, c in sorted(run.get("corners", {}).items()):
            yield run, corner, c


def render(runs, meta=None):
    lines = ["# 체결 파트 반복 시험 요약", ""]
    if meta:
        m, b = meta.get("map", {}), meta.get("bench", {})
        lines += ["- 시작: %s, 모드: %s, 회수: %s/%s" % (meta.get("started"), meta["args"].get("corners"),
                                                     len(runs), meta["args"].get("runs")),
                  "- map: `%s` %s%s" % (m.get("commit", "")[:8], m.get("subject", ""),
                                        " (수정 %d개 파일)" % len(m["dirty"]) if m.get("dirty") else "")]
        if b:
            lines.append("- bench: `%s`%s" % (b.get("commit", "")[:8] or "(커밋 전)",
                                             " (수정 %d개 파일)" % len(b["dirty"]) if b.get("dirty") else ""))
        lines.append("")
    conditions = Counter(condition(r) for r in runs if r.get("corners"))
    if conditions:
        lines += ["- 조건: " + ", ".join("%s ×%d회" % kv for kv in conditions.items()), ""]
    lines += render_gains(runs)
    all_rows = list(rows(runs))
    if not all_rows:
        return "\n".join(lines + ([] if any(r.get("step_test") for r in runs) else ["기록 없음"])) + "\n"
    ok = [r for r in all_rows if r[2].get("result") == "done"]
    lines += ["## 결과", "", "| 코너 | 성공 / 시도 | 실패 사유 |", "|---|---:|---|"]
    for corner in sorted({r[1] for r in all_rows}):
        mine = [r for r in all_rows if r[1] == corner]
        fails = Counter(str(r[2].get("result")) for r in mine if r[2].get("result") != "done")
        lines.append("| %s | %d / %d | %s |" % (corner, sum(r[2].get("result") == "done" for r in mine), len(mine),
                                              ", ".join("%s ×%d" % kv for kv in fails.items()) or "–"))
    lines.append("| 전체 | %d / %d | |" % (len(ok), len(all_rows)))
    measured = [r for r in ok if (r[2].get("seat_truth") or {}).get("max_position_mm") is not None
                and r[2].get("seat_limit_mm") is not None]
    if measured:
        within_limit = sum(r[2]["seat_truth"]["max_position_mm"] <= r[2]["seat_limit_mm"] for r in measured)
        lines += ["", f"참값 안착 기준 통과 {within_limit}/{len(all_rows)} 코너 "
                  f"(완료 후 기준 초과 {len(measured) - within_limit}, 완료한 건 중 미계측 {len(ok) - len(measured)})"]
    lines += ["", "## 허브각(스터드 12시 기준)별 성공", "", "| \\|허브각−12시\\| | 성공 / 시도 |", "|---|---:|"]
    for lo in range(0, 36, 6):
        mine = [r for r in all_rows if lo <= abs(r[2].get("hub_from_top_deg", 99)) < lo + 6 + (lo == 30)]
        if mine:
            lines.append("| %d–%d° | %d / %d |" % (lo, lo + 6, sum(r[2].get("result") == "done" for r in mine),
                                                  len(mine)))
    g = lambda key, sub: [((r[2].get(key) or {}).get(sub)) for r in all_rows]   # noqa: E731
    lines += ["", "## 오차(참값 기준, 중앙 / p95 / 최대)", "",
              "| 항목 | 값 |", "|---|---|",
              "| 비전 스터드 끝 최대 오차 (mm) | %s |" % stats(g("vision", "max_mm")),
              "| 비전 횡방향 최대 오차 (mm) | %s |" % stats(g("vision", "lateral_max_mm")),
              "| 비전 축 방향 평균 오차 (mm) | %s |" % stats([abs(x) for x in g("vision", "axial_mean_mm") if x is not None]),
              "| 비전 축 오차 (°) | %s |" % stats(g("vision", "axis_deg")),
              "| 비전 위상 오차 (°) | %s |" % stats(g("vision", "phase_deg")),
              "| 진입(RUN_DOWN 직전) 너트−스터드 끝 최대 (mm) | %s |" % stats(g("entry", "max_position_mm")),
              "| 안착(RETRACT 직전) 너트−시트 최대 (mm) | %s |" % stats(g("seat_truth", "max_position_mm")),
              "| 체결 명령 → 완료 (s) | %s |" % stats([r[2].get("tighten_s") for r in ok]),
              "| 휠 가조립 축 방향 틈, 체결 명령 시 (mm) | %s |" % stats([abs(x) for x in g("seat", "axial_mm") if x is not None]),
              "| 휠 가조립 기울기, 체결 명령 시 (°) | %s |" % stats(g("seat", "tilt_deg")),
              "| 휠 축 방향 틈, 체결 완료 후 (mm) | %s |" % stats([abs(x) for x in g("wheel_final", "axial_mm") if x is not None]),
              "| 휠 기울기, 체결 완료 후 (°) | %s |" % stats(g("wheel_final", "tilt_deg")),
              "", "비전 시도 횟수: %s" % dict(Counter(g("vision", "attempts"))), ""]
    traces = [r[2]["vision_trace"] for r in all_rows if r[2].get("vision_trace")]
    attempts = [a for trace in traces for a in trace["attempts"]]
    if attempts:
        frames = [f for attempt in attempts for f in attempt["frames"]]
        first_attempts = [a for a in attempts if a["attempt"] == 1]
        first_agreed = sum(a["consensus"]["agreed"] for a in first_attempts)
        recovered = sum(f["recovered_studs"] > 0 for f in frames)
        lines += ["## 스터드 재검출", "",
                  f"- 첫 촬영 합의 {first_agreed}/{len(first_attempts)} 코너",
                  f"- 깊이 재검출로 5점 정합 {recovered}/{len(frames)} 프레임",
                  "- 프레임 처리 시간 (ms, 중앙 / p95 / 최대) " + stats([f["processing_ms"] for f in frames]),
                  ""]
    phases = (("entry", "진입"), ("seat_begin", "안착 단계 시작"),
              ("seat_truth", "너트 고정 시점"), ("seat_after_retract", "후퇴·PARK 뒤"))
    if any(g(key, "max_axial_mm").count(None) < len(all_rows) for key, _ in phases):
        lines += ["## 너트별 오차의 최대값 (mm, 중앙 / p95 / 최대)", "",
                  "| 시점 | 참값 축 | 참값 횡 | 비전 목표 축 | 비전 목표 횡 |",
                  "|---|---|---|---|---|"]
        for key, label in phases:
            columns = ("max_axial_mm", "max_lateral_mm", "vision_max_axial_mm", "vision_max_lateral_mm")
            lines.append("| " + " | ".join([label, *(stats(g(key, column)) for column in columns)]) + " |")
        lines.append("")
    lines += render_phases(all_rows)
    lines += ["## 회별", "", "| 회 | 시드 | 코너 | 허브각 | 12시 기준 | 결과 | 비전 시도·프레임 | 비전 최대 (mm) | 진입 (mm) | 안착 (mm) | 메시지 |",
              "|---:|---:|---|---:|---:|---|---|---:|---:|---:|---|"]
    for run, corner, c in all_rows:
        frames = Counter(f.split(":")[1].split("/")[0] for f in c.get("frames", []) if ":" in f)
        lines.append("| %s | %s | %s | %s | %s | %s | %s %s | %s | %s | %s | %s |" % (
            run.get("run"), run.get("seed"), corner, c.get("hub_deg"), c.get("hub_from_top_deg"), c.get("result"),
            (c.get("vision") or {}).get("attempts", "–"), dict(frames) or "", (c.get("vision") or {}).get("max_mm", "–"),
            (c.get("entry") or {}).get("max_position_mm", "–"), (c.get("seat_truth") or {}).get("max_position_mm", "–"),
            (c.get("message") or "")[:80].replace("|", "/")))
    return "\n".join(lines) + "\n"


TRACKED = ("ALIGN", "ENGAGE", "RUN_DOWN", "SEAT", "RETRACT")


def render_gains(runs):
    """게인 후보·값과 스텝 응답(있으면)."""
    first = next((r for r in runs if r.get("gains")), None)
    if first is None:
        return []
    lines = ["## 체결 로봇 관절 게인", "", f"후보 `{first.get('gain_profile', 'asset')}`", "",
             "| 로봇 | 관절 | 형식 | Kp | Kd | ζ | ωn (rad/s) | 최대 힘 |", "|---|---|---|---:|---:|---:|---:|---:|"]
    for side, joints in sorted(first["gains"].items()):
        for joint, g in joints.items():
            lines.append("| %s | %s | %s | %s | %s | %s | %s | %s |" % (
                side, joint, g.get("type"), g.get("kp"), g.get("kd"), g.get("zeta"), g.get("wn_rad_s"),
                g.get("max_force")))
    for side, v in sorted((first.get("gains_physx") or {}).items()):
        lines.append("- PhysX 적용 값 %s (도 단위, joint_1~6): 이전 Kp %s · Kd %s → 적용 Kp %s · Kd %s" % (
            side, v["before"]["kp"], v["before"]["kd"], v["after"]["kp"], v["after"]["kd"]))
    lines.append("")
    tests = [r["step_test"] for r in runs if r.get("step_test")]
    if tests:
        t0 = tests[0]
        lines += ["## 스텝 응답 (%.1f°, 기록 %.2f s, %d회 중앙값)" % (t0["amplitude_deg"], t0["hold_s"], len(tests)), "",
                  "| 로봇 | 관절 | 방향 | 상승 (ms) | 정착 2% (ms) | 오버슈트 (%) | 정상상태 오차 (°) | 정지 속도 흔들림 (°/s) | 다른 관절 최대 (°) |",
                  "|---|---|---|---:|---:|---:|---:|---:|---:|"]
        for side in sorted(t0["joints"]):
            for joint in t0["joints"][side]:
                for way in ("up", "down"):
                    def med(key):
                        v = sorted(x for x in (t["joints"][side].get(joint, {}).get(way, {}).get(key) for t in tests)
                                   if isinstance(x, (int, float)))
                        return "–" if not v else ("%.4g" % v[len(v) // 2])
                    lines.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
                        side, joint, "+" if way == "up" else "복귀", med("rise_ms"), med("settle_ms"),
                        med("overshoot_pct"), med("steady_error_deg"), med("velocity_ripple_deg_s"),
                        med("coupling_max_deg")))
        lines.append("")
    return lines


def render_phases(all_rows):
    """상태별 시간과 제어 스텝 추종 오차(지령 FK 플랜지 − 실제 플랜지)."""
    durations = {}
    for _, _, c in all_rows:
        states = c.get("states") or []
        for (a, t0), (_, t1) in zip(states, states[1:]):
            durations.setdefault(a, []).append(t1 - t0)
    tracked = [c.get("tracking") for _, _, c in all_rows if c.get("tracking")]
    if not durations and not tracked:
        return []
    lines = ["## 단계별 시간·추종 오차 (중앙 / p95 / 최대)", "",
             "| 상태 | 시간 (s) | 제어 스텝 수 | 추종 오차 최대 (mm) | 추종 오차 마지막 (mm) | 진입 위치 오차 마지막 (mm) |",
             "|---|---|---|---|---|---|"]
    order = [s for s in ("SETTLE", "APPROACH", *TRACKED, "PARK", "VERIFY") if s in durations or
             any(s in t for t in tracked)]
    for state in order:
        rows_ = [t.get(state, {}) for t in tracked]
        pick = lambda key: [r.get(key) for r in rows_]   # noqa: E731
        lines.append("| %s | %s | %s | %s | %s | %s |" % (
            state, stats(durations.get(state, [])), stats(pick("n")), stats(pick("track_max_mm")),
            stats(pick("track_last_mm")), stats(pick("position_last_mm"))))
    lines.append("")
    return lines


def write(folder):
    meta = None
    for directory in workers(folder):
        meta_path = os.path.join(directory, "meta.json")
        if os.path.exists(meta_path):
            meta = json.load(open(meta_path))
            break
    text = render(load(folder), meta)
    with open(os.path.join(folder, "summary.md"), "w") as f:
        f.write(text)
    return text


def condition(run):
    """회의 시험 조건 한 줄: 체결 방식과 차 어긋남(AMR 기준)."""
    mode = {"vision": "비전", "truth": "참값"}.get(run.get("vision_mode"), "비전")
    e = run.get("car_error") or {}
    parts = []
    if any(e.get("offset_mm") or ()):
        parts.append("차 dx,dy %s mm" % ",".join("%+g" % v for v in e["offset_mm"]))
    if e.get("yaw_deg"):
        parts.append("yaw %+g°" % e["yaw_deg"])
    return mode + (" (" + ", ".join(parts) + ")" if parts else " (공칭)")


def render_conditions(folder):
    """하위 폴더마다 한 조건(같은 시드): --compare=vision, --sweep=hub."""
    names = [line.strip() for line in open(os.path.join(folder, "conditions.txt")) if line.strip()]
    lines = ["# 체결 조건 비교", "",
             "성공은 컨트롤러 완료이면서 참값 기준 안착 오차가 기준(0.7 mm) 이내인 코너다. "
             "시간은 체결 명령부터 완료까지의 물리 시간, 관측은 SETTLE 단계(비전이면 관측 자세 이동과 합의 포함)다.", "",
             "| 폴더 | 조건 | 성공 / 시도 | 첫 촬영 합의 | 재관측한 코너 | 명령→완료 s (중앙 / p95 / 최대) | "
             "SETTLE·관측 s | 접근 s | 진입 너트−스터드 mm | 안착 mm | 실패 사유 |",
             "|---|---|---:|---:|---:|---|---|---|---|---|---|"]
    for name in names:
        runs = load(os.path.join(folder, name))
        all_rows = list(rows(runs))
        if not all_rows:
            lines.append("| %s | – | 0 / 0 | | | | | | | | 기록 없음 |" % name)
            continue
        passed = [r for r in all_rows if ab_passed(r[2])]
        durations = {}
        for _, _, c in all_rows:
            states = c.get("states") or []
            for (a, t0), (_, t1) in zip(states, states[1:]):
                durations.setdefault(a, []).append(t1 - t0)
        visions = [r[2].get("vision") for r in all_rows if r[2].get("vision")]
        first = sum(v.get("attempts") == 1 for v in visions)
        again = sum((v.get("attempts") or 0) > 1 for v in visions)
        fails = Counter(str(r[2].get("result")) for r in all_rows if not ab_passed(r[2]))
        g = lambda key, sub: [(r[2].get(key) or {}).get(sub) for r in all_rows]   # noqa: E731
        lines.append("| %s | %s | %d / %d | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            name, condition(runs[0]), len(passed), len(all_rows),
            "%d/%d" % (first, len(visions)) if visions else "–", again if visions else "–",
            stats([r[2].get("tighten_s") for r in all_rows if r[2].get("result") == "done"]),
            stats(durations.get("SETTLE", [])), stats(durations.get("APPROACH", [])),
            stats(g("entry", "max_position_mm")), stats(g("seat_truth", "max_position_mm")),
            ", ".join("%s ×%d" % kv for kv in fails.items()) or "–"))
    return "\n".join(lines) + "\n"


def render_ab(folder):
    conditions = ("baseline", "recovery")
    baseline, recovery = [os.path.join(folder, name) for name in conditions]
    trial_rows = []
    metadata = []
    for directory in (baseline, recovery):
        trial_rows.append({(run["seed"], corner): data for run, corner, data in rows(load(directory))})
        path = os.path.join(directory, "meta.json")
        if os.path.isfile(path):
            with open(path) as src:
                metadata.append(json.load(src))
    lines = ["# 체결 비전 A/B 비교", "",
             "기준은 컨트롤러 완료와 참값 기준 최대 안착 오차 0.7 mm 이내다.", ""]
    if len(metadata) == 2:
        a, b = metadata
        if any(a.get(key) != b.get(key) for key in ("map", "bench", "scene")):
            lines += ["작업 트리 또는 장면 식별자가 달라 제어된 A/B 비교로 판정할 수 없다.", ""]
        lines += [f"map 커밋 `{a['map']['commit']}` · 체결 모드 `{a['args']['corners']}`", ""]
    lines += ["| 시드 | 코너 | 기준 | 재검출 |",
              "|---:|---|---|---|"]
    with open(os.path.join(folder, "seeds.txt")) as src:
        seeds = list(map(int, src))
    corners = ("FL", "FR", "RL", "RR") if metadata and metadata[0]["args"]["corners"] == "all" else ("FL", "FR")
    complete = passed_base = passed_recovery = false_base = false_recovery = 0
    for seed in seeds:
        for corner in corners:
            base, new = [group.get((seed, corner)) for group in trial_rows]
            lines.append(f"| {seed} | {corner} | {ab_corner(base)} | {ab_corner(new)} |")
            if base is not None and new is not None:
                complete += 1
                passed_base += ab_passed(base)
                passed_recovery += ab_passed(new)
                false_base += ab_false_done(base)
                false_recovery += ab_false_done(new)
    lines += ["", f"양쪽에서 기록된 코너 {complete}/{len(seeds) * len(corners)}. "
                  f"참값 기준 통과는 기준 {passed_base}/{complete} · 재검출 {passed_recovery}/{complete}.",
              f"`done`으로 보고된 안착 기준 초과는 기준 {false_base}건 · 재검출 {false_recovery}건."]
    return "\n".join(lines) + "\n"


def ab_passed(data):
    seat = (data.get("seat_truth") or {}).get("max_position_mm")
    return seat is not None and seat <= data.get("seat_limit_mm", .7) and data["result"] == "done"


def ab_false_done(data):
    seat = (data.get("seat_truth") or {}).get("max_position_mm")
    return data["result"] == "done" and seat is not None and not ab_passed(data)


def ab_corner(data):
    if data is None:
        return "미측정"
    status = data["result"] or "미완료"
    seat = (data.get("seat_truth") or {}).get("max_position_mm")
    if seat is None:
        return status
    detail = f"{status}, {seat:.3f} mm" + ("" if ab_passed(data) else " (기준 초과)")
    phase = (data.get("vision") or {}).get("phase_deg")
    elapsed = data.get("tighten_s")
    if phase is not None:
        detail += f", 위상 {phase:.3f}°"
    if elapsed is not None:
        detail += f", {elapsed:.2f} s"
    return detail


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--conditions":
        print(render_conditions(sys.argv[2]), end="")
        sys.exit(0)
    if len(sys.argv) == 3 and sys.argv[1] == "--ab":
        print(render_ab(sys.argv[2]), end="")
        sys.exit(0)
    folders = sys.argv[1:] or sorted(os.path.join("results", d) for d in os.listdir("results"))[-1:]
    if len(folders) == 1:
        print(write(folders[0]))
    else:
        print(render([r for d in folders for r in load(d)]))
