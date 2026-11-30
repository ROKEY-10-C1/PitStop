"""Resumable coarse-to-fine search and measured result export."""
import csv
import hashlib
import itertools
import json
import statistics
import time

import numpy as np


def key(config):
    return hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()[:12]


def save(path, obj):
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
    tmp.replace(path)


def score(row):
    joints = row["joint_travel_deg"]
    return (row["sim_s"], sum(joints), max(joints),
            -(row.get("min_lane_clearance_mm") or row["ready_lane_clearance_mm"]), row["tcp_travel_m"])


def ranked(rows):
    unique = {}
    for row in sorted((r for r in rows if r["kind"] == "candidate" and r["success"]), key=score):
        canonical = dict(row["candidate"], phase_index=row["candidate"]["phase_index"] or 0)
        unique.setdefault(key(canonical), row)
    return list(unique.values())


def aggregate(rows):
    successful = [row for row in rows if row["success"]]
    out = {"attempts": len(rows), "successes": len(successful)}
    if successful:
        out.update(sim_mean_s=statistics.mean(r["sim_s"] for r in successful),
                   sim_stdev_s=statistics.stdev(r["sim_s"] for r in successful) if len(successful) > 1 else None,
                   wall_mean_s=statistics.mean(r["wall_s"] for r in successful),
                   wall_stdev_s=statistics.stdev(r["wall_s"] for r in successful) if len(successful) > 1 else None,
                   joint_travel_mean_deg=statistics.mean(sum(r["joint_travel_deg"]) for r in successful),
                   seat_max_mm=max(r["front"]["seat_error_mm"] for r in successful),
                   ready_clearance_min_mm=min(r["ready_lane_clearance_mm"] for r in successful),
                   reload_corridor_min_mm=min((r["min_lane_clearance_mm"] for r in successful
                                                if r.get("min_lane_clearance_mm") is not None), default=None))
    return out


def coarse(base):
    # Keep the first pass sparse: position, installation family and symmetry are swept in layers.
    placements = ([0., 0., 0.], [-.35, 0., 0.], [.35, 0., 0.], [0., .20, 0.],
                  [-.65, -.15, 0.], [.65, -.15, 0.], [-1., 0., .10], [.35, -.15, -.10])
    for offset, xyz in itertools.product(np.linspace(-1., 0., 6), placements):
        yield dict(base, offset_m=round(float(offset), 2), mag_delta_xyz_m=xyz)
    for offset, phase in itertools.product(np.linspace(-1., 0., 6), range(1, 5)):
        yield dict(base, offset_m=round(float(offset), 2), phase_index=phase)


def refine(rows):
    for row in rows[:5]:
        candidate = row["candidate"]
        x = candidate["offset_m"]
        xyz = candidate["mag_delta_xyz_m"]
        for delta in (-.15, -.10, -.05, .05, .10, .15):
            new = round(x+delta, 2)
            if -1. <= new <= 0.:
                yield dict(candidate, offset_m=new)
        for axis, delta in itertools.product(range(3), (-.10, .10)):
            pos = list(xyz)
            pos[axis] = round(pos[axis]+delta, 3)
            yield dict(candidate, mag_delta_xyz_m=pos)
        for yaw in (-25., 25., 72., -72.):
            yield dict(candidate, mag_yaw_deg=yaw)
        for rise in (.08, .16):
            yield dict(candidate, reload_rise_m=rise)
        for phase in range(1, 5):
            if phase != candidate["phase_index"]:
                yield dict(candidate, phase_index=phase)
        home = np.asarray(row["poses"]["SETTLE"]["joints_deg"])
        approach = np.asarray(row["poses"]["ALIGN"]["joints_deg"])
        ready = np.asarray(row["poses"]["DONE"]["joints_deg"])
        for delta in ([0, -10, -10, 0, 10, 0], [-20, 0, 10, 0, 15, 0],
                      [20, 0, 10, 0, 15, 0]):
            yield dict(candidate, home_deg=np.round(home+delta, 2).tolist())
        for fraction in (.25, .45, .60):
            yield dict(candidate, home_deg=np.round(home + fraction*(approach-home), 2).tolist())
        for seed in (approach, ready, home + [0, -15, -15, 0, 20, 0]):
            yield dict(candidate, ik_seed_deg=np.round(seed, 2).tolist())
        for delta in (-.01, .01):
            new = round(x+delta, 2)
            if -1. <= new <= 0.:
                yield dict(candidate, offset_m=new)


def phase_times(row):
    entries = list(row.get("transitions_s", {}).items())
    return {name: round(end-start, 6)
            for (name, start), (_, end) in zip(entries, entries[1:]) if name not in ("DONE", "FRONT_DONE")}


def motion_time(row):
    times = phase_times(row)
    return sum(times.get(phase, 0.) for phase in ("APPROACH", "ALIGN", "ENGAGE", "RETRACT",
                                                  "RELOAD_MOVE", "RELOAD_CLEAR"))


def exports(out, base, rows, throughput, pending):
    baseline = [r for r in rows if r["kind"] == "baseline"]
    candidates = ranked(rows)[:3]
    validated = []
    for row in candidates:
        repeats = [r for r in rows if r["kind"] == "final" and r["id"] == row["id"]]
        validated.append(dict(row, validation=aggregate(repeats)))
    passed = [r for r in validated if r["validation"]["attempts"] >= 5 and
              r["validation"]["attempts"] == r["validation"]["successes"]]
    best = min(passed, key=lambda r: (r["validation"]["sim_mean_s"], *score(r)[1:])) if passed else (
        validated[0] if validated else None)
    b = aggregate(baseline)
    save(out / "baseline.json", {"candidate": base, "statistics": b,
         "runs": [{k: v for k, v in row.items() if k != "trajectory"} for row in baseline]})
    save(out / "best_candidates.json", {"candidates": validated})
    if best:
        confirmed = next((r for r in rows if r["kind"] == "final" and r["id"] == best["id"]
                          and r["success"]), best)
        save(out / "optimized_config.json", {"candidate": best["candidate"], "id": best["id"],
             "status": "five_repeats_passed" if passed else "single_run_candidate",
             "layout": confirmed.get("layout"), "poses": confirmed["poses"], "trajectory": confirmed["trajectory"],
             "trajectory_columns": ["sim_s", "state", "target_joint_deg", "actual_joint_deg", "tcp_xyz_m"],
             "symmetry_deg": best["front"]["symmetry_deg"],
             "actual_pattern_phase_deg": best["front"]["pattern_phase_deg"],
             "next_approach": confirmed.get("next_approach"),
             "home_joints_deg": best["trajectory"][0][2],
             "ready_joints_deg": best["poses"]["READY"]["joints_deg"],
             "validation": best.get("validation", {})})
    csv_path = out / "experiment_results.csv"
    with csv_path.with_suffix(".tmp").open("w", newline="", encoding="utf-8") as fh:
        fields = ("kind", "id", "repeat", "success", "reason", "sim_s", "wall_s", "offset_m",
                  "controller_success", "mag_delta_xyz_m", "mag_yaw_deg", "home_deg", "phase_index", "reload_rise_m",
                  "ik_seed_deg", "joint_travel_deg", "joint_span_deg", "peak_joint_step_deg", "peak_speed_deg_s",
                  "peak_accel_deg_s2", "tcp_travel_m", "seat_error_mm", "align_position_mm", "align_axis_deg",
                  "ready_lane_clearance_mm", "min_lane_clearance_mm", "motion_s", "phase_s", "contacts")
        writer = csv.DictWriter(fh, fields, lineterminator="\n")
        writer.writeheader()
        for r in rows:
            front = r.get("front", {})
            trajectory = r.get("trajectory", [])
            span = np.ptp(np.array([sample[3] for sample in trajectory]), axis=0).tolist() if trajectory else None
            values = {**r.get("candidate", {}), **r, "phase_s": phase_times(r), "motion_s": motion_time(r),
                      "joint_span_deg": span,
                      "seat_error_mm": front.get("seat_error_mm"),
                      "align_position_mm": front.get("position_error_mm"),
                      "align_axis_deg": front.get("axis_error_deg")}
            writer.writerow({k: json.dumps(values[k], ensure_ascii=False) if isinstance(values.get(k), (dict,list))
                             else values.get(k) for k in fields})
    csv_path.with_suffix(".tmp").replace(csv_path)
    trial_count = sum(r["kind"] == "candidate" for r in rows)
    report = ["# 너트 체결 로봇 자세 최적화", "",
              f"- 기준 {b['successes']}/{b['attempts']}회 성공. 물리 후보 {trial_count}개 완료.",
              f"- 남은 탐색 상태: {pending}.",
              "- 레일 X축 오프셋은 전륜 허브 투영점 기준입니다. 원래 P0는 탐색 범위 밖에 있어 기준으로 별도 실행했습니다.",
              "- 단독 체결 USD의 기존 AMR·차체·휠·PhysX를 사용하고, 메인 배치 함수로 고정 캐리지와 레일 바깥 매거진을 구성했습니다.",
              "- 기존 고정 스탠드를 유지해 매거진 Z는 바닥 설치 높이로 제한했습니다. 초기 높이 변경 시험은 컨트롤러 완료 여부와 관계없이 배치 판정을 실패로 기록했습니다.",
              "- 모든 시험에서 PhysX 접촉 보고를 사용했습니다. 후속 후보는 재장전 중 30 Hz로 AMR 통과 여유도 샘플링했습니다. 독립적인 연속 3D 최단 간섭 거리는 미측정입니다.",
              "- HOME → READY 시간은 240 Hz 시뮬레이션 시간입니다. 처리량은 스테이지 재설정과 시험을 포함한 실시간입니다.",
              "- 기준과 후보는 실차 AMR 주행 없이 고정한 캐리지의 체결 위치를 사용합니다. 이 구성에서 로봇의 루트 관절은 동일한 위치에 World 기준으로 고정했습니다.",
              "- 후륜 체결, 실제 레일 이동, 카메라 및 장착 로봇 간섭은 후속 통합 검증 범위입니다.",
              "", "## 처리량", "", "| 환경 수 | 시험 초 | 후보/시간 | 비고 |", "|---:|---:|---:|---|"]
    if b.get("wall_mean_s"):
        report.append(f"| 1 | {b['wall_mean_s']:.2f} | {3600/b['wall_mean_s']:.1f} | 기준 3회 평균 |")
    for item in throughput:
        report.append(f"| {item['envs']} | {item['wall_s']:.2f} | {item['per_hour']:.1f} | {item['note']} |")
    if throughput and not any(item.get("envs") in (4, 8, 16) for item in throughput):
        report.append("\n4·8·16개 환경의 유효 처리량은 미측정입니다.")
    if validated:
        report += ["", "## 상위 후보 반복 검증", "",
                   "| 후보 | 성공률 | 시뮬레이션 평균(s) | 최대 안착 오차(mm) |",
                   "|---|---:|---:|---:|"]
        for row in validated:
            results = row["validation"]
            mean = results.get("sim_mean_s", row["sim_s"])
            seat = results.get("seat_max_mm", row["front"]["seat_error_mm"])
            report.append(f"| `{row['id']}` | {results['successes']}/{results['attempts']} | {mean:.3f} | {seat:.3f} |")
    if best:
        results = best.get("validation", {})
        final_time = results.get("sim_mean_s", best["sim_s"])
        final_joints = results.get("joint_travel_mean_deg", sum(best["joint_travel_deg"]))
        report += ["", "## 최우수 후보", "",
                   f"- 후보 `{best['id']}`의 HOME → READY는 {final_time:.3f}초, 관절 누적 회전량은 {final_joints:.2f}°입니다.",
                   f"- 반복 검증 {results.get('successes', 0)}/{results.get('attempts', 0)}회 성공.",
                   f"- 안착 오차 {best['front']['seat_error_mm']:.3f} mm, READY 통과 여유 {best['ready_lane_clearance_mm']:.2f} mm.",
                   f"- 시뮬레이션 시간 표준편차 {results.get('sim_stdev_s')}초. 실시간 표준편차 {results.get('wall_stdev_s')}초.",
                   f"- 반복 중 최대 안착 오차 {results.get('seat_max_mm')} mm. 재장전 중 최소 통과 여유 {results.get('reload_corridor_min_mm')} mm.",
                   f"- 레일 오프셋 {best['candidate']['offset_m']:.2f} m. 매거진 카세트 중심 {confirmed['layout'].get('magazine_cassette_center_xyz_m')} m.",
                   f"- 재장전 상부 접근 높이 {best['candidate']['reload_rise_m']:.3f} m. 선택한 체결기 대칭 각도 {best['front']['symmetry_deg']}°.",
                   f"- READY에서 같은 전륜 접근점까지의 기구학 추정 {confirmed.get('next_approach', {}).get('predicted_s')}초. 후륜과 레일 이동은 이 추정에서 제외했습니다."]
        if b.get("sim_mean_s") and b.get("joint_travel_mean_deg"):
            report += [f"- 기준 {b['sim_mean_s']:.3f}초 대비 {(1-final_time/b['sim_mean_s'])*100:.2f}% 단축.",
                       f"- 기준 {b['joint_travel_mean_deg']:.2f}° 대비 {(1-final_joints/b['joint_travel_mean_deg'])*100:.2f}% 감소."]
            rows_base = [r for r in baseline if r["success"]]
            trial = [r for r in rows if r["kind"] == "final" and r["id"] == best["id"] and r["success"]]
            trial = trial or [best]
            report += ["", "| 단계 | 기준 평균(s) | 후보 평균(s) |", "|---|---:|---:|"]
            for phase in phase_times(rows_base[0]):
                before = statistics.mean(phase_times(r).get(phase, 0.) for r in rows_base)
                after = statistics.mean(phase_times(r).get(phase, 0.) for r in trial)
                report.append(f"| {phase} | {before:.3f} | {after:.3f} |")
            report.append(f"| 순수 모션 합계 | {statistics.mean(map(motion_time, rows_base)):.3f} | {statistics.mean(map(motion_time, trial)):.3f} |")
            report += ["", "| 관절 | 기준 누적 회전(°) | 후보 누적 회전(°) |", "|---|---:|---:|"]
            for i, (before, after) in enumerate(zip(np.mean([r["joint_travel_deg"] for r in rows_base], axis=0),
                                                    np.mean([r["joint_travel_deg"] for r in trial], axis=0)), 1):
                report.append(f"| J{i} | {before:.2f} | {after:.2f} |")
    report += ["", "## 재현", "", "```bash",
               "isaac_python -B wheel_fasten_sim/optimization/run.py --envs 1 --budget 18 --output /tmp/cn7-fasten-search",
               f"isaac_python -B wheel_fasten_sim/optimization/run.py --envs 1 --budget 18 --output {out}",
               f"isaac_python -B wheel_fasten_sim/optimization/run.py --gui --config {out / 'optimized_config.json'}",
               "```", "", "같은 출력 폴더로 재실행하면 완료한 시험을 건너뜁니다."]
    (out / "OPTIMIZATION_REPORT.md").write_text("\n".join(report) + "\n")


def search(app, template, base, args):
    from bench import installation_error, run_batch
    from pxr import Usd
    from screen import screen
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    checkpoint = out / "checkpoint.jsonl"
    rows = []
    if checkpoint.exists():
        with checkpoint.open("rb+") as fh:
            while line := fh.readline():
                if not line.endswith(b"\n"):
                    fh.truncate(fh.tell() - len(line))
                    break
                row = json.loads(line)
                if reason := installation_error(row["candidate"]):
                    row.update(controller_success=row["success"], success=False, reason=reason)
                rows.append(row)
    seen = {(r["kind"], r["id"], r["repeat"]) for r in rows}
    throughput_path = out / "throughput.json"
    throughput = json.loads(throughput_path.read_text()) if throughput_path.exists() else []
    t0 = time.perf_counter()

    def execute(kind, pairs, size):
        for start in range(0, len(pairs), size):
            batch = pairs[start:start+size]
            if not batch:
                continue
            def store(index, row):
                repeat = batch[index][1]
                row.update(kind=kind, repeat=repeat, id=key(row["candidate"]))
                with checkpoint.open("a", encoding="utf-8") as fh:
                    fh.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+"\n")
                rows.append(row)
                seen.add((kind, row["id"], repeat))
                print("TRIAL", kind, row["id"], repeat, row["success"], round(row["sim_s"], 3),
                      row["reason"], flush=True)
            try:
                run_batch(app, template, [p[0] for p in batch], base, on_result=store)
            except Exception as error:
                if len(batch) > 1:
                    print(f"FALLBACK {len(batch)} envs: {error}", flush=True)
                    execute(kind, pending(kind, batch), 1)
                    continue
                store(0, {"candidate": batch[0][0], "success": False, "reason": f"{type(error).__name__}: {error}",
                          "sim_s": None, "wall_s": None})
            exports(out, base, rows, throughput, "진행 중")

    def pending(kind, configs):
        unique = {(key(c), n): (c, n) for c, n in configs if (kind, key(c), n) not in seen}
        return list(unique.values())

    execute("baseline", pending("baseline", [(base, i) for i in range(3)]), 1)
    if args.baseline_only:
        exports(out, base, rows, throughput, "기준 측정 완료")
        return 0
    if not all(r["success"] for r in rows if r["kind"] == "baseline"):
        exports(out, base, rows, throughput, "기준 시험 실패")
        return 1
    counts = (2, 4, 8, 16) if not args.envs else (() if args.envs == 1 else (args.envs,))
    baseline_time = aggregate([r for r in rows if r["kind"] == "baseline"])["sim_mean_s"]
    for count in counts:
        if count > 2 and any(item["envs"] == 2 and not item["per_hour"] for item in throughput):
            break
        if any(item["envs"] == count for item in throughput):
            continue
        start = time.perf_counter()
        try:
            results, wall = run_batch(app, template, [base] * count, base, timeout_s=22.)
            stable = len(results) == count and all(r["success"] and abs(r["sim_s"]-baseline_time) <= .10
                                                  for r in results)
            item = {"envs": count, "wall_s": wall, "per_hour": count*3600/wall if stable else 0.,
                    "note": "일치" if stable else "기준과 불일치",
                    "trials": [{k: r[k] for k in ("success", "reason", "sim_s", "contacts")} for r in results]}
        except Exception as error:
            item = {"envs": count, "wall_s": time.perf_counter()-start, "per_hour": 0., "note": str(error)}
        throughput.append(item)
        save(throughput_path, throughput)
        print("THROUGHPUT", item, flush=True)
        if count == 2 and not item["per_hour"]:
            print("GridCloner parity failed; using sequential PhysX trials.", flush=True)
            break
    if args.calibrate_only:
        exports(out, base, rows, throughput, "처리량 검증 완료")
        return 0
    options = [item for item in throughput if item["per_hour"] > 0. and
               (args.envs is None or item["envs"] == args.envs)]
    solo = statistics.mean(r["wall_s"] for r in rows if r["kind"] == "baseline")
    options.append({"envs": 1, "per_hour": 3600./solo})
    size = max(options, key=lambda item: item["per_hour"])["envs"]
    print("BATCH_SIZE", size, flush=True)

    def remaining():
        return max(0, args.budget - sum(r["kind"] == "candidate" for r in rows))

    screening_path = out / "prescreen.json"
    screening = json.loads(screening_path.read_text()) if screening_path.exists() else {}
    screening_stage = Usd.Stage.Open(template)

    def screened(configurations, count, *, diversity=None):
        scored = []
        for candidate, repeat in configurations:
            identifier = key(candidate)
            if reason := installation_error(candidate):
                screening[identifier] = {"failure": reason, "candidate": candidate}
            if identifier not in screening:
                try:
                    screening[identifier] = dict(screen(screening_stage, candidate, base), candidate=candidate)
                except (RuntimeError, ValueError, np.linalg.LinAlgError) as error:
                    screening[identifier] = {"failure": str(error), "candidate": candidate}
            result = screening[identifier]
            if "failure" not in result:
                scored.append((candidate, repeat))
        save(screening_path, screening)
        scored.sort(key=lambda pair: (
            screening[key(pair[0])]["planned_motion_s"],
            sum(screening[key(pair[0])]["planned_joint_travel_deg"])))
        if diversity:
            preferred_by_group = {}
            for pair in scored:
                preferred_by_group.setdefault(diversity(pair[0]), pair)
            preferred = list(preferred_by_group.values())
            scored = preferred + [pair for pair in scored if pair not in preferred]
        print("PRESCREEN", len(scored), "reachable; testing", min(count, len(scored)), flush=True)
        return scored[:count]

    plan_path = out / "search_plan.json"
    plan = json.loads(plan_path.read_text()) if plan_path.exists() else {}
    coarse_set = list(coarse(base))
    if "coarse" not in plan:
        tested_coarse = sum(("candidate", key(c), 0) in seen for c in coarse_set)
        plan["coarse"] = screened(pending("candidate", ((c, 0) for c in coarse_set)),
                                  min(remaining(), max(0, min(20, max(1, args.budget-6))-tested_coarse)),
                                  diversity=lambda c: c["offset_m"])
        save(plan_path, plan)
    execute("candidate", pending("candidate", plan["coarse"])[:remaining()], size)
    shortlist = ranked(rows)
    if shortlist:
        if "fine" not in plan:
            def family(config):
                if config["home_deg"] is not None:
                    return "home"
                if config["ik_seed_deg"] is not None:
                    return "ik"
                if config["mag_yaw_deg"]:
                    return "magazine_angle"
                if config["reload_rise_m"] != base["reload_rise_m"]:
                    return "reload_approach"
                if config["phase_index"] is not None:
                    return "hub_symmetry"
                return "position"
            plan["fine"] = screened(pending("candidate", ((c, 0) for c in refine(shortlist))),
                                    min(remaining(), 20), diversity=family)
            save(plan_path, plan)
        execute("candidate", pending("candidate", plan["fine"])[:remaining()], size)
    finalists = ranked(rows)[:3]
    incomplete = {r["id"]: sum(previous["kind"] == "final" and previous["id"] == r["id"]
                               and previous["repeat"] < 5 and previous["success"]
                               and previous.get("min_lane_clearance_mm") is None for previous in rows)
                  for r in finalists}
    execute("final", pending("final", ((r["candidate"], i) for r in finalists
                                      for i in range(5+incomplete[r["id"]]))), size)
    exports(out, base, rows, throughput, f"실험 종료, 실행기 경과 {time.perf_counter()-t0:.1f}초")
    return int(not finalists)
