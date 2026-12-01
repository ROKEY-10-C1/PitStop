"""장착 반복 시험 결과 요약(2026-12-01): AMR 도킹 오차(진입 각·x·y·z)를 실제 센서(손목 D405·레이저)로 얼마나 흡수하는지.
입력 오차 → 단계별 흡수(레이저 탐색 접근, 옆·기울기 보정, 스터드 위상) → 결과(장착·걸림·시간) 순으로 쓴다.

    python3 wheel_mount_sim/bench/summarize.py <결과 폴더>
결과 폴더 안의 s<시드>/events.jsonl(시험 셀 run_mount_test.sh) 또는 run_<n>/plant/events.jsonl(통합 셀)을 읽는다.
'정답'이 붙은 값은 평가용(시뮬레이터가 아는 실제 값)이고 제어에는 쓰지 않는다.
"""
import glob
import json
import os
import sys

import numpy as np

root = sys.argv[1]
runs = sorted([p for p in glob.glob(os.path.join(root, "*")) if os.path.isdir(p)],
              key=lambda p: int("".join(c for c in os.path.basename(p) if c.isdigit()) or 0))
W = ("FL", "FR", "RL", "RR")
rows, fails = [], []
agg = {k: [] for k in ("cam_mm", "cam_deg", "cam_s", "laser_mm", "nom_mm", "nom_deg", "rel0_mm", "rel1_mm",
                       "gap_err_mm", "tilt0_mrad", "tilt1_mrad", "tilt_true_mrad", "passes", "one_sided",
                       "jam", "final_rad", "final_gap", "mount_s", "all4_s", "hole_mm",
                       "dock_yaw", "dock_xy", "dock_z", "hub_axial_mm", "search_steps", "search_s", "search_gap_err",
                       "stud_before", "stud_meas_err", "stud_after", "stud_s", "stud_search")}
results = []
for r in runs:
    f = os.path.join(r, "events.jsonl")
    if not os.path.exists(f):
        f = os.path.join(r, "plant", "events.jsonl")
    if not os.path.exists(f):
        fails.append((os.path.basename(r), "-", "no events"))
        continue
    ev = [json.loads(l) for l in open(f)]
    finals = {e["wheel"]: e for e in ev if e["event"] == "final"}
    failed = [e for e in ev if e["event"] == "failed"]
    for e in failed:
        fails.append((os.path.basename(r), e["wheel"], e.get("message")))
    present = [w for w in W if any(e["wheel"] == w for e in ev)]
    ok = [w for w in W if finals.get(w, {}).get("result") == "mounted"]
    results.append((os.path.basename(r), len(ok), len(present), max([finals[w]["t"] for w in finals] or [0])))
    if present and len(ok) == len(present):
        agg["all4_s"].append(max(finals[w]["t"] for w in present))
    for w in W:
        we = [e for e in ev if e["wheel"] == w]
        for e in we:
            n = e["event"]
            if n == "vision_pick":
                agg["cam_mm"].append(float(np.hypot(*e["err_mm"][:2])))
                agg["cam_deg"].append(abs(e["spin_err_deg"]))
                agg["cam_s"].append(e["proc_s"])
            elif n == "laser_real":
                agg["laser_mm"].append(float(np.linalg.norm(e["err_mm"])))
            elif n == "hub_design":
                agg["nom_mm"].append(float(np.linalg.norm(e["nominal_err_mm"])))
                agg["nom_deg"].append(e["nominal_tilt_deg"])
            elif n == "jam_retry":
                agg["jam"].append(1)
            elif n == "hole_check":
                agg["hole_mm"].append(max(e["hole_to_stud_mm"]))
            elif n == "dock_error":
                agg["dock_yaw"].append(abs(e["yaw_deg"]))
                agg["dock_xy"].append(float(np.hypot(e["dx_mm"], e["dy_mm"])))
                agg["dock_z"].append(abs(e["dz_mm"]))
            elif n == "stud_search":
                agg["stud_search"].append(abs(e["searched_deg"]) if e["found"] else -1)
            elif n == "stud_phase" and e.get("found"):
                agg["stud_after"].append(abs(e["true_after_deg"]))
        srch = [e for e in we if e["event"] == "laser_search"]
        if srch:
            agg["hub_axial_mm"].append(abs(srch[0]["true_gap_mm"] - srch[0]["design_gap_mm"]))
            agg["search_steps"].append(len(srch) - 1)
            done = [e for e in we if e["event"] == "laser_search_done"]
            if done:
                agg["search_s"].append(done[0]["t"] - srch[0]["t"])
            hit = [e for e in srch if e["found"]]
            if hit:
                agg["search_gap_err"].append(abs(float(np.median(hit[0]["hub_gap_mm"])) - hit[0]["true_gap_mm"]))
        shots = [e for e in we if e["event"] == "hub_shot" and e.get("ok")]
        if shots:
            agg["stud_before"].append(abs(shots[0]["phase_true_deg"]))
            agg["stud_meas_err"] += [abs(e["phase_err_of_meas_deg"]) for e in shots if e.get("phase_err_of_meas_deg") is not None]
            sp = [e for e in we if e["event"] == "stud_phase"]
            if sp:
                agg["stud_s"].append(sp[0]["t"] - shots[0]["t"] + .5)
        rel = [e for e in we if e["event"].startswith("laser_rel_") and "e_mm" in e]
        if rel:
            agg["rel0_mm"].append(rel[0]["true_radial_mm"])
            agg["rel1_mm"].append(rel[-1]["true_radial_mm"])
            agg["gap_err_mm"] += [abs(e["hub_gap_mm"] - e["true_gap_mm"]) for e in rel]
            agg["tilt0_mrad"].append(rel[0]["tilt_mrad"])
            agg["tilt1_mrad"].append(rel[-1]["tilt_mrad"])
            agg["tilt_true_mrad"] += [e["true_tilt_mrad"] for e in rel]
            agg["passes"].append(len(rel))
            agg["one_sided"].append(sum(1 for e in rel if e.get("one_sided")))
        if w in finals:
            agg["final_rad"].append(finals[w]["radial_mm"])
            agg["final_gap"].append(finals[w]["rel_mm"][2])
        t_pick = [e["t"] for e in we if e["event"] == "measured"]
        t_ins = [e["t"] for e in we if e["event"] == "inserted"]
        if t_pick and t_ins:
            agg["mount_s"].append(t_ins[-1] - t_pick[0])


def st(v, unit=""):
    v = np.asarray(v, float)
    if not len(v):
        return "-"
    return "n=%d 평균 %.4g, 중앙 %.4g, p95 %.4g, 최대 %.4g%s" % (len(v), v.mean(), np.median(v), np.percentile(v, 95),
                                                                 v.max(), unit)


n_runs = len(results)
n_w = sum(k for _, k, _, _ in results)
n_all = sum(n for _, _, n, _ in results)
print("회차 %d, 장착 성공 %d/%d 바퀴, 모두 성공 %d/%d 회" % (n_runs, n_w, n_all,
                                                  sum(1 for _, k, n, _ in results if k == n and n), n_runs))
for name, k, n, t in results:
    print("  %s: %d/%d (마지막 판정 %.1f s)" % (name, k, n, t))
print("실패:", fails or "없음")
lab = {"dock_yaw": "AMR 진입 각 오차 |yaw| (°)", "dock_xy": "AMR 위치 오차 수평 √(x²+y²) (mm)", "dock_z": "AMR 높이 오차 |z| (mm)",
       "nom_mm": "→ 허브 위치 오차(설계값 대비, mm)", "nom_deg": "→ 허브 축 기울기 오차(°)",
       "hub_axial_mm": "→ 허브 축 방향(접근 거리) 오차(mm)", "rel0_mm": "→ 허브 앞 첫 측정 때 실제 휠–허브 옆 어긋남(mm)",
       "search_steps": "레이저 탐색 접근: 더 들어간 횟수(5 mm씩)", "search_s": "레이저 탐색 접근 시간(물리 s)",
       "search_gap_err": "레이저 탐색: 찾은 순간 틈 측정 오차(mm)",
       "rel1_mm": "옆 보정 뒤 실제 휠–허브 어긋남(mm)", "tilt0_mrad": "허브 앞 첫 측정 휠–허브 기울기(측정, mrad)",
       "tilt1_mrad": "보정 뒤 휠–허브 기울기(측정, mrad)", "tilt_true_mrad": "측정 허브 축 vs 실제 허브 축(mrad)",
       "gap_err_mm": "레이저 허브 거리 측정 오차(mm)", "passes": "허브 앞 레이저 측정 횟수", "one_sided": "한쪽 경계 어림 측정 횟수",
       "stud_before": "스터드 위상: 보정 전 실제 오차(°)", "stud_meas_err": "스터드 위상: D405 측정 오차(°)",
       "stud_after": "스터드 위상: 보정 뒤 실제 오차(°)", "stud_search": "스터드 찾으며 돌린 각(°, −1 = 못 찾음)", "stud_s": "스터드 위상 확인 시간(물리 s, 근사)",
       "hole_mm": "120 mm 정렬 뒤 구멍–스터드 최대 어긋남(mm, 레이저 보정 전)",
       "jam": "걸림 재시도", "final_rad": "놓은 뒤 휠 반경 어긋남(판정, mm)", "final_gap": "놓은 뒤 축 방향 틈(판정, mm)",
       "mount_s": "바퀴당 장착 시간(측정→압입 끝, 물리 s)", "all4_s": "모든 바퀴 장착 판정까지(물리 s)",
       "cam_mm": "손목 D405 타이어 중심 오차(수평, mm)", "cam_deg": "손목 D405 회전각 오차(°)", "cam_s": "WHEEL_MODE 처리 시간(s)",
       "laser_mm": "레이저 그리퍼 안 휠 위치 오차(mm)"}
SECTIONS = (("[입력] AMR 도킹 오차와 그 결과 허브 오차", ("dock_yaw", "dock_xy", "dock_z", "nom_mm", "nom_deg", "hub_axial_mm", "rel0_mm")),
            ("[흡수 1] 레이저로 찾으며 다가가기", ("search_steps", "search_s", "search_gap_err", "gap_err_mm")),
            ("[흡수 2] 허브 앞 레이저 옆·기울기 보정", ("rel1_mm", "tilt0_mrad", "tilt1_mrad", "tilt_true_mrad", "passes", "one_sided")),
            ("[흡수 3] 손목 D405 스터드 위상", ("stud_before", "stud_meas_err", "stud_after", "stud_s", "stud_search")),
            ("[결과] 장착", ("jam", "final_rad", "final_gap", "mount_s", "all4_s")),
            ("[참고] 집기·그리퍼 안 측정", ("cam_mm", "cam_deg", "cam_s", "laser_mm", "hole_mm")))
for title, keys in SECTIONS:
    print(title)
    for k in keys:
        v = agg[k]
        if k == "jam":
            print("  %s: %d회" % (lab[k], len(v)))
        elif len(v):
            print("  %s: %s" % (lab[k], st(v)))
