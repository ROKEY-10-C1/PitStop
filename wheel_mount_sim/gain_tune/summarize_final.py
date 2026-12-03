"""장착 기능 최종 반복 시험 요약(2026-12-03, Isaac 없이).

    python3 wheel_mount_sim/gain_tune/summarize_final.py output/final_mount [--fig DIR]
s<시드>/events.jsonl(mount_ab.py, 장착 구간만, 실제 센서)을 읽어 GOALS.md 2절 목표마다 평균·중앙값·p95·최대와
합격 회수를 낸다. '정답'(true_*, phase_err_deg 등)은 시뮬레이터가 아는 평가용 값이고 제어에는 쓰지 않는다.
첫 시도 성공률은 무실패 n회의 95 % 신뢰 하한(1 − 0.05^(1/n))을 함께 쓴다.
"""
import glob
import json
import math
import os
import sys

import numpy as np

PCD_R = 57.15                                    # mm, 볼트 원 반지름


def collect(root):
    rows = []
    for f in sorted(glob.glob(os.path.join(root, "s*", "events.jsonl")),
                    key=lambda p: int(os.path.basename(os.path.dirname(p))[1:])):
        seed = os.path.basename(os.path.dirname(f))
        log = os.path.join(root, seed+".log")             # 끝난 시드만(돌고 있는 시드는 뺀다)
        text = open(log, errors="ignore").read() if os.path.exists(log) else ""
        if "\nRESULT" not in text:
            continue
        if "Out of GPU" in text:                          # 렌더 메모리 부족이 난 실행은 센서 영상이 상했을 수 있어 뺀다
            print(f"(제외: {seed} GPU 메모리 부족)")
            continue
        ev = [json.loads(line) for line in open(f)]
        for w in sorted({e["wheel"] for e in ev if e.get("wheel")}):
            we = [e for e in ev if e.get("wheel") == w]
            r = dict(seed=seed, wheel=w)
            fin = [e for e in we if e["event"] == "final"]
            r["mounted"] = bool(fin and fin[-1]["result"] == "mounted")
            r["jam"] = sum(1 for e in we if e["event"] == "jam_retry")
            r["failed"] = next((e.get("message") for e in we if e["event"] == "failed"), None)
            if fin:
                r.update(gap=fin[-1]["gap_mm"], tilt=fin[-1]["tilt_deg"], radial=fin[-1]["radial_mm"])
            rel = [e for e in we if e["event"].startswith("laser_rel_") and "true_radial_mm" in e]
            if rel:
                r["lat"] = rel[-1]["true_radial_mm"]
                r["axis_tilt"] = math.degrees(abs(rel[-1]["true_tilt_mrad"])/1000)
            ins = [e for e in we if e["event"] == "inserted"]
            if ins:
                r["phase"] = abs(ins[-1]["phase_err_deg"])
                r["hole_stud"] = PCD_R*math.radians(r["phase"])
            sp = [e for e in we if e["event"] == "stud_phase"]
            if sp and sp[-1].get("found"):
                r["stud_meas_err"] = abs(sp[-1]["final_deg"]-sp[-1]["true_after_deg"])
            fe = [e for e in we if e["event"] == "force_insert_end"]
            if fe:
                r["force"] = fe[-1]["f_axial_N"]
                r["contacts"] = len(fe[-1].get("contacts_N_sepmm") or [])
            if fin:
                r["contacts"] = r.get("contacts", 0)+len(fin[-1].get("contacts_N_sepmm") or [])
            hub = [e for e in we if e["event"] == "at_hub"]
            if hub:
                r["slip"] = hub[-1]["transfer_slip_mm"]
            ce = [e for e in we if e["event"] == "cycle_end"]
            if ce:
                r["cycle"] = ce[-1]["cycle_s"]
            ls = [e for e in we if e["event"] == "laser_search"]
            r["search_steps"] = len(ls)
            rows.append(r)
    return rows


def stat(rows, k):
    v = np.array([r[k] for r in rows if k in r], float)
    return v


def fmt(v, d=3):
    if not len(v):
        return "-", "-", "-", "-"
    return (f"{v.mean():.{d}f}", f"{np.median(v):.{d}f}", f"{np.percentile(v, 95):.{d}f}", f"{v.max():.{d}f}")


def main():
    root = sys.argv[1]
    fig = sys.argv[sys.argv.index("--fig")+1] if "--fig" in sys.argv else None
    rows = collect(root)
    n = len(rows)
    ok = sum(r["mounted"] for r in rows)
    first = sum(r["mounted"] and r["jam"] == 0 for r in rows)
    print(f"# 장착 반복 시험 요약: {os.path.basename(root.rstrip('/'))}\n")
    print(f"- 바퀴 {n}회(시드 {len({r['seed'] for r in rows})}개 × 전륜 FL·FR)")
    print(f"- 장착 성공 {ok}/{n}, 첫 시도(걸림 재시도 0) {first}/{n}")
    if first == n and n:
        print(f"- 무실패 {n}회 → 95 % 신뢰로 첫 시도 성공률 ≥ {100*(0.05**(1/n)):.2f} %"
              f" (목표 99.5 %를 같은 신뢰로 말하려면 {math.ceil(math.log(.05)/math.log(.995))}회 무실패 필요)")
    print()
    print("| 목표 항목 | 목표 | 평균 | 중앙값 | p95 | 최대 | 목표 안 |")
    print("|---|---|---|---|---|---|---|")
    goals = [("lat", "삽입 전 파일럿–보어 옆 어긋남 mm (정답)", "≤ 0.07", .07, 3),
             ("axis_tilt", "삽입 전 축 기울기 ° (정답)", "≤ 0.30", .30, 4),
             ("phase", "삽입 시 위상 오차 ° (정답)", "≤ 0.30", .30, 3),
             ("hole_stud", "삽입 시 구멍–스터드 어긋남 mm (위상×PCD 반지름)", "≤ 0.30", .30, 3),
             ("stud_meas_err", "스터드 위상 측정 오차 ° (측정 − 정답)", "(참고)", None, 3),
             ("force", "압입 끝 축력 N", "145 (≤ 400)", 400., 1),
             ("slip", "운반 중 타이어–슈 미끄러짐 mm", "≤ 0.5", .5, 3),
             ("gap", "놓은 뒤 허브면 간격 mm", "≤ 2.0", 2., 3),
             ("tilt", "놓은 뒤 기울기 °", "≤ 1.6", 1.6, 3),
             ("cycle", "바퀴 1개 사이클 s", "≤ 25", 25., 2),
             ("jam", "걸림 재시도 회수", "0", 0., 0),
             ("contacts", "차체·휠하우스 접촉 기록 수", "0", 0., 0)]
    for k, name, goal, lim, d in goals:
        v = stat(rows, k)
        inside = "-" if lim is None or not len(v) else f"{int((v <= lim+1e-12).sum())}/{len(v)}"
        print(f"| {name} | {goal} | " + " | ".join(fmt(v, d)) + f" | {inside} |")
    fails = [r for r in rows if not r["mounted"] or r["jam"]]
    if fails:
        print("\n실패·재시도:")
        for r in fails:
            print(f"- {r['seed']} {r['wheel']}: mounted={r['mounted']} jam={r['jam']} {r['failed'] or ''}")
    if fig:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        os.makedirs(fig, exist_ok=True)
        plots = [("lat", "삽입 전 옆 어긋남 (mm)", .07), ("phase", "삽입 시 위상 오차 (°)", .30),
                 ("slip", "운반 미끄러짐 (mm)", .5), ("gap", "놓은 뒤 허브면 간격 (mm)", 2.),
                 ("tilt", "놓은 뒤 기울기 (°)", 1.6), ("cycle", "바퀴 1개 사이클 (s)", 25.)]
        from matplotlib import font_manager
        nanum = os.path.expanduser("~/.local/share/fonts/NanumGothic.ttf")
        if os.path.exists(nanum):
            font_manager.fontManager.addfont(nanum)
        plt.rcParams["font.family"] = ["NanumGothic", "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        f, ax = plt.subplots(2, 3, figsize=(13, 7))
        for a, (k, name, lim) in zip(ax.flat, plots):
            v = stat(rows, k)
            a.hist(v, bins=20, color="#4a7bb7", edgecolor="white")
            a.axvline(lim, color="#c0392b", ls="--", lw=1.5, label=f"목표 {lim}")
            a.set_title(f"{name}\n평균 {v.mean():.3f} · p95 {np.percentile(v, 95):.3f}", fontsize=10)
            a.legend(fontsize=8)
        f.suptitle(f"장착 반복 시험 {n}회 (성공 {ok}/{n})", fontsize=13)
        f.tight_layout()
        f.savefig(os.path.join(fig, "final_mount_hist.png"), dpi=150)
        print(f"\n그림: {os.path.join(fig, 'final_mount_hist.png')}")


if __name__ == "__main__":
    main()
