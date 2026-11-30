"""장착 오차 통계: 실행 로그(또는 벤치 JSONL)의 장착 이벤트를 바퀴 사이클 한 줄로 모아 단계별 분포를 그린다 (2026-11-30).

장착 로봇(MountSide.event)이 남기는 JSON 이벤트만 쓴다(`{"t": .., "side": .., "event": .., "wheel": ..}`). 공정 순서대로
오차가 어디서 생기고 어디서 줄어드는지 보이도록 단계 순서로 지표를 고른다. 시스템 Python(numpy, matplotlib)으로 돈다.

    python3 wheel_mount_sim/analysis/mount_errors.py LOG... --out docs/troubleshooting/mount_errors [--label 이름]
    python3 wheel_mount_sim/analysis/mount_errors.py --compare 전=a.csv 후=b.csv --out DIR   # 전후 비교

출력: cycles.csv(사이클당 한 줄), summary.md(지표별 개수·중앙값·p95·최대), 그림 PNG.
"""
import argparse
import csv
import json
import math
import os
import re
import sys

import numpy as np

EVENT = re.compile(r'\{"t": [^{}]*"event": "[a-z_0-9]+"[^{}]*(?:\{[^{}]*\}[^{}]*)*\}')

# (열 이름, 단위, 설명, 단계). 단계 순서가 공정 순서다.
METRICS = [
    ("close_s", "s", "집게 닫힘 시간", "1 집기"),
    ("bottom_mm", "mm", "바닥 손가락 위치(받침 높이)", "1 집기"),
    ("rise_mm", "mm", "들어 올린 높이", "1 집기"),
    ("vis_center_err_mm", "mm", "손목 카메라 휠 중심 오차(수평)", "1 집기"),
    ("vis_spin_err_deg", "deg", "손목 카메라 회전각 오차", "1 집기"),
    ("transfer_slip_mm", "mm", "이송 중 그리퍼 안 미끄러짐", "2 이송"),
    ("laser_err_mm", "mm", "레이저 그리퍼 안 휠 위치 오차", "3 정렬"),
    ("at_hub_phase_deg", "deg", "허브 앞 도착 때 구멍 각도 오차", "2 이송"),
    ("wheel_in_G_lat_mm", "mm", "그리퍼 안 휠 중심 옆 어긋남", "3 정렬"),
    ("grip_err_mm", "mm", "그리퍼 실제 − 명령 위치", "3 정렬"),
    ("link6_err_mm", "mm", "link6 실제 − (FK + 보정)", "3 정렬"),
    ("align_radial_mm", "mm", "정렬 뒤 휠–허브 반경 오차", "3 정렬"),
    ("hole_to_stud_max_mm", "mm", "정렬 뒤 구멍–스터드 최대 어긋남", "3 정렬"),
    ("laser_passes", "회", "레이저 정렬 횟수", "3 정렬"),
    ("insert_lateral_mm", "mm", "삽입 중 옆 보정량", "4 삽입"),
    ("insert_travel_err_mm", "mm", "삽입 이동 − 기대 이동", "4 삽입"),
    ("insert_force_N", "N", "삽입 끝 축 힘", "4 삽입"),
    ("still_min_mm", "mm", "안착 정지 판정 최소 움직임", "4 삽입"),
    ("final_gap_mm", "mm", "놓은 뒤 축 방향 틈", "5 놓은 뒤"),
    ("final_radial_mm", "mm", "놓은 뒤 반경 처짐", "5 놓은 뒤"),
    ("final_tilt_deg", "deg", "놓은 뒤 기울기", "5 놓은 뒤"),
    ("final_phase_deg", "deg", "놓은 뒤 구멍 각도 오차", "5 놓은 뒤"),
    ("cycle_s", "s", "장착 사이클 시간", "6 시간"),
]
FIELDS = ["run", "label", "wheel", "side", "result", "seated", "spin_deg"] + [m[0] for m in METRICS]


def _norm(v):
    return float(math.sqrt(sum(float(x) ** 2 for x in v)))


def parse(path, label=""):
    """한 로그 → 바퀴 사이클 목록. 같은 바퀴가 다시 시작하면(gripped) 새 사이클."""
    text = open(path, errors="replace").read()
    cycles, cur = [], {}
    run = os.path.splitext(os.path.basename(path))[0]
    for m in EVENT.finditer(text):
        try:
            e = json.loads(m.group(0))
        except ValueError:
            continue
        w, name = e.get("wheel"), e.get("event")
        if not w or "side" not in e:
            continue
        c = cur.get(w)
        if c is None or (name in ("measured", "gripped") and "cycle_s" in c):
            c = cur[w] = {"run": run, "label": label, "wheel": w, "side": e["side"], "laser_passes": 0}
            cycles.append(c)
        if name == "measured":
            c["spin_deg"] = e.get("wheel_spin_deg")
        elif name == "gripped":
            c["close_s"], c["bottom_mm"] = e.get("close_s"), e.get("bottom_mm")
        elif name == "lifted":
            c["rise_mm"] = e.get("rise_mm")
        elif name == "at_hub":
            c["transfer_slip_mm"], c["at_hub_phase_deg"] = e.get("transfer_slip_mm"), abs(e["phase_err_deg"])
        elif name.startswith("laser_aligned_") or name.startswith("aligned_"):
            c["align_radial_mm"] = e.get("radial_mm")
            if name.startswith("laser"):
                c["laser_passes"] += 1
            if "wheel_in_G_mm" in e:
                c["wheel_in_G_lat_mm"] = _norm(e["wheel_in_G_mm"][:2])
                c["grip_err_mm"] = _norm(e["grip_err_mm"])
                c["link6_err_mm"] = _norm(e["link6_err_mm"])
        elif name == "vision_pick":
            c["vis_center_err_mm"] = _norm(e["err_mm"][:2])
            c["vis_spin_err_deg"] = abs(e["spin_err_deg"])
        elif name == "laser_real":
            c["laser_err_mm"] = _norm(e["err_mm"])
        elif name == "hole_check":
            c["hole_to_stud_max_mm"] = max(e["hole_to_stud_mm"])
        elif name == "force_insert_end":
            c["seated"] = e.get("seated")
            c["insert_lateral_mm"] = _norm(e.get("lateral_mm", [0, 0, 0]))
            if "travel_mm" in e and "expected_mm" in e:
                c["insert_travel_err_mm"] = e["travel_mm"] - e["expected_mm"]
            c["insert_force_N"] = e.get("f_axial_N")
            c["still_min_mm"] = e.get("still_min_mm")
        elif name == "final":
            c["result"] = e.get("result")
            c["final_gap_mm"], c["final_radial_mm"] = e["gap_mm"], e.get("radial_mm")
            c["final_tilt_deg"], c["final_phase_deg"] = e["tilt_deg"], abs(e["phase_err_deg"])
        elif name == "cycle_end":
            c["cycle_s"] = e.get("cycle_s")
        elif name == "failed":                       # 실패도 사이클로 센다(성공률 분모)
            c["result"] = "failed: " + str(e.get("message") or e.get("reason"))
    return [c for c in cycles if "result" in c or "cycle_s" in c]


def write_csv(rows, path):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def read_csv(path, label):
    rows = []
    for r in csv.DictReader(open(path)):
        for k in FIELDS[7:] + ["spin_deg"]:
            r[k] = float(r[k]) if r.get(k) not in (None, "") else None
        r["label"] = label
        rows.append(r)
    return rows


def values(rows, key):
    return np.array([r[key] for r in rows if r.get(key) is not None], float)


def summary(groups, out):
    """지표별 표: 그룹(전/후 또는 바퀴)마다 n, 중앙값, p95, 최대."""
    lines = ["| 단계 | 지표 | 단위 | " + " | ".join(f"{g} n / 중앙 / p95 / 최대" for g in groups) + " |",
             "|---|---|---|" + "---|" * len(groups)]
    for key, unit, desc, stage in METRICS:
        cells = []
        for rows in groups.values():
            v = values(rows, key)
            cells.append("–" if not len(v) else
                         f"{len(v)} / {np.median(v):.3g} / {np.percentile(v, 95):.3g} / {v.max():.3g}")
        lines.append(f"| {stage} | {desc} (`{key}`) | {unit} | " + " | ".join(cells) + " |")
    rate, fails = [], []
    for g, rows in groups.items():
        ok = sum(1 for r in rows if r.get("result") == "mounted")
        rate.append(f"{g}: {ok}/{len(rows)} 장착 성공")
        fails += [f"- {g} {r['run']}: {r['result']}" for r in rows if r.get("result") != "mounted"]
    open(out, "w").write("\n".join(["# 장착 오차 요약", "", ", ".join(rate), ""] + fails + [""] + lines) + "\n")


def plot(groups, out_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for f in font_manager.findSystemFonts():
        if "NotoSansCJK-Regular" in f:
            font_manager.fontManager.addfont(f)
            plt.rcParams["font.family"] = font_manager.FontProperties(fname=f).get_name()
            break
    plt.rcParams["axes.unicode_minus"] = False
    colors = ["#2a6fdb", "#e07b39", "#3a9a5b", "#b0479a"]
    names = list(groups)
    keys = [m for m in METRICS if any(len(values(r, m[0])) for r in groups.values())]
    # 1) 지표별 분포: 그룹마다 상자 + 점(사이클 하나가 점 하나)
    cols = 4
    rows_n = math.ceil(len(keys) / cols)
    fig, axes = plt.subplots(rows_n, cols, figsize=(4.2 * cols, 2.9 * rows_n))
    rng = np.random.default_rng(0)
    for ax, (key, unit, desc, stage) in zip(axes.ravel(), keys):
        data = [values(groups[g], key) for g in names]
        ax.boxplot([d if len(d) else [np.nan] for d in data], widths=.5, showfliers=False,
                   medianprops=dict(color="black"))
        for i, d in enumerate(data):
            ax.scatter(np.full(len(d), i + 1) + rng.uniform(-.15, .15, len(d)), d, s=10, alpha=.6,
                       color=colors[i % len(colors)])
        ax.set_xticks(range(1, len(names) + 1), names, fontsize=8)
        ax.set_title(f"{stage} · {desc}", fontsize=9)
        ax.set_ylabel(unit, fontsize=8)
        ax.tick_params(labelsize=7)
        ax.grid(axis="y", alpha=.3)
    for ax in axes.ravel()[len(keys):]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "distributions.png"), dpi=110)
    plt.close(fig)
    # 2) 오차 사슬: 위치 오차(mm)가 단계마다 어떻게 줄고 느는지(중앙값 점, p5–p95 막대)
    chain = [("transfer_slip_mm", "이송 미끄러짐"), ("wheel_in_G_lat_mm", "그리퍼 안 어긋남"),
             ("align_radial_mm", "정렬 뒤 반경"), ("hole_to_stud_max_mm", "구멍–스터드"),
             ("insert_lateral_mm", "삽입 옆 보정"), ("final_radial_mm", "놓은 뒤 처짐")]
    fig, ax = plt.subplots(figsize=(9, 3.6))
    for i, g in enumerate(names):
        xs, med, lo, hi = [], [], [], []
        for j, (key, _) in enumerate(chain):
            v = values(groups[g], key)
            if len(v):
                v = np.maximum(v, 1e-3)                  # 로그 축: 1 µm 아래는 1 µm로
                xs.append(j + (i - (len(names) - 1) / 2) * .18)
                med.append(np.median(v))
                lo.append(np.median(v) - np.percentile(v, 5))
                hi.append(np.percentile(v, 95) - np.median(v))
        ax.errorbar(xs, med, yerr=[lo, hi], fmt="o", capsize=3, color=colors[i % len(colors)], label=g)
    ax.set_xticks(range(len(chain)), [c[1] for c in chain], fontsize=8)
    ax.set_yscale("log")
    ax.set_ylabel("mm (중앙값, p5–p95)")
    ax.set_title("단계별 위치 오차 사슬")
    ax.grid(axis="y", alpha=.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "error_chain.png"), dpi=110)
    plt.close(fig)
    # 3) 타이어 회전각(구멍 위치, 72° 주기)에 따른 지표: 랜덤 구멍 위치일 때만 의미가 있다
    rows_all = [r for g in names for r in groups[g] if r.get("spin_deg") is not None]
    if len({round(float(r["spin_deg"]) % 72, 1) for r in rows_all}) > 3:
        pick = [("transfer_slip_mm", "이송 미끄러짐 mm"), ("at_hub_phase_deg", "도착 구멍 각도 오차 °"),
                ("align_radial_mm", "정렬 뒤 반경 mm"), ("insert_lateral_mm", "삽입 옆 보정 mm"),
                ("final_phase_deg", "놓은 뒤 구멍 각도 오차 °"), ("cycle_s", "사이클 s")]
        fig, axes = plt.subplots(2, 3, figsize=(13, 6.5))
        for ax, (key, label) in zip(axes.ravel(), pick):
            for i, g in enumerate(names):
                pts = [(float(r["spin_deg"]) % 72, r[key]) for r in groups[g]
                       if r.get("spin_deg") is not None and r.get(key) is not None]
                if pts:
                    x, y = zip(*pts)
                    ax.scatter(x, y, s=14, color=colors[i % len(colors)], label=g)
            bad = [(float(r["spin_deg"]) % 72) for g in names for r in groups[g]
                   if r.get("spin_deg") is not None and r.get("result") not in (None, "mounted")]
            for x in bad:
                ax.axvline(x, color="red", alpha=.4, lw=1)
            ax.set_xlabel("타이어 회전각 mod 72° (구멍 위치)", fontsize=8)
            ax.set_title(label, fontsize=9)
            ax.grid(alpha=.3)
        axes.ravel()[0].legend(fontsize=8)
        fig.suptitle("구멍 위치에 따른 오차 (빨간 선: 장착 실패)", fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "vs_spin.png"), dpi=110)
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="*")
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="")
    ap.add_argument("--by", choices=["wheel", "label"], default="wheel", help="그림의 그룹: 바퀴별 또는 라벨(전/후)별")
    ap.add_argument("--compare", nargs="*", default=[], help="라벨=cycles.csv 여러 개(전후 비교)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rows = []
    for path in a.logs:
        rows += parse(path, a.label)
    for item in a.compare:
        label, path = item.split("=", 1)
        rows += read_csv(path, label)
    if not rows:
        sys.exit("장착 사이클이 없다")
    if a.logs:
        write_csv(rows, os.path.join(a.out, "cycles.csv"))
    key = "label" if a.compare or a.by == "label" else "wheel"
    groups = {}
    for r in rows:
        groups.setdefault(r[key] or "all", []).append(r)
    groups = dict(sorted(groups.items()))
    summary(groups, os.path.join(a.out, "summary.md"))
    plot(groups, a.out)
    print("%d cycles, groups %s → %s" % (len(rows), {g: len(v) for g, v in groups.items()}, a.out))


if __name__ == "__main__":
    main()
