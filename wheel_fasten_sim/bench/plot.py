"""게인 시험 그래프 (Isaac 없이 돈다).

    python3 plot.py step  results/<스텝 시험 폴더> [...] [--side L] [--out 파일.png]
    python3 plot.py fasten results/<체결 시험 폴더> [...] [--out 파일.png]

step:   관절마다 +스텝 구간의 목표 대비 위치(°)와 속도(°/s). 여러 폴더(게인 후보)를 겹친다.
fasten: 체결 제어 스텝마다 ALIGN·ENGAGE의 진입 위치 오차(너트−목표, mm)와 팔 추종 오차
        (지령 관절각 FK 플랜지 − 실제 플랜지, mm). 여러 폴더를 색으로, 코너를 선으로 겹친다.
"""
import argparse
import glob
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

COLORS = ("#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e", "#17becf")


def label_of(folder):
    path = os.path.join(folder, "meta.json")
    meta = json.load(open(path)) if os.path.exists(path) else {}
    gain = meta.get("args", {}).get("gains", "asset")
    runs = os.path.join(folder, "runs.jsonl")
    if os.path.exists(runs):
        for line in open(runs):
            r = json.loads(line)
            for v in (r.get("gains_physx") or {}).values():
                return "%s (Kp %g, Kd %g)" % (gain, v["after"]["kp"][0], v["after"]["kd"][0])
    return gain


def plot_step(folders, side, out):
    data = []
    for folder in folders:
        files = sorted(glob.glob(os.path.join(folder, "step_trace_*.npz")))
        if not files:
            raise SystemExit(f"step_trace 없음: {folder}")
        data.append((label_of(folder), np.load(files[0])))
    joints = [str(j) for j in data[0][1]["joints"]]
    fig, axes = plt.subplots(len(joints), 2, figsize=(13, 2.3 * len(joints)), sharex=True)
    insets = [axes[row, 0].inset_axes([.55, .12, .42, .5]) for row in range(len(joints))]
    spans = [.01] * len(joints)
    for color, (label, d) in zip(COLORS, data):
        trace, cols = d["trace"], [str(c) for c in d["columns"]]
        plan, amplitude = d["plan"], float(d["amplitude"])
        col = {c: i for i, c in enumerate(cols)}
        for row, joint in enumerate(joints):
            step = next(i for i, (j, up) in enumerate(plan) if j == row and up == 1)
            mask = trace[:, 1] == step
            t = trace[mask, 0] - trace[mask, 0][0]
            q = trace[mask, col[f"{side}_q_{joint}"]]
            target = trace[mask, col[f"{side}_target_{joint}"]]
            start = target[0] - amplitude
            v = trace[mask, col[f"{side}_v_{joint}"]]
            ax = axes[row, 0]
            ax.plot(1000 * t, q - start, color=color, label=label)
            ax.axhline(amplitude, color="k", lw=.8, ls="--")
            ax.set_ylabel(f"{joint}\n변위 (°)")
            axes[row, 1].plot(1000 * t, v, color=color, label=label)
            axes[row, 1].set_ylabel("속도 (°/s)")
            # 확대 창: 목표 근처 정상상태(처짐)
            inset = insets[row]
            inset.plot(1000 * t, q - start - amplitude, color=color)
            tail = t > .3
            spans[row] = max(spans[row], 1.5 * float(np.max(np.abs(q[tail] - start - amplitude))))
    for inset, span in zip(insets, spans):
        inset.axhline(0, color="k", lw=.8, ls="--")
        inset.set_ylim(-span, span)
        inset.set_xlim(300, 800)
        inset.tick_params(labelsize=7)
        inset.set_title("정상상태: 목표 대비 오차 (°)", fontsize=7)
    axes[0, 1].legend(fontsize=8, loc="upper right")
    axes[0, 0].set_title(f"{side} 체결 로봇 스텝 응답 (+{amplitude:g}°): 위치")
    axes[0, 1].set_title("속도 (진동·흔들림)")
    axes[-1, 0].set_xlabel("스텝 후 시간 (ms)")
    axes[-1, 1].set_xlabel("스텝 후 시간 (ms)")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    return out


def plot_fasten(folders, out):
    states = ("ALIGN", "ENGAGE")
    fig, axes = plt.subplots(2, len(states), figsize=(13, 7.5))
    for color, folder in zip(COLORS, folders):
        label = label_of(folder)
        first = True
        for line in open(os.path.join(folder, "runs.jsonl")):
            run = json.loads(line)
            for corner, c in run["corners"].items():
                for k, state in enumerate(states):
                    series = np.array([s for s in (c.get("tracking") or {}).get(state, {}).get("series", [])],
                                      dtype=float)
                    if not len(series):
                        continue
                    t = 1000 * series[:, 0]
                    kw = dict(color=color, alpha=.6, lw=1, ls="-" if corner.endswith("L") else ":",
                              label=label if first else None)
                    axes[0, k].plot(t, series[:, 2], marker=".", ms=3, **kw)
                    axes[1, k].plot(t, series[:, 1], marker=".", ms=3, **kw)
                    first = False
    for k, state in enumerate(states):
        axes[0, k].axhline(.7, color="k", lw=.8, ls="--")
        axes[0, k].text(0, .72, "진입 기준 0.7 mm", fontsize=8)
        axes[0, k].set_title(f"{state}: 너트 − 목표 위치 오차 (진입 판정 값)")
        axes[0, k].set_ylabel("mm (로그)")
        axes[0, k].set_yscale("log")
        axes[1, k].set_title(f"{state}: 팔 추종 오차 (지령 FK 플랜지 − 실제)")
        axes[1, k].set_ylabel("mm")
        axes[1, k].set_xlabel("상태 진입 후 시간 (ms), 실선 L · 점선 R")
    axes[0, 0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kind", choices=("step", "fasten"))
    ap.add_argument("folders", nargs="+")
    ap.add_argument("--side", default="L", choices=("L", "R"))
    ap.add_argument("--out")
    a = ap.parse_args()
    for name in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK", "UnDotum"):
        found = next((f.name for f in matplotlib.font_manager.fontManager.ttflist if name in f.name), None)
        if found:
            plt.rcParams["font.family"] = found
            break
    plt.rcParams["axes.unicode_minus"] = False
    out = a.out or os.path.join(a.folders[-1], f"{a.kind}.png")
    print((plot_step(a.folders, a.side, out) if a.kind == "step" else plot_fasten(a.folders, out)))


if __name__ == "__main__":
    main()
