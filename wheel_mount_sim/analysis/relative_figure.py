"""발표용 그림: 휠–허브 상대 측정(레이저 프로파일러) 원리와 실제 스캔 (2026-11-30).

    python3 wheel_mount_sim/analysis/relative_figure.py [--scan docs/.../FL_rel0_scan.npz] --out docs/troubleshooting/mount_errors/relative

출력: principle.png(원리: 옆 단면 + 축 방향 모습), scan_<이름>.png(시뮬레이션에서 실제로 잰 거리 프로파일 두 선).
"""
import argparse
import os

import numpy as np


def _font(plt):
    from matplotlib import font_manager
    for f in font_manager.findSystemFonts():
        if "NotoSansCJK-Regular" in f:
            font_manager.fontManager.addfont(f)
            plt.rcParams["font.family"] = font_manager.FontProperties(fname=f).get_name()
            break
    plt.rcParams["axes.unicode_minus"] = False


def principle(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, FancyArrowPatch, Rectangle
    _font(plt)
    fig, (a, b) = plt.subplots(1, 2, figsize=(15, 8.2), gridspec_kw=dict(width_ratios=[1.05, 1]))
    # ---------------- (a) 옆 단면 (mm, 세로 = 휠 축, 위가 그리퍼) ----------------
    E = 16.                                      # 어긋남을 보이게 과장(실제 0.2 mm)
    a.set_title("① 옆 단면: 한 번의 스캔에 휠과 허브가 같이 들어온다", fontsize=13, pad=10)
    a.add_patch(Rectangle((-120, 150), 240, 60, color="#2f6db5"))
    a.text(0, 180, "그리퍼 몸체", color="white", ha="center", va="center", fontsize=12)
    a.add_patch(Rectangle((-80, 140), 160, 10, color="#e8c21c"))
    a.text(95, 145, "레이저 프로파일러\n(선 레이저, 빔 수천 개)", fontsize=10, va="center")
    # 휠 결합면 패드(보어 Ø67.1 빼고), 휠 중심 = x 0
    for x0, x1 in ((-110, -33.55), (33.55, 110)):
        a.add_patch(Rectangle((x0, 46), x1 - x0, 14, color="#9aa0a6"))
    a.text(-108, 66, "휠 결합면 패드 (두께 14)", fontsize=10)
    a.plot([0, 0], [20, 140], ":", color="#1f5fbf", lw=1.5)
    a.text(-3, 128, "휠 보어 중심", color="#1f5fbf", fontsize=10, ha="right")
    # 허브: 면(32 mm 아래)과 파일럿(길이 12, Ø66.94), 허브 중심 = x E
    hub_face = 46 - 32
    a.add_patch(Rectangle((-120 + E, hub_face - 40), 240, 40, color="#5f6368"))
    a.add_patch(Rectangle((E - 33.47, hub_face), 66.94, 12, color="#f29a38"))
    a.text(E + 38, hub_face + 3, "허브 파일럿 끝 (Ø66.94, 길이 12)", fontsize=10, color="#b55d00")
    a.text(-118 + E, hub_face - 25, "허브 (고정)", color="white", fontsize=11)
    a.plot([E, E], [hub_face - 40, 140], ":", color="#d46b00", lw=1.5)
    a.text(E + 3, 128, "허브 파일럿 중심", color="#d46b00", fontsize=10)
    # 빔: 패드에 맞음(짧음) / 보어 지나 파일럿 끝에 맞음(김)
    for x in np.arange(-100, 101, 10):
        if abs(x) > 33.55:
            a.plot([x, x], [140, 60], color="#e53935", lw=1)
        elif abs(x - E) < 33.47:
            a.plot([x, x], [140, hub_face + 12], color="#e53935", lw=1)
    a.add_patch(Rectangle((-3, 96), E + 6, 16, color="white", zorder=3))
    a.annotate("", xy=(0, 104), xytext=(E, 104), arrowprops=dict(arrowstyle="<->", color="k", lw=2), zorder=4)
    a.text(E / 2, 113, "e", ha="center", fontsize=15, weight="bold", zorder=4)
    a.annotate("허브 앞 32 mm\n(스터드 닿기 직전)", xy=(-125, (46 + hub_face) / 2), fontsize=10, va="center", ha="right")
    a.plot([-122, -122], [hub_face, 46], color="k", lw=1)
    a.set_xlim(-200, 200)
    a.set_ylim(-45, 215)
    a.set_aspect("equal")
    a.axis("off")
    a.text(-195, -44, "빨간 빔: 패드에 맞으면 거리 ≈ 92 mm, 보어를 지나 파일럿 끝에 맞으면 ≈ 126 mm\n"
                      "※ 어긋남 e는 보이게 과장(실제 약 0.2 mm, 파일럿–보어 여유는 반경 0.08 mm)", fontsize=9.5)
    # ---------------- (b) 축 방향에서 본 모습 ----------------
    b.set_title("② 축 방향: 두 선의 '현 중점'으로 휠–허브 어긋남을 바로 잰다", fontsize=13, pad=10)
    ex, ey = 12., 8.                             # 과장
    b.add_patch(Circle((0, 0), 33.55, fill=False, ec="#1f5fbf", lw=2.2))
    b.text(-60, -38, "휠 보어 (패드 끝, Ø67.1)", color="#1f5fbf", fontsize=10)
    b.add_patch(Circle((ex, ey), 30.5, fill=True, fc="#fde3c4", ec="#d46b00", lw=2.2))
    b.text(ex + 6, ey + 33, "허브 파일럿 끝면", color="#b55d00", fontsize=10)
    for k, (dx, dy) in enumerate(((1, 0), (0, 1))):
        t = np.array([-62, 62])
        b.plot(t * dx, t * dy, color="#e53935", lw=2)
        b.text(64 * dx - 4 * dy, 64 * dy + 3 * dx, "선 A (x)" if k == 0 else "선 B (y)", color="#e53935", fontsize=11)
        # 휠 보어 현 중점(원 중심이 0 → 0), 파일럿 현 중점 = 파일럿 중심의 그 방향 좌표
        bm, pm = 0., (ex if k == 0 else ey)
        for c, col, lab in ((bm, "#1f5fbf", "보어 현 중점"), (pm, "#d46b00", "파일럿 현 중점")):
            b.plot(c * dx, c * dy, "o", color=col, ms=8)
    b.add_patch(FancyArrowPatch((0, -5), (ex, -5), arrowstyle="->", mutation_scale=18, color="k", lw=2))
    b.text(ex / 2, -12, "e_x", ha="center", fontsize=13, weight="bold")
    b.add_patch(FancyArrowPatch((-5, 0), (-5, ey), arrowstyle="->", mutation_scale=18, color="k", lw=2))
    b.text(-15, ey / 2, "e_y", fontsize=13, weight="bold", va="center")
    b.set_xlim(-90, 95)
    b.set_ylim(-110, 80)
    b.set_aspect("equal")
    b.axis("off")
    b.text(-88, -105, "원의 현 중점 = 원 중심의 그 방향 좌표\n"
                     "e = (파일럿 현 중점 − 보어 현 중점)  →  그리퍼를 e만큼 옆으로 옮겨 휠을 허브 축에 맞춤\n"
                     "로봇 자세 오차·캘리브레이션과 무관(같은 센서가 휠과 허브를 같이 봄)", fontsize=10.5)
    fig.suptitle("휠–허브 상대 측정 (그리퍼 레이저 프로파일러 2대, 허브 앞 32 mm에서 한 번)", fontsize=15, y=.98)
    fig.tight_layout(rect=(0, 0, 1, .95))
    path = os.path.join(out, "principle.png")
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def scan(path, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    _font(plt)
    d = np.load(path)
    s = d["s"] * 1000
    fig, axes = plt.subplots(2, 1, figsize=(13, 7.5), sharex=True)
    for ax, key, name in zip(axes, ("d0", "d1"), ("선 A (그리퍼 x 방향)", "선 B (그리퍼 y 방향)")):
        dist = d[key] * 1000
        ax.plot(s, dist, ".", ms=1.6, color="#e53935")
        ok = np.isfinite(dist)
        pad = ok & (np.abs(dist - np.nanmedian(dist)) < 3)
        ax.set_ylabel("빔 거리 mm")
        ax.set_title(name, fontsize=11)
        ax.invert_yaxis()
        ax.grid(alpha=.3)
        if pad.any():
            ax.axhline(np.nanmedian(dist[pad]), color="#5f6368", lw=.8, ls="--")
            ax.text(s[0] + 2, np.nanmedian(dist[pad]) - 1.5, "휠 패드 앞면", fontsize=10, color="#5f6368")
        deep = ok & ~pad
        if deep.any():
            ax.text(np.median(s[deep]), np.nanmedian(dist[deep]) - 1.5, "보어 너머 허브 파일럿 끝", fontsize=10,
                    color="#b55d00", ha="center")
    e = d["e"] * 1000
    axes[-1].set_xlabel("선 위치 mm (그리퍼 기준, 0 = 그리퍼 중심)")
    fig.suptitle(f"시뮬레이션 실제 스캔 (빔 {len(s)}개 × 2선): 잰 어긋남 e = ({e[0]:.3f}, {e[1]:.3f}) mm", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, .95))
    name = os.path.splitext(os.path.basename(path))[0].replace("_scan", "")
    p = os.path.join(out, f"scan_{name}.png")
    fig.savefig(p, dpi=110)
    plt.close(fig)
    return p


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--scan", nargs="*", default=[])
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    print(principle(a.out))
    for p in a.scan:
        print(scan(p, a.out))
