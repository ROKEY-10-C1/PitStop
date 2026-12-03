"""Generate CN7 control-tower wireframe artboards (plan-based menu: admin 4, developer 7)."""
import json
import sys
from pathlib import Path

OUT = Path(sys.argv[1])

BG, SURF, SURF2, LINE, WELL = "#142033", "#1C2B40", "#25374F", "#3A4F6B", "#18263A"
TEXT, MUTED, SUB, DIM = "#F1F4F8", "#BAC5D3", "#DAE0E8", "#9AA8BA"
OK, WAIT, STALL, FAULT, NONE, PURPLE = "#8FCFAE", "#74B0F5", "#F5A955", "#F27272", "#A3AEBD", "#BBA3EE"

ADMIN = [("Main", "종합 관제"), ("Production", "생산 실적"), ("Quality", "품질 관리"), ("Alarms", "장애 관리")]
DEV = [("Developer", "공정 분석"), ("Robot", "로봇 제어"), ("Vision", "비전 분석"), ("Precision", "정밀도 분석"),
       ("AmrAnalysis", "AMR 분석"), ("Experiment", "실험 및 비교"), ("Diagnostics", "시스템 진단")]

HEAD = """<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
<title>%s</title>
<script src="./support.js"></script>
</head>
<body>
<x-dc>
<helmet>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=IBM+Plex+Sans+KR:wght@400;500;600;700&amp;family=IBM+Plex+Mono:wght@400;500&amp;display=swap" rel="stylesheet">
<style>
body{margin:0;background:#142033}
a{color:#6CA8F0}a:hover{color:#9CC4F5}
.num{font-variant-numeric:tabular-nums}
.pg>section,.pg>div{flex:none !important}
</style>
</helmet>
"""

TAIL = """</x-dc>
<script type="text/x-dc" data-dc-script data-props='{"$preview":{"width":1440,"height":%d}}'>
class Component extends DCLogic {
  renderVals() { return {}; }
}
</script>
</body>
</html>
"""

BADGE = {"일부": (SUB, "solid"), "조건부": (SUB, "dotted"), "추가 필요": (DIM, "dashed")}


def badge(kind):
    if kind not in BADGE:
        return ""
    c, style = BADGE[kind]
    return (f'<span style="font-size: 14px; font-weight: 600; border: 1px {style} {c}; color: {c}; '
            f'border-radius: 4px; padding: 2px 8px; white-space: nowrap">데이터 {kind}</span>')


def pill(text, color, filled=True):
    if filled:
        return (f'<span style="font-size: 14px; font-weight: 700; color: {BG}; background: {color}; '
                f'border-radius: 4px; padding: 3px 8px; white-space: nowrap">{text}</span>')
    return (f'<span style="display: inline-flex; align-items: center; gap: 6px; color: {color}; white-space: nowrap">'
            f'<span style="width: 8px; height: 8px; border-radius: 50%; background: {color}"></span>{text}</span>')


def card(title, body, data=None, note=None, grow="1 1 360px", border=LINE, gap=12):
    b = badge(data) if data else ""
    n = f'<span style="font-size: 14px; color: {MUTED}">{note}</span>' if note else ""
    return (f'<section style="flex: {grow}; min-width: 0; background: {SURF}; border: 1px solid {border}; '
            f'border-radius: 10px; padding: 16px 20px; display: flex; flex-direction: column; gap: {gap}px">'
            f'<div style="display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 8px">'
            f'<h2 style="margin: 0; font-size: 17px; font-weight: 600">{title}</h2>'
            f'<div style="display: flex; gap: 10px; align-items: center">{n}{b}</div></div>{body}</section>')


def row(*cards, gap=16):
    return (f'<div style="display: flex; flex-wrap: wrap; gap: {gap}px; align-items: stretch">'
            + "".join(cards) + '</div>')


def kpi(label, value, note, data=None, color=TEXT):
    b = badge(data) if data else ""
    return (f'<div style="flex: 1 1 200px; min-width: 0; background: {SURF}; border: 1px solid {LINE}; border-radius: 10px; '
            f'padding: 14px 16px; display: flex; flex-direction: column; gap: 6px">'
            f'<div style="display: flex; justify-content: space-between; gap: 8px"><span style="font-size: 14px; color: {MUTED}">{label}</span>{b}</div>'
            f'<span class="num" style="font-size: 28px; font-weight: 500; color: {color}">{value}</span>'
            f'<span style="font-size: 14px; color: {MUTED}">{note}</span></div>')


def kpis(*items):
    return '<div style="display: flex; flex-wrap: wrap; gap: 12px">' + "".join(items) + '</div>'


def table(head, rows, right=()):
    th = "".join(f'<th style="padding: 6px 10px; font-weight: 500; border-bottom: 1px solid {LINE}; '
                 f'text-align: {"right" if i in right else "left"}">{h}</th>' for i, h in enumerate(head))
    body = ""
    for r in rows:
        tds = "".join(f'<td class="{"num" if i in right else ""}" style="padding: 6px 10px; border-bottom: 1px solid {SURF2}; '
                      f'text-align: {"right" if i in right else "left"}">{c}</td>' for i, c in enumerate(r))
        body += f"<tr>{tds}</tr>"
    return (f'<div style="overflow-x: auto; flex: 1 1 0"><table style="width: 100%; border-collapse: collapse; font-size: 15px">'
            f'<thead><tr style="color: {MUTED}">{th}</tr></thead><tbody>{body}</tbody></table></div>')


def kv(pairs):
    return "".join(f'<div style="display: flex; justify-content: space-between; gap: 12px; font-size: 15px; padding: 5px 0; '
                   f'border-bottom: 1px solid {SURF2}"><span style="color: {MUTED}">{k}</span><span class="num">{v}</span></div>'
                   for k, v in pairs)


def p(text):
    return (f'<p style="margin: 0; font-size: 14px; color: #E0CD94; border-left: 2px solid #8C7A45; padding-left: 8px">'
            f'<span style="font-weight: 600">설계 메모</span> · {text}</p>')


ALERT = ("정체", STALL, "좌측 체결 캐리지 R 이동 응답 지연", "3:12")


def nav(mode, active, tabs=None, tab_active=0):
    items = ADMIN if mode == "admin" else DEV
    sw = (f'<nav aria-label="모드" style="display: flex; gap: 4px; background: {SURF}; border: 1px solid {LINE}; border-radius: 8px; padding: 4px">'
          + "".join(f'<a href="{f}.dc.html" style="padding: 6px 14px; border-radius: 6px; font-size: 15px; text-decoration: none; '
                    f'{"background: " + LINE + "; color: " + TEXT + "; font-weight: 600" if m == mode else "color: " + MUTED}">{n}</a>'
                    for m, f, n in (("admin", ADMIN[0][0], "관리자"), ("dev", DEV[0][0], "개발자")))
          + '</nav>')
    menu = "".join(f'<a href="{f}.dc.html" style="padding: 8px 14px; font-size: 16px; text-decoration: none; white-space: nowrap; border-radius: 6px; '
                   f'{"background: " + SURF2 + "; color: " + TEXT + "; font-weight: 600; box-shadow: inset 0 -2px 0 " + WAIT if f == active else "color: " + MUTED}">{n}</a>'
                   for f, n in items)
    alert = ""
    if mode == "admin" and ALERT:
        lv, c, msg, el = ALERT
        alert = (f'<a href="Alarms.dc.html" style="display: inline-flex; align-items: center; gap: 8px; margin-left: 6px; padding: 6px 12px; border: 1px solid {c}; '
                 f'border-radius: 999px; background: #3D2E1C; color: {c}; font-size: 15px; text-decoration: none; white-space: nowrap">'
                 f'<span style="width: 9px; height: 9px; border-radius: 50%; background: {c}"></span><b>{lv}</b>'
                 f'<span style="color: {TEXT}">{msg}</span><span class="num">{el}</span></a>')
    out = (f'<header style="display: flex; align-items: center; gap: 18px; border-bottom: 1px solid {LINE}; padding-bottom: 10px">'
           f'<h1 style="margin: 0; font-size: 22px; font-weight: 700; white-space: nowrap">CN7 중앙관제</h1>'
           f'<nav aria-label="메뉴" style="display: flex; align-items: center; gap: 2px; flex: 1 1 auto; min-width: 0">{menu}{alert}</nav>'
           f'<span style="font-size: 14px; color: {MUTED}; white-space: nowrap">sim <span class="num">01:42:18</span></span>'
           f'<span style="font-size: 14px; font-weight: 600; border: 1px solid {NONE}; color: {MUTED}; border-radius: 4px; padding: 2px 8px; white-space: nowrap">예시 값</span>'
           f'{sw}</header>')
    if tabs:
        out += ('<div style="display: flex; flex-wrap: wrap; gap: 6px">'
                + "".join(f'<span style="padding: 5px 14px; border-radius: 999px; font-size: 15px; '
                          f'{"background: " + LINE + "; color: " + TEXT if i == tab_active else "border: 1px solid " + LINE + "; color: " + MUTED}">{t}</span>'
                          for i, t in enumerate(tabs)) + '</div>')
    return out


VIEW_H = 900  # 한 화면(1440×900) 안에 들어가야 한다


def page(file, title, mode, body, height=VIEW_H, tabs=None, tab_active=0):
    height = VIEW_H
    html = (HEAD % title
            + f'<div class="pg" style="font-family: \'IBM Plex Sans KR\', sans-serif; color: {TEXT}; background: {BG}; min-height: {height}px; '
              f'box-sizing: border-box; padding: 16px 24px; display: flex; flex-direction: column; gap: 12px">'
            + nav(mode, file, tabs, tab_active) + body + '</div>\n' + TAIL % height)
    (OUT / f"{file}.dc.html").write_text(html, encoding="utf-8")


def bar(left, width, color, label="", hatch=False):
    bg = (f"repeating-linear-gradient(45deg, {color}, {color} 4px, transparent 4px, transparent 8px)" if hatch else color)
    return (f'<div title="{label}" style="position: absolute; top: 3px; bottom: 3px; left: {left}%; width: {width}%; '
            f'background: {bg}; border-radius: 3px; font-size: 14px; color: {TEXT if color == "#5F7390" else BG}; overflow: hidden; white-space: nowrap; '
            f'padding-left: 4px; box-sizing: border-box; line-height: 16px">{label if not hatch else ""}</div>')


def lane(name, bars):
    return (f'<div style="display: flex; align-items: center; gap: 12px"><span style="flex: 0 0 110px; font-size: 15px; color: {SUB}">{name}</span>'
            f'<div style="flex: 1 1 auto; position: relative; height: 22px; background: {WELL}; border-radius: 4px">{"".join(bars)}</div></div>')


# ---------------------------------------------------------------- 관리자
def cell_map():
    """차를 세로로: 전륜(+x)이 위, 후륜이 아래. 좌측 레일이 왼쪽."""
    W, H = 560, 400
    y = lambda xm: round(24 + (5.6 - xm) / 7.4 * (H - 48), 1)   # World x 5.6(위) .. -1.8(아래)
    LX, RX, CX = 70, W - 70, W // 2
    ARM = "#D2A76A"
    o = [f'<svg viewBox="0 0 {W} {H}" style="width: 100%; height: 100%; display: block" role="img" aria-label="셀 배치: 차량 세로, 전륜 위">']
    for rx, name in ((LX, "좌측 레일"), (RX, "우측 레일")):
        o.append(f'<rect x="{rx - 4}" y="14" width="8" height="{H - 28}" rx="4" fill="#4A6080"></rect>')
    o.append(f'<text x="{LX}" y="{H - 2}" fill="{MUTED}" font-size="14" text-anchor="middle">좌측 레일</text>'
             f'<text x="{RX}" y="{H - 2}" fill="{MUTED}" font-size="14" text-anchor="middle">우측 레일</text>')
    # 차체
    top, bot = y(4.5), y(-0.7)
    o.append(f'<rect x="{CX - 95}" y="{top}" width="190" height="{bot - top}" rx="40" fill="#7F93AE" stroke="#A9B9CE" stroke-width="2"></rect>'
             f'<rect x="{CX - 62}" y="{y(2.6)}" width="124" height="{y(1.2) - y(2.6)}" rx="10" fill="#2E415C"></rect>'
             f'<text x="{CX}" y="{y(2.6) + 30}" fill="{TEXT}" font-size="16" font-weight="600" text-anchor="middle">차량 #013</text>'
             f'<text x="{CX}" y="{y(2.6) + 54}" fill="{OK}" font-size="14" text-anchor="middle">AMR 1 · B 도킹</text>'
             f'<text x="{CX}" y="{top - 6}" fill="{SUB}" font-size="14" text-anchor="middle">▲ 전방(전륜)</text>')
    # 바퀴: 전륜 체결 완료(초록), 후륜 가조립(파랑), RR 체결 중(초록 테두리)
    wheels = {"FL": (3.3, -1, OK, True), "FR": (3.3, 1, OK, True), "RL": (0.6, -1, WAIT, True), "RR": (0.6, 1, OK, False)}
    for k, (xm, sd, c, fill) in wheels.items():
        wx = CX + sd * 95 - 11
        o.append(f'<rect x="{wx}" y="{y(xm) - 24}" width="22" height="48" rx="5" fill="{c if fill else "none"}" stroke="{c}" stroke-width="3"></rect>'
                 f'<text x="{CX + sd * 60}" y="{y(xm) + 5}" fill="{TEXT}" font-size="14" text-anchor="middle">{k}</text>')
    # 캐리지
    def carriage(rx, xm, label, color, side, target=None):
        if target is not None:
            o.append(f'<rect x="{rx - 18}" y="{y(target) - 18}" width="36" height="36" rx="6" fill="none" stroke="{color}" stroke-width="2" stroke-dasharray="5 4"></rect>'
                     f'<line x1="{rx}" y1="{y(xm) + 18}" x2="{rx}" y2="{y(target) - 20}" stroke="{color}" stroke-width="2" stroke-dasharray="4 4"></line>')
        o.append(f'<rect x="{rx - 16}" y="{y(xm) - 16}" width="32" height="32" rx="6" fill="{color}"></rect>')
        tx = rx - 26 if side < 0 else rx + 26
        o.append(f'<text x="{tx}" y="{y(xm) + 5}" fill="{color if color != "#8193AB" else SUB}" font-size="14" text-anchor="{"end" if side < 0 else "start"}">{label}</text>')
    G = "#8193AB"
    carriage(LX, -0.33, "장착 P0", G, -1)
    carriage(LX, 3.6, "체결 → R", STALL, -1, target=2.27)
    carriage(RX, -0.33, "장착 P0", G, 1)
    carriage(RX, 2.27, "체결 R", OK, 1)
    # 작업 중 팔: 우측 체결 → RR
    ex, ey = RX - 70, y(1.6)
    o.append(f'<polyline points="{RX},{y(2.27)} {ex},{ey} {CX + 106},{y(0.6)}" fill="none" stroke="{ARM}" stroke-width="7" stroke-linejoin="round"></polyline>'
             f'<circle cx="{ex}" cy="{ey}" r="7" fill="{ARM}"></circle>')
    # 눈금
    for xm in (4, 2, 0):
        o.append(f'<text x="{LX + 62}" y="{y(xm) + 5}" fill="{DIM}" font-size="14" text-anchor="middle">x {xm} m</text>')
    o.append('</svg>')
    return "".join(o)


def side_card(name, state, color, detail, elapsed):
    return (f'<section style="flex: 1 1 0; min-height: 0; background: {SURF}; border: 1px solid {LINE}; border-radius: 10px; padding: 14px 16px; '
            f'display: flex; flex-direction: column; gap: 8px">'
            f'<div style="display: flex; justify-content: space-between"><span style="font-size: 15px; color: {SUB}">{name}</span>'
            f'<span class="num" style="font-size: 15px; color: {MUTED}">경과 {elapsed}</span></div>'
            f'<span style="font-size: 22px; font-weight: 700; color: {color}">{state}</span>'
            f'<span style="font-size: 15px; color: {SUB}">{detail}</span></section>')


def chips(label, items):
    out = f'<div style="display: flex; align-items: center; gap: 8px"><span style="flex: 0 0 56px; font-size: 15px; color: {SUB}">{label}</span>'
    for text, state in items:
        c = {"done": ("#1F3A30", OK), "now": ("#1D3350", WAIT), "stall": ("#3A2A16", STALL), "todo": (SURF2, DIM)}[state]
        out += (f'<span style="flex: 1 1 0; min-width: 0; text-align: center; font-size: 14px; padding: 8px 4px; border-radius: 6px; '
                f'background: {c[0]}; color: {c[1]}; white-space: nowrap; overflow: hidden">{text}</span>')
    return out + '</div>'


def main():
    col = lambda *c: f'<div style="flex: 0 0 300px; display: flex; flex-direction: column; gap: 12px">{"".join(c)}</div>'
    amr = "".join(f'<span style="display: inline-flex; gap: 6px; align-items: center"><span style="color: {MUTED}">{a}</span>{b}</span>'
                  for a, b in (("AMR 1", "B 도킹"), ("AMR 2", "출고 통로"), ("AMR 3", "충전"), ("입고 대기", "2 · 3"), ("출고", "1 완료")))
    body = (
        kpis(kpi("전체 공정 상태", "정체", "후륜 체결 준비 중", None, STALL), kpi("오늘 생산량", "[n] 대", "출고 완료 기준"),
             kpi("공정 성공률", "[%]", "오늘 종료한 사이클"), kpi("평균 사이클", "[s]", "성공 실행"),
             kpi("활성 장애", "1 건", "정체 1", None, STALL))
        + '<div style="display: flex; gap: 12px; height: 466px">'
        + col(side_card("좌측 장착", "후륜 가조립 완료", WAIT, "RL · PARK · 캐리지 P0", "0:41"),
              side_card("좌측 체결", "캐리지 R 이동 지연", STALL, "RL 체결 대기 · 기준 0:32 초과", "3:12"))
        + f'<section style="flex: 1 1 auto; min-width: 0; background: {SURF}; border: 1px solid {LINE}; border-radius: 10px; padding: 12px 16px; display: flex; flex-direction: column; gap: 8px">'
          f'<div style="display: flex; justify-content: space-between; font-size: 16px; font-weight: 600"><span>셀 배치 · 차량 #013</span>'
          f'<span style="font-size: 14px; font-weight: 400; color: {MUTED}">실선 = 현재 · 점선 = 목표</span></div>'
          f'<div style="flex: 1 1 auto; min-height: 0">{cell_map()}</div>'
          f'<div style="display: flex; flex-wrap: wrap; gap: 18px; font-size: 14px; border-top: 1px solid {LINE}; padding-top: 8px">{amr}</div></section>'
        + col(side_card("우측 장착", "후륜 가조립 완료", WAIT, "RR · PARK · 캐리지 P0", "0:39"),
              side_card("우측 체결", "RR 체결 중", OK, "너트 3/5 · 캐리지 R", "0:18 / 0:28"))
        + '</div>'
        + f'<section style="background: {SURF}; border: 1px solid {LINE}; border-radius: 10px; padding: 12px 16px; display: flex; flex-direction: column; gap: 8px">'
          + chips("AMR", [("입고", "done"), ("B 도킹 유지", "now"), ("출차", "todo"), ("출고", "todo"), ("충전", "todo")])
          + chips("장착", [("전륜 파지 ‖ 도킹", "done"), ("전륜 장착", "done"), ("후륜 파지", "done"), ("P0 이동", "done"), ("후륜 장착", "done"), ("복귀", "todo")])
          + chips("체결", [("전륜 체결", "done"), ("재장전", "done"), ("R 이동", "stall"), ("후륜 체결", "todo"), ("완료 확인", "todo"), ("복귀", "todo")])
          + '</section>'
        + f'<footer style="margin-top: auto; display: flex; flex-wrap: wrap; gap: 18px; font-size: 14px; color: {MUTED}">'
          + "".join(pill(t, c, False) for t, c in (("ROS 2 수신", OK), ("DB 연결", OK), ("Collector", OK), ("인식 PC 응답 0.4 s", OK), ("AMR 안전 정상", OK)))
          + '<span style="margin-left: auto">최근 수신 01:42:16</span></footer>')
    page("Main", "종합 관제", "admin", body)


def production():
    runs = [("#44", 340.8, "성공"), ("#43", 452.8, "성공"), ("#42", 436.7, "성공"), ("#41", 423.9, "중단"), ("#40", 17.9, "중단")]
    bars = "".join(
        f'<div style="display: flex; align-items: center; gap: 12px"><span class="num" style="flex: 0 0 44px; font-size: 15px">{r}</span>'
        f'<div style="flex: 1 1 auto; height: 20px; background: {WELL}; border-radius: 4px; position: relative">'
        f'<div style="position: absolute; left: 0; top: 3px; bottom: 3px; width: {v / 500 * 100:.1f}%; background: {OK if s == "성공" else FAULT}; border-radius: 3px"></div></div>'
        f'<span class="num" style="flex: 0 0 120px; text-align: right; font-size: 15px; color: {SUB}">{v} s · {s}</span></div>' for r, v, s in runs)
    body = (
        kpis(kpi("오늘 완료", "[n] 대", "출고 받침대 기준", "있음"), kpi("중단", "[n] 회", "aborted 실행", "있음", FAULT),
             kpi("성공률", "[%]", "종료한 사이클 기준", "있음"), kpi("평균 사이클", "[s]", "성공 실행 · sim s", "있음"),
             kpi("최근 사이클", "340.8 s", "실행 #44", "있음"))
        + row(card("최근 실행 사이클 시간", bars + p("실제 DB 값(12-02). 레일 이동 시간 차이로 #42·#43이 #44보다 110 s 길다 → 개발자 › 공정 분석."), "있음", grow="999 1 640px"),
              card("오늘 시간대별 생산", '<div style="display: flex; align-items: flex-end; gap: 8px; height: 140px">'
                   + "".join(f'<div style="flex: 1 1 0; display: flex; flex-direction: column; align-items: center; gap: 4px"><div style="width: 100%; height: {h}px; background: {WAIT}; border-radius: 3px"></div><span class="num" style="font-size: 14px; color: {DIM}">{t}</span></div>'
                             for t, h in (("09", 40), ("10", 80), ("11", 60), ("13", 100), ("14", 70), ("15", 30)))
                   + '</div>' + p("막대 높이는 예시."), "있음", grow="1 1 360px"))
        + card("실행 이력", table(["실행", "차량·주문", "시작", "사이클", "결과", "중단 사유"],
                                  [["#44", "1 · [주문]", "12-02 20:47", "340.8 s", pill("성공", OK, False), "—"],
                                   ["#43", "1 · [주문]", "12-02 20:07", "452.8 s", pill("성공", OK, False), "—"],
                                   ["#41", "1 · [주문]", "12-02 19:20", "423.9 s", pill("중단", FAULT, False), f'<span style="color: {NONE}">기록 없음 · 추가 필요</span>'],
                                   ["#40", "1 · [주문]", "12-02 18:29", "17.9 s", pill("중단", FAULT, False), f'<span style="color: {NONE}">기록 없음 · 추가 필요</span>']], right=(3,))
               + p("중단 사유는 지금 시퀀서 로그(timeout 장치·명령)에만 있다. collector가 runs에 넣어야 한다."), "일부"))
    page("Production", "생산 실적", "admin", body, 1100, ["전체", "생산량", "시간", "성공률", "이력"], 0)


def quality():
    w = lambda m, f: (f'<span style="display: inline-flex; gap: 4px">{pill("장착", OK if m else FAULT, False)}{pill("체결", OK if f else (NONE if f is None else FAULT), False)}</span>')
    body = (
        kpis(kpi("타이어 검사", "[n] 개", "배출구 카메라 · 오늘", "있음"), kpi("타이어 불량", "[n] 개", "교체 [n]", "있음", STALL),
             kpi("바퀴 장착 성공", "[n]/[n]", "가조립 판정 통과", "있음"), kpi("바퀴 체결 성공", "[n]/[n]", "너트 5/5", "있음"),
             kpi("재시도", "[n] 회", "바퀴 작업 재시도", "있음"))
        + card("차량별 바퀴 결과", table(["차량", "FL", "FR", "RL", "RR", "타이어 판정", "결과"],
                                       [["#013", w(1, 1), w(1, 1), w(1, 1), w(1, None), "4/4 통과", pill("진행 중", WAIT, False)],
                                        ["#012", w(1, 1), w(1, 1), w(1, 1), w(1, 1), "3/4 · 교체 1", pill("합격", OK, False)],
                                        ["#011", w(1, 1), w(1, 1), w(1, 0), w(1, 1), "4/4 통과", pill("불합격 · RL 체결", FAULT, False)]])
               + p("원본: DB wheel_results(mounted·fastened·retries), tire_inspections."), "있음")
        + row(card("타이어 검사", kv([("모델", "YOLO11n · 결함 6종"), ("판정 기준", "NG 장 2장 이상"), ("오늘 NG 유형", "[긁힘 n · 구멍 n · …]"), ("판정 없음(3 s 초과)", "[n]")])
                   + p("불량 타이어 영상은 비전 분석 › 타이어 검사에서."), "있음"),
              card("장착 품질", kv([("가조립 판정(judge)", "[ok/n]"), ("허브 대비 gap·tilt·위상", "—")])
                   + p("judge 결과만 있다. 정밀 측정값은 장착 feedback에 없어 추가 필요."), "일부"),
              card("체결 품질", kv([("안착 오차 최대", "0.09 mm"), ("너트 체결", "5/5 × 4"), ("너트 밀림 최대", "[mm]"), ("재장전 매거진 오차", "[mm]")])
                   + p("체결 feedback ctrl 지표. 단계 끝 값을 DB에 저장해야 이력이 된다."), "일부")))
    page("Quality", "품질 관리", "admin", body, 1100, ["전체", "타이어", "장착", "체결", "차량"], 0)


def alarms():
    field = lambda k, v: (f'<div style="display: flex; gap: 12px; font-size: 15px; padding: 6px 0; border-bottom: 1px solid {SURF2}">'
                          f'<span style="flex: 0 0 96px; color: {MUTED}">{k}</span><span style="flex: 1 1 auto">{v}</span></div>')
    active = (f'<div style="display: flex; flex-wrap: wrap; gap: 20px">'
              f'<div style="flex: 1 1 420px; min-width: 0">'
              + field("심각도", pill("경고 · 정체", STALL)) + field("발생 시각", '<span class="num">10:24:32</span> · sim <span class="num">01:31:07</span>')
              + field("발생 장치", "좌측 체결 캐리지") + field("발생 작업", "후륜 체결 전 R 이동") + field("발생 원인", f'이동 명령 응답이 기준 0:32를 넘음 <span style="font-size: 14px; color: {DIM}">rail/left R:move busy</span>')
              + field("공정 영향", "좌후륜(RL) 체결 대기 · 차량 #013 출차 지연") + field("경과 시간", f'<span class="num" style="color: {STALL}">3:12</span>')
              + '</div><div style="flex: 1 1 360px; min-width: 0; display: flex; flex-direction: column; gap: 10px">'
              + f'<div style="background: {SURF2}; border-radius: 8px; padding: 12px 14px"><div style="font-size: 14px; color: {MUTED}">대응 안내</div>'
                f'<div style="font-size: 16px; margin-top: 6px">1. 좌측 레일 캐리지 위치·이동 상태 확인<br>2. 좌측 장착 로봇이 PARK인지(이동 인터록) 확인<br>3. 풀리지 않으면 작업 중단 결정</div></div>'
              + field("처리 상태", f'{pill("발생", STALL, False)} → 확인 → 해제')
              + field("관련 기록", '<a href="#">차량 #013</a> · <a href="#">실행 #45</a> · <a href="#">MCAP rail_left/R/move</a>')
              + '</div></div>')
    mapping = table(["원본", "심각도", "보이는 원인", "대응"],
                    [["fail:vision", pill("작업 중단", FAULT, False), "카메라가 스터드·타이어를 찾지 못함", "비전 영상 확인"],
                     ["fail:not_at_pick", pill("경고", STALL, False), "집을 위치에 타이어 없음", "공급 벨트·불량 교체 확인"],
                     ["fail:not_mounted", pill("작업 중단", FAULT, False), "가조립 안 된 바퀴에 체결 요청", "장착 결과 확인"],
                     ["시퀀서 timeout", pill("작업 중단", FAULT, False), "명령 응답 120 s 초과", "해당 장치 상태 확인"],
                     ["/amr_&lt;k&gt;/safety", pill("안전 정지", PURPLE, False), "AMR 보호 구역 침범", "통로 장애물 확인"],
                     ["/cell/hold_state", pill("경고", STALL, False), "외부 일시정지", "사유 확인 후 해제"]])
    body = (
        kpis(kpi("활성", "1 건", "경고(정체) 1", "있음", STALL), kpi("확인 대기", "0 건", "", "있음"),
             kpi("오늘 발생", "[n] 건", "해제 [n]", "있음"), kpi("평균 해제 시간", "[s]", "발생 → 해제", "일부"))
        + card("활성 알람", active, "있음", border=STALL)
        + row(card("발생 이력", table(["시각", "심각도", "장치·작업", "원인", "상태"],
                                     [["10:24:32", pill("경고", STALL, False), "좌측 체결 캐리지", "R 이동 응답 지연", "발생"], ["09:58:40", pill("작업 중단", FAULT, False), "우측 체결 · RR", "스터드 미검출", "해제 40 s"],
                                      ["10:02:11", pill("안전 정지", PURPLE, False), "AMR 1 · 출고 통로", "보호 구역 침범", "해제 4 s"],
                                      ["09:41:50", pill("경고", STALL, False), "좌측 장착 · FL", "타이어 없음(교체 대기)", "해제 9 s"]]), "있음", grow="999 1 700px"),
              card("대응 기준", kv([("오류 코드 → 원인 문장", "대응 탭에서 관리"), ("심각도", "경고 · 작업 중단 · 안전 정지"), ("처리 흐름", "발생 → 확인 → 해제")]) + p("변환 표 전체는 README 7.2절."), "일부", grow="1 1 360px")))
    page("Alarms", "장애 관리", "admin", body, 1010, ["전체", "활성 알람", "발생 이력", "대응"], 0)


# ---------------------------------------------------------------- 개발자
def developer():
    S = 200.
    b = lambda a, z, c, t="", h=False: bar(round(a / S * 100, 2), round((z - a) / S * 100, 2), c, t, h)
    lanes = (lane("AMR 1", [b(0, 22, NONE, "입고"), b(22, 190, "#5F7390", "도킹 유지"), b(190, 200, NONE, "출차")])
             + lane("장착 L", [b(0, 59, WAIT, "전륜 파지"), b(59, 75, WAIT, "장착"), b(130, 146, WAIT, "후륜 파지"), b(146, 165, WAIT, "장착")])
             + lane("장착 R", [b(0, 58, WAIT, "전륜 파지"), b(58, 74, WAIT, "장착"), b(130, 145, WAIT, "후륜 파지"), b(145, 163, WAIT, "장착")])
             + lane("체결 L", [b(78, 106, PURPLE, "전륜 체결"), b(106, 118, "#5F7390", "재장전"), b(118, 160, STALL, "", True), b(165, 194, PURPLE, "후륜 체결")])
             + lane("체결 R", [b(78, 107, PURPLE, "전륜 체결"), b(107, 118, "#5F7390", "재장전"), b(118, 160, STALL, "", True), b(163, 185, PURPLE, "후륜 체결")])
             + lane("장착 캐리지 L", [b(76, 110, NONE, "P+→P0")]) + lane("장착 캐리지 R", [b(76, 104, NONE, "P+→P0")])
             + lane("체결 캐리지 L", [b(112, 118, NONE, "F→R")]) + lane("체결 캐리지 R", [b(112, 117, NONE, "F→R")])
             + f'<div class="num" style="display: flex; justify-content: space-between; margin-left: 122px; font-size: 14px; color: {DIM}"><span>0 s</span><span>50</span><span>100</span><span>150</span><span>200</span></div>')
    body = (
        kpis(kpi("실행 #44 로봇 공정", "197.5 s", "첫 로봇 시작 → 마지막 종료", "있음"), kpi("실행 전체", "340.8 s", "AMR 충전 복귀까지", "있음"),
             kpi("임계 경로", "[단계 체인]", "시퀀서 상태 필요", "일부"), kpi("선행 대기 합", "—", "빗금 구간", "추가 필요", NONE))
        + card("통합 공정 타임라인 · 실행 #44", lanes, "있음", note="빗금 = 선행 작업 대기(명령 간격으로 추정)", gap=6)
        + row(card("단계별 시간 · 기준 비교", '<div style="display: flex; gap: 20px">'
                   + table(["전륜", "#44", "최근 성공 중앙값"], [["타이어 대기 *", "[s]", "[s]"], ["파지", "[s]", "[s]"], ["장착", "18.5", "[s]"], ["체결", "28.4", "[s]"]], right=(1, 2))
                   + table(["후륜 · 이동", "#44", "최근 성공 중앙값"], [["장착 캐리지 이동", "33.8", "[s]"], ["체결 캐리지 이동", "5.3", "[s]"], ["장착", "18.7", "[s]"], ["체결", "28.3", "[s]"]], right=(1, 2))
                   + '</div>', "있음", note="* 도킹과 병렬인 정상 대기, 병목에서 제외", grow="999 1 600px"),
              card("병목 후보", kv([("병렬이 깨진 구간", "재장전 후 42 s 대기"), ("다음 확인", "R 이동 조건(장착 PARK)")])
                   + p("대기 원인은 시퀀서 상태 토픽이 있어야 확정."), "일부", grow="1 1 360px")))
    page("Developer", "공정 분석", "dev", body, 1300, ["전체", "시간", "병렬 작업", "병목"], 0)


def robot():
    vals = [["—"] * 6 for _ in range(4)]
    heat = (f'<div style="display: grid; grid-template-columns: 90px repeat(6, minmax(0, 1fr)); gap: 6px; font-size: 15px">'
            + '<span></span>' + "".join(f'<span style="text-align: center; color: {MUTED}">J{i}</span>' for i in range(1, 7))
            + "".join(f'<span style="color: {SUB}; align-self: center">{r}</span>' + "".join(
                f'<span class="num" style="text-align: center; padding: 14px 0; border-radius: 6px; background: {SURF2}; color: {DIM}">—</span>' for _ in range(6))
                for r in ("장착 L", "장착 R", "체결 L", "체결 R")) + '</div>')
    body = (
        f'<div style="display: flex; align-items: center; gap: 10px"><span style="font-size: 15px; color: {MUTED}">로봇</span>'
        f'<div style="display: flex; background: {SURF}; border: 1px solid {LINE}; border-radius: 6px; padding: 3px">' + "".join(
            f'<span style="padding: 5px 12px; border-radius: 4px; font-size: 15px; {"background: " + LINE + "; color: " + TEXT if i == 2 else "color: " + MUTED}">{n}</span>'
            for i, n in enumerate(("장착 L", "장착 R", "체결 L", "체결 R"))) + '</div></div>'
        + row(card("관절 부하 히트맵 · 단계별 최대 |effort|", heat + p("가상 상대 부하 지표. effort가 구동 토크인지 확인 전이라 정격 부하율이 아니다. 칸을 누르면 아래 시계열로."), "조건부", grow="1 1 560px"),
              card("관절 시간 비교 · 두 실행", kv([("기준 / 비교 실행", "#43 / #44"), ("공통 이동 구간", "J2 −40° → 10°"), ("소요 시간", "[s] → [s]"), ("변화율", "[%]")])
                   + p("기존 actuator_web 계산 재사용. 원본은 MinIO MCAP(읽기 키 필요)."), "조건부", grow="1 1 400px"))
        + row(card("위치 · 속도 시계열 · 체결 L J3", f'<svg viewBox="0 0 1000 160" preserveAspectRatio="none" style="width: 100%; height: 160px; background: {WELL}; border-radius: 6px" role="img" aria-label="관절 위치와 속도 시계열 예시">'
                   f'<polyline fill="none" stroke="{WAIT}" stroke-width="2" points="0,120 150,118 260,60 420,58 520,100 700,102 820,40 1000,42"></polyline>'
                   f'<polyline fill="none" stroke="{STALL}" stroke-width="2" stroke-dasharray="6 4" points="0,120 150,118 250,58 420,58 515,102 700,102 815,38 1000,40"></polyline></svg>'
                   + p("실선 = 실제(joint_states 50 Hz), 점선 = 명령 목표. 명령 목표는 지금 발행되지 않는다."), "일부", grow="999 1 640px"),
              card("관절 추종 오차 · 유지보수", kv([("최대 추종 오차", "[°]"), ("정착 시간", "[s]"), ("누적 이동량(오늘)", "[rev]"), ("게인", "Kp 14000 · ζ 1.5 (730ada2)")])
                   + p("목표 각도가 없어 추가 수집 필요. 누적 이동량은 joint_states로 계산 가능."), "추가 필요", grow="1 1 360px")))
    page("Robot", "로봇 제어", "dev", body, 880, ["전체", "관절 시간", "위치", "속도", "부하"], 0)


def vision():
    stud = (f'<div style="position: relative; height: 200px; background: {WELL}; border-radius: 8px">'
            f'<div style="position: absolute; left: 50%; top: 50%; width: 150px; height: 150px; margin: -75px 0 0 -75px; border: 1px dashed {DIM}; border-radius: 50%"></div>'
            + "".join(f'<div style="position: absolute; left: calc(50% + {x}px); top: calc(50% + {y}px); width: 22px; height: 22px; margin: -11px 0 0 -11px; border: 2px solid {OK}; border-radius: 50%"></div>'
                      f'<div style="position: absolute; left: calc(50% + {x + dx}px); top: calc(50% + {y + dy}px); width: 8px; height: 8px; margin: -4px 0 0 -4px; background: {STALL}; border-radius: 50%"></div>'
                      for x, y, dx, dy in ((0, -75, 2, 1), (71, -23, 1, 2), (44, 61, -2, 1), (-44, 61, 1, -1), (-71, -23, 2, 0)))
            + f'<div class="num" style="position: absolute; left: 12px; bottom: 10px; font-size: 14px; color: {SUB}">PCD 114.3 mm · 72° 간격</div></div>')
    body = (
        kpis(kpi("체결 비전 시도", "4 회", "실행 20261202-210349 · 4/4 채택", "일부"), kpi("인식 PC 왕복", "[s]", "/cn7_vision request→result", "있음"),
             kpi("거짓 완료 의심", "0 건", "done인데 위상·안착 허용 밖", "일부"), kpi("타이어 NG", "[n] / [n]", "배출구 카메라", "있음"))
        + row(card("체결 · 스터드 정합", stud + p("초록 = 기준 패턴, 주황 = 검출 스터드. 검출 좌표는 로컬 CN7_FASTEN_LOG trace에만 있다."), "일부", grow="1 1 420px"),
              card("체결 · 시도별 결과", table(["바퀴·시도", "스터드", "pattern_phase", "위치 오차", "판정"],
                                             [["FL · 1", "5/5", "[°]", "[mm]", pill("채택", OK, False)], ["FR · 1", "5/5", "[°]", "[mm]", pill("채택", OK, False)],
                                              ["RL · 1", "5/5", "[°]", "[mm]", pill("채택", OK, False)], ["예 · 8ffd812", "5/5", "7.9°", "13.2 mm", pill("거짓 완료", FAULT, False)]], right=(2, 3))
                   + p("feedback ctrl에는 vision.attempts·frames만. 시도별 오차는 로컬 로그 → collector 수집 필요."), "일부", grow="999 1 600px"))
        + row(card("장착 · D405 타이어 인식", kv([("검출 성공률", "—"), ("타이어 자세 오차", "—"), ("처리 시간", "/cn7_vision 왕복으로 계산 가능")])
                   + p("장착 집기 비전 결과는 지금 어디에도 기록되지 않는다."), "추가 필요"),
              card("타이어 검사 · 배출구", kv([("모델", "YOLO11n"), ("결함", "타이어 긁힘·구멍·이질 재질·변형, 휠 긁힘·찍힘"), ("판정", "NG 장 2장 이상 → NG"), ("score · ng_frames", "tire_inspections")])
                   + p("판정 영상은 MinIO(bucket·object_key)."), "있음")))
    page("Vision", "비전 분석", "dev", body, 940, ["전체", "장착", "체결", "타이어 검사"], 0)


def precision():
    bars = "".join(
        f'<div style="flex: 1 1 0; display: flex; flex-direction: column; align-items: center; gap: 6px">'
        f'<div style="width: 100%; height: 150px; display: flex; align-items: flex-end; position: relative">'
        f'<div style="position: absolute; left: 0; right: 0; bottom: 120px; border-top: 1px dashed {FAULT}"></div>'
        f'<div style="width: 100%; height: {h}px; background: {WAIT}; border-radius: 4px 4px 0 0"></div></div>'
        f'<span class="num" style="font-size: 14px; color: {SUB}">{w} · {v}</span></div>' for w, h, v in (("FL", 18, "0.09"), ("FR", 30, "[mm]"), ("RL", 24, "[mm]"), ("RR", 28, "[mm]")))
    body = (
        card("넘겨받는 자리 · 장착 종료 자세 → 체결 결과", table(
            ["바퀴", "체결이 잰 휠 gap", "체결이 잰 tilt", "장착 쪽 위상 오차", "체결 비전 위상", "안착 오차", "책임"],
            [["FL", "[mm]", "[°]", "—", "[°]", "0.09 mm", pill("정상", OK, False)], ["FR", "[mm]", "[°]", "—", "[°]", "[mm]", pill("정상", OK, False)],
             ["RL", "[mm]", "[°]", "—", "[°]", "[mm]", pill("정상", OK, False)], ["RR", "[mm]", "[°]", "—", "[°]", "[mm]", pill("판정 기준 필요", NONE, False)]], right=(1, 2, 3, 4, 5))
             + p("체결 쪽 값(wheel_gap_mm·wheel_tilt_deg·seat_error_mm)은 feedback에 있다. 장착 쪽 값(—)은 장착 feedback에 없어 추가 필요."), "일부", border=WAIT)
        + row(card("체결 · 바퀴별 안착 오차", f'<div style="display: flex; gap: 16px">{bars}</div>' + p("점선 = 허용치 [mm]. 단계 끝 값을 DB step_results.metrics에 저장해야 실행 간 비교가 된다."), "일부", grow="1 1 460px"),
              card("장착 · 허브 대비", kv([("gap", "—"), ("radial", "—"), ("tilt", "—"), ("위상 오차", "—"), ("집게 힘", "— (정상 430–1760 N)")])
                   + p("장착 제어(cn7_common/mount)는 이 값을 계산하지만 통합 셀 feedback으로 내보내지 않는다."), "추가 필요", grow="1 1 360px"),
              card("도킹 · AMR 정차", kv([("B 정차 x·y·yaw", "/amr_&lt;k&gt;/feedback"), ("목표 대비 오차", "[mm] · [°]"), ("반복 정차 편차", "[mm]")])
                   + p("목표 정차점과의 차이는 계산해서 써야 한다. 레인 이탈은 lane_trace 리포트."), "일부", grow="1 1 360px")))
    page("Precision", "정밀도 분석", "dev", body, 820, ["전체", "장착", "체결", "도킹"], 0)


def amr():
    body = (
        kpis(kpi("가동 AMR", "3 대", "/amr_1 ~ /amr_3", "있음"), kpi("보호 정지", "[n] 회", "오늘", "있음", PURPLE),
             kpi("평균 입고→도킹", "[s]", "", "있음"), kpi("출차 허가 대기", "[s]", "체결 완료 → release", "있음"))
        + card("AMR별 구간 시간", table(["AMR", "주문", "입고 → B", "도킹 유지", "출차 → 출고", "출고 → 충전", "지금"],
                                       [["amr_1", "#013", "[s]", "[s]", "—", "—", pill("B 도킹", WAIT, False)],
                                        ["amr_2", "#012", "[s]", "[s]", "[s]", "—", pill("출고 통로", OK, False)],
                                        ["amr_3", "—", "—", "—", "—", "—", pill("충전", NONE, False)]], right=(2, 3, 4, 5))
               + p("collector는 /amr_&lt;k&gt;/로 바뀌었고(fce1ffc) 기존 모니터는 아직 /amr/…를 본다."), "있음")
        + row(card("안전", table(["시각", "AMR", "구역", "지속", "원인"],
                                [["10:02:11", "amr_1", "출고 통로", "4 s", "보호 구역 침범"], ["09:12:40", "amr_2", "B 진입", "1 s", "저속 정렬 중 감지"]])
                   + p("/amr_&lt;k&gt;/safety, safety_field. 맵 고정 구조물은 판정에서 제외(3a87f18)."), "있음", grow="1 1 520px"),
              card("주행 · 협업", kv([("레인 이탈(정답 vs AMCL)", "lane_trace 리포트"), ("통로 공유 대기", "[s]"), ("주문 대기열", "/cell/order_state")])
                   + p("협업 = 같은 통로·충전 칸을 쓰는 AMR 간 대기."), "일부", grow="1 1 420px")))
    page("AmrAnalysis", "AMR 분석", "dev", body, 900, ["전체", "주행", "안전", "협업"], 0)


def experiment():
    sel = lambda label, v: (f'<label style="flex: 1 1 260px; display: flex; flex-direction: column; gap: 6px; font-size: 14px; color: {MUTED}">{label}'
                            f'<select style="background: {SURF2}; color: {TEXT}; border: 1px solid {LINE}; border-radius: 6px; padding: 9px 10px; font-size: 15px"><option>{v}</option></select></label>')
    body = (
        card("비교 대상", '<div style="display: flex; flex-wrap: wrap; gap: 16px">' + sel("기준 실행", "#43 · 커밋 [hash] · 시드 [n]") + sel("개선 실행", "#44 · 커밋 [hash] · 시드 [n]") + '</div>'
             + f'<div style="display: flex; gap: 10px; align-items: center; font-size: 15px">{pill("조건 일치 확인 불가", NONE, False)}<span style="color: {MUTED}">DB runs에 커밋·시드가 없다 → 추가 수집 필요</span></div>', "일부")
        + kpis(kpi("사이클 시간", "452.8 → 340.8 s", "", "있음"), kpi("시간 감소율", "24.7 %", "", "있음", OK), kpi("이론 처리량 변화", "+32.9 %", "사이클에 반비례 가정", "있음"),
               kpi("성공률", "[%] → [%]", "같은 조건 N회", "일부"))
        + row(card("단계별 차이", table(["단계", "기준 #43", "개선 #44", "차이"],
                                       [["레일 이동", "약 195 s", "55.2 s", f'<span style="color: {OK}">−140 s</span>'], ["전륜 체결", "[s]", "28.4 s", "[s]"], ["후륜 체결", "[s]", "28.3 s", "[s]"]], right=(1, 2, 3)), "있음", grow="999 1 600px"),
              card("원격 실험", kv([("대상", "다른 Isaac PC · 도메인 101"), ("바꾸는 값", "관절 강성·감쇠 1개"), ("결과", "이 화면의 비교로")])
                   + f'<p style="margin: 0; font-size: 14px; color: {STALL}">명령을 보내는 도구다. 관제(수신 전용) 화면과 분리해 여기에만 둔다.</p>', "있음", grow="1 1 360px")))
    page("Experiment", "실험 및 비교", "dev", body, 900, ["전체", "성능 비교", "원격 실험"], 0)


def diagnostics():
    node = lambda n, pc, s, c, d: [n, pc, pill(s, c, False), d]
    body = (
        row(card("노드 · PC", table(["노드", "PC", "상태", "최근 수신"],
                                    [node("Isaac 셀 그래프", "10.10.0.2", "수신", OK, "/clock 0.1 s"),
                                     node("셀 시퀀서", "10.10.0.2", "수신", OK, "cmd 0.8 s"),
                                     node("주문 디스패처", "10.10.0.2", "수신", OK, "/cell/order_state"),
                                     node("cn7_vision", "10.10.0.4", "수신", OK, "result 0.4 s"),
                                     node("타이어 판별", "10.10.0.4", "수신", OK, "verdict 12 s"),
                                     node("collector", "10.10.0.4", "수신", OK, "DB 쓰기 2 s"),
                                     node("PostgreSQL · MinIO", "10.10.0.4", "연결", OK, "—")]), "있음", grow="1 1 560px"),
              card("계약 점검 · 구독 vs 발행", table(["토픽", "구독", "발행자", "판정"],
                                                [["/amr/feedback", "기존 모니터", "0", pill("이름 바뀜", FAULT, False)],
                                                 ["/amr_1/feedback", "—", "1", pill("미구독", STALL, False)],
                                                 ["/cell/order_state", "—", "1", pill("미구독", STALL, False)],
                                                 ["/fasten_robot/left/feedback", "collector", "1", pill("정상", OK, False)]])
                   + p("contract.py · amr_topics.py가 정한 목록과 실제 그래프를 비교해 회귀를 바로 보인다."), "있음", grow="1 1 560px"))
        + row(card("자원", kv([("이 PC CPU · RAM · GPU", "21 % · 32 % · 26 %"), ("Isaac PC 자원", "—"), ("실시간 배율", "[×]")])
                   + p("원격 PC 자원은 각 PC에 발행 노드가 있어야 한다."), "추가 필요", grow="1 1 360px"),
              card("원본 기록 · 토픽 원문", table(["sim 시각", "토픽", "원문"],
                                             [["01:42:15.9", "/fasten_robot/right/state", "RR:tighten:done"], ["01:39:04.1", "/rail/left/cmd", "R:move"],
                                              ["01:21:40.0", "/amr_1/safety", "protective_stop"]])
                   + p("해석하지 않은 원문. 사람이 읽는 사건은 관리자 › 장애 관리 › 발생 이력."), "있음", grow="999 1 600px")))
    page("Diagnostics", "시스템 진단", "dev", body, 830, ["전체", "ROS 2", "자원", "DB", "원본 기록"], 0)


def tokens():
    st = [("정상", OK, "기대대로 진행"), ("대기", WAIT, "기준 시간 안의 기다림"), ("정체", STALL, "기준(p95) 초과 · 경고"),
          ("고장", FAULT, "fail, 중단"), ("안전 정지", PURPLE, "AMR 보호 정지"), ("미수신", NONE, "신호 없음 · 정상으로 추정 안 함")]
    body = (
        card("상태 색", '<div style="display: flex; flex-wrap: wrap; gap: 12px">' + "".join(
            f'<div style="flex: 1 1 180px; background: {SURF2}; border-radius: 8px; padding: 12px 14px; display: flex; flex-direction: column; gap: 8px">{pill(n, c)}<span class="num" style="font-size: 14px; color: {MUTED}">{c}</span><span style="font-size: 15px; color: {SUB}">{d}</span></div>'
            for n, c, d in st) + '</div>' + p("색은 상태를 말할 때만 쓴다. 알람 심각도: 경고 = 정체색, 작업 중단 = 고장색, 안전 정지 = 보라."))
        + row(card("데이터 상태 배지", '<div style="display: flex; flex-wrap: wrap; gap: 10px">' + "".join(badge(k) for k in BADGE) + '</div>'
                   + p("README 7.4절 기준. 데이터가 있는 칸은 배지를 달지 않는다. 상태 색과 헷갈리지 않게 회색만 쓴다. 값 표기: [단위] = 예시 자리, — = 지금 수집 안 됨.")),
              card("표기", kv([("sim 시각", "01:42:16.2"), ("경과", "3:12"), ("소요", "28.4 s"), ("벽시계", "12-02 20:47 KST"), ("거리", "0.09 mm · x 2.27 m"), ("최소 글자", "14 px"), ("화면", "1440×900 한 화면 · 스크롤은 넘칠 때만")])),
              card("메뉴", kv([("관리자", "종합 관제 · 생산 실적 · 품질 관리 · 장애 관리"), ("개발자", "공정 분석 · 로봇 제어 · 비전 · 정밀도 · AMR · 실험 · 진단"), ("탭", "대메뉴 안 둥근 탭")]))))
    page("Tokens", "양식 규칙", "dev", body, 900)


for f in (main, production, quality, alarms, developer, robot, vision, precision, amr, experiment, diagnostics, tokens):
    f()

boards, order = {}, []
H = {"Main": 1240, "Production": 1100, "Quality": 1100, "Alarms": 1010, "Developer": 1300, "Robot": 880, "Vision": 940,
     "Precision": 820, "AmrAnalysis": 900, "Experiment": 900, "Diagnostics": 830, "Tokens": 900}
place = {"Main": ("admin", 0, 0), "Production": ("admin", 1520, 0), "Quality": ("admin", 0, 1060), "Alarms": ("admin", 1520, 1060),
         "Developer": ("dev", 0, 0), "Robot": ("dev", 1520, 0), "Vision": ("dev", 3040, 0),
         "Precision": ("dev", 0, 1060), "AmrAnalysis": ("dev", 1520, 1060), "Experiment": ("dev", 3040, 1060),
         "Diagnostics": ("dev", 0, 2120), "Tokens": ("style", 0, 0)}
names = dict(ADMIN + DEV + [("Tokens", "양식")])
for k, (pg, x, y) in place.items():
    boards[f"{k}.dc.html"] = {"x": x, "y": y, "w": 1440, "h": VIEW_H, "title": ("관리자 · " if pg == "admin" else "개발자 · " if pg == "dev" else "") + names[k],
                              "page": pg, "expand": "fill"}
    order.append(f"{k}.dc.html")
canvas = {"v": 3, "createdOnFiles": {"v": 1, "at": "2026-12-02T12:40:00Z"}, "title": "CN7 관제 와이어프레임",
          "launch": {"view": "canvas", "page": "admin"},
          "pages": [{"id": "admin", "name": "관리자"}, {"id": "dev", "name": "개발자"}, {"id": "style", "name": "양식"}],
          "boards": boards, "order": order,
          "notes": {"t1": {"x": 0, "y": -300, "text": "관리자 · 종합 관제 · 생산 실적 · 품질 관리 · 장애 관리", "kind": "title1", "maxW": 2960, "page": "admin"},
                    "t2": {"x": 0, "y": -300, "text": "개발자 · 7개 메뉴", "kind": "title1", "maxW": 4480, "page": "dev"},
                    "t3": {"x": 0, "y": -300, "text": "양식", "kind": "title1", "maxW": 1440, "page": "style"}},
          "designSystems": []}
(OUT / "canvas.json").write_text(json.dumps(canvas, ensure_ascii=False), encoding="utf-8")
print("ok", len(order))
