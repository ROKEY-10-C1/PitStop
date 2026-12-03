"""Generate CN7 control-tower wireframe artboards (plan-based menu: admin 4, developer 7)."""
import json
import sys
from pathlib import Path

OUT = Path(sys.argv[1])

BG, SURF, SURF2, LINE = "#0E1116", "#161B22", "#1D242D", "#2A323C"
TEXT, MUTED, SUB, DIM = "#E6EAF0", "#9AA4B2", "#C3CAD4", "#6E7B8B"
OK, WAIT, STALL, FAULT, NONE, PURPLE = "#8FBFA8", "#6CA8F0", "#F0A04B", "#F06A6A", "#8A94A3", "#B49AE8"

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
body{margin:0;background:#0E1116}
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
    return (f'<span style="font-size: 11px; font-weight: 600; border: 1px {style} {c}; color: {c}; '
            f'border-radius: 4px; padding: 2px 8px; white-space: nowrap">데이터 {kind}</span>')


def pill(text, color, filled=True):
    if filled:
        return (f'<span style="font-size: 12px; font-weight: 700; color: {BG}; background: {color}; '
                f'border-radius: 4px; padding: 3px 8px; white-space: nowrap">{text}</span>')
    return (f'<span style="display: inline-flex; align-items: center; gap: 6px; color: {color}; white-space: nowrap">'
            f'<span style="width: 8px; height: 8px; border-radius: 50%; background: {color}"></span>{text}</span>')


def card(title, body, data=None, note=None, grow="1 1 360px", border=LINE, gap=12):
    b = badge(data) if data else ""
    n = f'<span style="font-size: 12px; color: {MUTED}">{note}</span>' if note else ""
    return (f'<section style="flex: {grow}; min-width: 0; background: {SURF}; border: 1px solid {border}; '
            f'border-radius: 10px; padding: 16px 20px; display: flex; flex-direction: column; gap: {gap}px">'
            f'<div style="display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 8px">'
            f'<h2 style="margin: 0; font-size: 15px; font-weight: 600">{title}</h2>'
            f'<div style="display: flex; gap: 10px; align-items: center">{n}{b}</div></div>{body}</section>')


def row(*cards, gap=16):
    return (f'<div style="display: flex; flex-wrap: wrap; gap: {gap}px; align-items: stretch">'
            + "".join(cards) + '</div>')


def kpi(label, value, note, data=None, color=TEXT):
    b = badge(data) if data else ""
    return (f'<div style="flex: 1 1 200px; min-width: 0; background: {SURF}; border: 1px solid {LINE}; border-radius: 10px; '
            f'padding: 14px 16px; display: flex; flex-direction: column; gap: 6px">'
            f'<div style="display: flex; justify-content: space-between; gap: 8px"><span style="font-size: 12px; color: {MUTED}">{label}</span>{b}</div>'
            f'<span class="num" style="font-size: 26px; font-weight: 500; color: {color}">{value}</span>'
            f'<span style="font-size: 12px; color: {MUTED}">{note}</span></div>')


def kpis(*items):
    return '<div style="display: flex; flex-wrap: wrap; gap: 12px">' + "".join(items) + '</div>'


def table(head, rows, right=()):
    th = "".join(f'<th style="padding: 8px 10px; font-weight: 500; border-bottom: 1px solid {LINE}; '
                 f'text-align: {"right" if i in right else "left"}">{h}</th>' for i, h in enumerate(head))
    body = ""
    for r in rows:
        tds = "".join(f'<td class="{"num" if i in right else ""}" style="padding: 8px 10px; border-bottom: 1px solid {SURF2}; '
                      f'text-align: {"right" if i in right else "left"}">{c}</td>' for i, c in enumerate(r))
        body += f"<tr>{tds}</tr>"
    return (f'<div style="overflow-x: auto"><table style="width: 100%; border-collapse: collapse; font-size: 13px">'
            f'<thead><tr style="color: {MUTED}">{th}</tr></thead><tbody>{body}</tbody></table></div>')


def kv(pairs):
    return "".join(f'<div style="display: flex; justify-content: space-between; gap: 12px; font-size: 13px; padding: 5px 0; '
                   f'border-bottom: 1px solid {SURF2}"><span style="color: {MUTED}">{k}</span><span class="num">{v}</span></div>'
                   for k, v in pairs)


def p(text):
    return (f'<p style="margin: 0; font-size: 12px; color: #B8A97A; border-left: 2px solid #5E5536; padding-left: 8px">'
            f'<span style="font-weight: 600">설계 메모</span> · {text}</p>')


def nav(mode, active, tabs=None, tab_active=0):
    items = ADMIN if mode == "admin" else DEV
    first_admin, first_dev = ADMIN[0][0], DEV[0][0]
    sw = (f'<nav aria-label="모드" style="display: flex; gap: 4px; background: {SURF}; border: 1px solid {LINE}; border-radius: 8px; padding: 4px">'
          + "".join(f'<a href="{f}.dc.html" style="padding: 7px 14px; border-radius: 6px; font-size: 13px; text-decoration: none; '
                    f'{"background: " + LINE + "; color: " + TEXT + "; font-weight: 600" if m == mode else "color: " + MUTED}">{n}</a>'
                    for m, f, n in (("admin", first_admin, "관리자"), ("dev", first_dev, "개발자")))
          + '</nav>')
    menu = "".join(f'<a href="{f}.dc.html" style="padding: 10px 14px; font-size: 14px; text-decoration: none; white-space: nowrap; '
                   f'border-bottom: 2px solid {WAIT if f == active else "transparent"}; '
                   f'color: {TEXT if f == active else MUTED}; {"font-weight: 600" if f == active else ""}">{n}</a>' for f, n in items)
    out = (f'<header style="display: flex; flex-wrap: wrap; align-items: center; gap: 16px; justify-content: space-between">'
           f'<div style="display: flex; align-items: baseline; gap: 12px"><h1 style="margin: 0; font-size: 20px; font-weight: 700">CN7 중앙관제</h1>'
           f'<span style="font-size: 12px; color: {MUTED}">도메인 <span class="num">102</span> · sim <span class="num">01:42:18</span></span>'
           f'<span style="font-size: 11px; font-weight: 600; border: 1px solid {NONE}; color: {MUTED}; border-radius: 4px; padding: 2px 8px">예시 값</span></div>'
           f'{sw}</header>'
           f'<nav aria-label="메뉴" style="display: flex; flex-wrap: wrap; border-bottom: 1px solid {LINE}">{menu}</nav>')
    if tabs:
        out += ('<div style="display: flex; flex-wrap: wrap; gap: 6px">'
                + "".join(f'<span style="padding: 6px 14px; border-radius: 999px; font-size: 13px; '
                          f'{"background: " + LINE + "; color: " + TEXT if i == tab_active else "border: 1px solid " + LINE + "; color: " + MUTED}">{t}</span>'
                          for i, t in enumerate(tabs)) + '</div>')
    return out


def page(file, title, mode, body, height, tabs=None, tab_active=0):
    html = (HEAD % title
            + f'<div class="pg" style="font-family: \'IBM Plex Sans KR\', sans-serif; color: {TEXT}; background: {BG}; min-height: {height}px; '
              f'box-sizing: border-box; padding: 20px 24px 24px; display: flex; flex-direction: column; gap: 16px">'
            + nav(mode, file, tabs, tab_active) + body + '</div>\n' + TAIL % height)
    (OUT / f"{file}.dc.html").write_text(html, encoding="utf-8")


def bar(left, width, color, label="", hatch=False):
    bg = (f"repeating-linear-gradient(45deg, {color}, {color} 4px, transparent 4px, transparent 8px)" if hatch else color)
    return (f'<div title="{label}" style="position: absolute; top: 3px; bottom: 3px; left: {left}%; width: {width}%; '
            f'background: {bg}; border-radius: 3px; font-size: 11px; color: {TEXT if color == "#5B6675" else BG}; overflow: hidden; white-space: nowrap; '
            f'padding-left: 4px; box-sizing: border-box; line-height: 18px">{label if not hatch else ""}</div>')


def lane(name, bars):
    return (f'<div style="display: flex; align-items: center; gap: 12px"><span style="flex: 0 0 110px; font-size: 13px; color: {SUB}">{name}</span>'
            f'<div style="flex: 1 1 auto; position: relative; height: 24px; background: #12171E; border-radius: 4px">{"".join(bars)}</div></div>')


# ---------------------------------------------------------------- 관리자
def cell_map():
    def x(m):  # World X -4..12 m → %
        return round((m + 4) / 16 * 100, 1)
    def box(left, top, w, h, color, label="", dashed=False, text=SUB):
        border = f"2px dashed {color}" if dashed else "0"
        bg = "transparent" if dashed else color
        return (f'<div style="position: absolute; left: {left}%; top: {top}px; width: {w}px; height: {h}px; margin-left: -{w//2}px; '
                f'border-radius: 5px; background: {bg}; border: {border}; box-sizing: border-box"></div>'
                + (f'<div style="position: absolute; left: {left}%; top: {top + h + 4}px; margin-left: -30px; width: 60px; '
                   f'text-align: center; font-size: 11px; color: {text}">{label}</div>' if label else ""))
    g = "#6E7B8B"
    inner = (
        f'<div style="position: absolute; left: 0; right: 0; top: 54px; height: 6px; background: {LINE}"></div>'
        f'<div style="position: absolute; left: 8px; top: 30px; font-size: 11px; color: {MUTED}">좌측 레일</div>'
        f'<div style="position: absolute; left: 0; right: 0; top: 244px; height: 6px; background: {LINE}"></div>'
        f'<div style="position: absolute; left: 8px; top: 262px; font-size: 11px; color: {MUTED}">우측 레일</div>'
        f'<div style="position: absolute; left: {x(-0.4)}%; width: {x(4.3) - x(-0.4)}%; top: 110px; height: 84px; border: 1px solid #5B6675; border-radius: 14px; background: {SURF2}"></div>'
        f'<div style="position: absolute; left: {x(0.6)}%; top: 128px; font-size: 12px; color: {SUB}">차량 #013 · AMR 1 · B 도킹</div>'
        + box(x(0.6), 102, 18, 12, OK) + box(x(0.6), 190, 18, 12, OK)
        + box(x(3.3), 102, 18, 12, OK) + box(x(3.3), 190, 18, 12, OK)
        + box(x(-0.33), 44, 26, 26, g, "장착 P0") + box(x(2.27), 44, 26, 26, STALL, "체결 → R", text=STALL)
        + box(x(2.27), 44, 30, 30, STALL, "", dashed=True)
        + box(x(-0.33), 234, 26, 26, g, "") + box(x(2.27), 234, 26, 26, g, "")
        + f'<div style="position: absolute; left: {x(-0.33)}%; top: 214px; margin-left: -20px; font-size: 11px; color: {MUTED}">장착 P0</div>'
        + f'<div style="position: absolute; left: {x(2.27)}%; top: 214px; margin-left: -20px; font-size: 11px; color: {MUTED}">체결 R</div>'
        + f'<div style="position: absolute; left: {x(9.65)}%; top: 96px; bottom: 96px; width: 3px; background: #3A4350"></div>'
        + f'<div style="position: absolute; left: {x(9.65) + 1}%; top: 136px; font-size: 11px; color: {MUTED}">1F 브리지 · 배출구</div>'
        + f'<div class="num" style="position: absolute; left: 0; right: 0; bottom: 0; height: 18px; display: flex; justify-content: space-between; padding: 0 6px; font-size: 10px; color: {DIM}"><span>-4</span><span>0</span><span>4</span><span>8</span><span>12 m</span></div>')
    side = lambda items: ('<div style="flex: 0 0 104px; display: flex; flex-direction: column; gap: 6px; font-size: 12px; color: ' + MUTED + '">'
                          + "".join(f'<div style="border: 1px solid {LINE}; border-radius: 6px; padding: 8px">{a}<br><span style="color: {TEXT}">{b}</span></div>' for a, b in items) + '</div>')
    return (f'<div style="display: flex; gap: 10px; align-items: stretch">'
            + side([("입고", "2 · 3 대기"), ("충전", "AMR 3")])
            + f'<div style="flex: 1 1 auto; position: relative; height: 300px; background: #12171E; border: 1px solid {LINE}; border-radius: 8px; overflow: hidden">{inner}</div>'
            + side([("출고", "1 완료"), ("주행", "AMR 2 · 출고 통로")]) + '</div>')


def device(name, state, color, task, elapsed):
    return (f'<div style="min-width: 0; background: {SURF2}; border-radius: 8px; padding: 12px 14px; display: flex; flex-direction: column; gap: 6px">'
            f'<div style="display: flex; justify-content: space-between; align-items: center"><span style="font-size: 13px; color: {SUB}">{name}</span>{pill(state, color, False)}</div>'
            f'<span style="font-size: 15px; font-weight: 600">{task}</span>'
            f'<span class="num" style="font-size: 12px; color: {MUTED}">{elapsed}</span></div>')


def chips(label, items):
    out = f'<div style="display: flex; align-items: center; gap: 8px"><span style="flex: 0 0 56px; font-size: 13px; color: {SUB}">{label}</span>'
    for text, state in items:
        c = {"done": ("#1F3A30", OK), "now": ("#1D3350", WAIT), "stall": ("#3A2A16", STALL), "todo": (SURF2, DIM)}[state]
        out += (f'<span style="flex: 1 1 0; min-width: 0; text-align: center; font-size: 12px; padding: 8px 4px; border-radius: 6px; '
                f'background: {c[0]}; color: {c[1]}; white-space: nowrap; overflow: hidden">{text}</span>')
    return out + '</div>'


def main():
    body = (
        kpis(kpi("전체 공정 상태", "정체", "후륜 체결 준비 중", "있음", STALL), kpi("오늘 생산량", "[n] 대", "출고 완료 기준", "있음"),
             kpi("공정 성공률", "[%]", "오늘 종료한 사이클", "있음"), kpi("평균 사이클", "[s]", "성공 실행", "있음"),
             kpi("활성 장애", "1 건", "경고 1", "있음", STALL))
        + f'<section style="display: flex; flex-wrap: wrap; align-items: center; gap: 16px; background: #2A1E10; border: 1px solid {STALL}; border-radius: 10px; padding: 14px 20px">'
          f'{pill("정체", STALL)}<div style="flex: 1 1 480px; min-width: 0"><div style="font-size: 17px; font-weight: 600">좌측 체결 캐리지의 R 이동 응답이 늦습니다</div>'
          f'<div style="font-size: 13px; color: #C9B79E; margin-top: 4px">기다리는 쪽: 좌측 체결 · 경과 <span class="num" style="color: {STALL}">3:12</span> / 기준 <span class="num">0:32</span></div></div>'
          f'<a href="Alarms.dc.html" style="font-size: 13px; padding: 9px 14px; border: 1px solid {STALL}; border-radius: 6px; color: {STALL}; text-decoration: none">장애 관리에서 보기</a></section>'
        + row(card("셀 배치 · World X", cell_map() + p("캐리지는 feedback의 실제 x, 점선은 목표. AMR은 /amr_&lt;k&gt;/feedback(1~3대). 정상은 회색, 확인 필요만 색."), "있음", grow="999 1 760px"),
              card("장치", '<div style="display: flex; flex-direction: column; gap: 8px">'
                   + device("좌측 장착", "대기", WAIT, "후륜 가조립 완료 · PARK", "0:41")
                   + device("우측 장착", "대기", WAIT, "후륜 가조립 완료 · PARK", "0:39")
                   + device("좌측 체결", "대기", WAIT, "체결 캐리지 R 기다림", "3:12")
                   + device("우측 체결", "작업", OK, "RR 체결", "0:18 / 0:28") + '</div>', "있음", grow="1 1 320px"))
        + card("공정 진행 · 차량 #013", '<div style="display: flex; flex-direction: column; gap: 8px">'
               + chips("AMR", [("입고", "done"), ("B 도킹 유지", "now"), ("출차", "todo"), ("출고", "todo"), ("충전", "todo")])
               + chips("장착", [("전륜 파지 ‖ 도킹", "done"), ("전륜 장착", "done"), ("후륜 파지", "done"), ("P0 이동", "done"), ("후륜 장착", "done"), ("복귀", "todo")])
               + chips("체결", [("전륜 체결", "done"), ("재장전", "done"), ("R 이동", "stall"), ("후륜 체결", "todo"), ("완료 확인", "todo"), ("복귀", "todo")])
               + '</div>' + p("전륜 파지는 차가 들어와 도킹하는 동안 함께 진행된다(공정 시나리오). 현재 차량·주문은 /cell/order_state."), "있음")
        + f'<footer style="margin-top: auto; border-top: 1px solid {LINE}; padding-top: 10px; display: flex; flex-wrap: wrap; gap: 18px; font-size: 12px; color: {MUTED}">'
          + "".join(pill(t, c, False) for t, c in (("ROS 2 수신", OK), ("DB 연결", OK), ("Collector", OK), ("인식 PC 응답 0.4 s", OK), ("AMR 안전 정상", OK)))
          + '<span style="margin-left: auto">최근 수신 01:42:16</span></footer>')
    page("Main", "종합 관제", "admin", body, 1240)


def production():
    runs = [("#44", 340.8, "성공"), ("#43", 452.8, "성공"), ("#42", 436.7, "성공"), ("#41", 423.9, "중단"), ("#40", 17.9, "중단")]
    bars = "".join(
        f'<div style="display: flex; align-items: center; gap: 12px"><span class="num" style="flex: 0 0 44px; font-size: 13px">{r}</span>'
        f'<div style="flex: 1 1 auto; height: 20px; background: #12171E; border-radius: 4px; position: relative">'
        f'<div style="position: absolute; left: 0; top: 3px; bottom: 3px; width: {v / 500 * 100:.1f}%; background: {OK if s == "성공" else FAULT}; border-radius: 3px"></div></div>'
        f'<span class="num" style="flex: 0 0 120px; text-align: right; font-size: 13px; color: {SUB}">{v} s · {s}</span></div>' for r, v, s in runs)
    body = (
        kpis(kpi("오늘 완료", "[n] 대", "출고 받침대 기준", "있음"), kpi("중단", "[n] 회", "aborted 실행", "있음", FAULT),
             kpi("성공률", "[%]", "종료한 사이클 기준", "있음"), kpi("평균 사이클", "[s]", "성공 실행 · sim s", "있음"),
             kpi("최근 사이클", "340.8 s", "실행 #44", "있음"))
        + row(card("최근 실행 사이클 시간", bars + p("실제 DB 값(12-02). 레일 이동 시간 차이로 #42·#43이 #44보다 110 s 길다 → 개발자 › 공정 분석."), "있음", grow="999 1 640px"),
              card("오늘 시간대별 생산", '<div style="display: flex; align-items: flex-end; gap: 8px; height: 140px">'
                   + "".join(f'<div style="flex: 1 1 0; display: flex; flex-direction: column; align-items: center; gap: 4px"><div style="width: 100%; height: {h}px; background: {WAIT}; border-radius: 3px"></div><span class="num" style="font-size: 10px; color: {DIM}">{t}</span></div>'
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
    field = lambda k, v: (f'<div style="display: flex; gap: 12px; font-size: 13px; padding: 6px 0; border-bottom: 1px solid {SURF2}">'
                          f'<span style="flex: 0 0 96px; color: {MUTED}">{k}</span><span style="flex: 1 1 auto">{v}</span></div>')
    active = (f'<div style="display: flex; flex-wrap: wrap; gap: 20px">'
              f'<div style="flex: 1 1 420px; min-width: 0">'
              + field("심각도", pill("작업 중단", FAULT)) + field("발생 시각", '<span class="num">10:24:32</span> · sim <span class="num">01:31:07</span>')
              + field("발생 장치", "우측 체결 로봇") + field("발생 작업", "우후륜(RR) 체결") + field("발생 원인", f'손목 카메라가 스터드 5개를 찾지 못함 <span style="font-size: 12px; color: {DIM}">fail:vision</span>')
              + field("공정 영향", "후륜 체결 중단 · 차량 #013 출차 대기") + field("경과 시간", f'<span class="num" style="color: {FAULT}">12.5 s</span>')
              + '</div><div style="flex: 1 1 360px; min-width: 0; display: flex; flex-direction: column; gap: 10px">'
              + f'<div style="background: {SURF2}; border-radius: 8px; padding: 12px 14px"><div style="font-size: 12px; color: {MUTED}">대응 안내</div>'
                f'<div style="font-size: 14px; margin-top: 6px">1. 비전 분석에서 이 시도의 영상과 검출 결과를 확인<br>2. 인식 PC(cn7_vision) 응답 확인<br>3. 재시도 또는 작업 중단 결정</div></div>'
              + field("처리 상태", f'{pill("발생", FAULT, False)} → 확인 → 해제')
              + field("관련 기록", '<a href="#">차량 #013</a> · <a href="#">실행 #45</a> · <a href="#">MCAP fasten_right/RR/tighten</a>')
              + '</div></div>')
    mapping = table(["원본", "심각도", "보이는 원인", "대응"],
                    [["fail:vision", pill("작업 중단", FAULT, False), "카메라가 스터드·타이어를 찾지 못함", "비전 영상 확인"],
                     ["fail:not_at_pick", pill("경고", STALL, False), "집을 위치에 타이어 없음", "공급 벨트·불량 교체 확인"],
                     ["fail:not_mounted", pill("작업 중단", FAULT, False), "가조립 안 된 바퀴에 체결 요청", "장착 결과 확인"],
                     ["시퀀서 timeout", pill("작업 중단", FAULT, False), "명령 응답 120 s 초과", "해당 장치 상태 확인"],
                     ["/amr_&lt;k&gt;/safety", pill("안전 정지", PURPLE, False), "AMR 보호 구역 침범", "통로 장애물 확인"],
                     ["/cell/hold_state", pill("경고", STALL, False), "외부 일시정지", "사유 확인 후 해제"]])
    body = (
        kpis(kpi("활성", "1 건", "작업 중단 1", "있음", FAULT), kpi("확인 대기", "0 건", "", "있음"),
             kpi("오늘 발생", "[n] 건", "해제 [n]", "있음"), kpi("평균 해제 시간", "[s]", "발생 → 해제", "일부"))
        + card("활성 알람", active, "있음", border=FAULT)
        + row(card("발생 이력", table(["시각", "심각도", "장치·작업", "원인", "상태"],
                                     [["10:24:32", pill("작업 중단", FAULT, False), "우측 체결 · RR", "스터드 미검출", "발생"],
                                      ["10:02:11", pill("안전 정지", PURPLE, False), "AMR 1 · 출고 통로", "보호 구역 침범", "해제 4 s"],
                                      ["09:41:50", pill("경고", STALL, False), "좌측 장착 · FL", "타이어 없음(교체 대기)", "해제 9 s"]]), "있음", grow="1 1 560px"),
              card("오류 → 문장 변환 표", mapping + p("전체 표: control_tower/README.md 7.2절. timeout·중단 사유는 시퀀서 로그에만 있어 수집 필요."), "일부", grow="1 1 560px")))
    page("Alarms", "장애 관리", "admin", body, 1010, ["전체", "활성 알람", "발생 이력", "대응"], 0)


# ---------------------------------------------------------------- 개발자
def developer():
    S = 200.
    b = lambda a, z, c, t="", h=False: bar(round(a / S * 100, 2), round((z - a) / S * 100, 2), c, t, h)
    lanes = (lane("AMR 1", [b(0, 22, NONE, "입고"), b(22, 190, "#5B6675", "도킹 유지"), b(190, 200, NONE, "출차")])
             + lane("장착 L", [b(0, 59, WAIT, "전륜 파지"), b(59, 75, WAIT, "장착"), b(130, 146, WAIT, "후륜 파지"), b(146, 165, WAIT, "장착")])
             + lane("장착 R", [b(0, 58, WAIT, "전륜 파지"), b(58, 74, WAIT, "장착"), b(130, 145, WAIT, "후륜 파지"), b(145, 163, WAIT, "장착")])
             + lane("체결 L", [b(78, 106, PURPLE, "전륜 체결"), b(106, 118, "#5B6675", "재장전"), b(118, 160, STALL, "", True), b(165, 194, PURPLE, "후륜 체결")])
             + lane("체결 R", [b(78, 107, PURPLE, "전륜 체결"), b(107, 118, "#5B6675", "재장전"), b(118, 160, STALL, "", True), b(163, 185, PURPLE, "후륜 체결")])
             + lane("장착 캐리지 L", [b(76, 110, NONE, "P+→P0")]) + lane("장착 캐리지 R", [b(76, 104, NONE, "P+→P0")])
             + lane("체결 캐리지 L", [b(112, 118, NONE, "F→R")]) + lane("체결 캐리지 R", [b(112, 117, NONE, "F→R")])
             + f'<div class="num" style="display: flex; justify-content: space-between; margin-left: 122px; font-size: 11px; color: {DIM}"><span>0 s</span><span>50</span><span>100</span><span>150</span><span>200</span></div>')
    body = (
        kpis(kpi("실행 #44 로봇 공정", "197.5 s", "첫 로봇 시작 → 마지막 종료", "있음"), kpi("실행 전체", "340.8 s", "AMR 충전 복귀까지", "있음"),
             kpi("임계 경로", "[단계 체인]", "시퀀서 상태 필요", "일부"), kpi("선행 대기 합", "—", "빗금 구간", "추가 필요", NONE))
        + card("통합 공정 타임라인 · 실행 #44", lanes + p("빗금 = 선행 작업 대기(지금은 cmd 간격으로 추정, 시퀀서 상태 토픽이 생기면 측정). 체결 캐리지는 collector의 fasten_rail_* — 기존 분석이 '바퀴 미확인 체결'로 잘못 묶던 구간."), "있음")
        + row(card("단계별 시간 · 기준 비교", table(["단계(공정 순서)", "#44", "최근 성공 중앙값", "판정"],
                                              [["전륜 타이어 대기(wait_tire)", "[s]", "[s]", f'<span style="color: {MUTED}">정상 대기 · 도킹과 병렬</span>'],
                                               ["전륜 파지(prepare·pick·stage)", "[s]", "[s]", "—"],
                                               ["전륜 장착", "18.5", "[s]", "—"], ["전륜 체결", "28.4", "[s]", "—"],
                                               ["장착 캐리지 이동", "33.8", "[s]", "—"], ["체결 캐리지 이동", "5.3", "[s]", "—"],
                                               ["후륜 장착", "18.7", "[s]", "—"], ["후륜 체결", "28.3", "[s]", "—"]], right=(1, 2)), "있음", grow="999 1 600px"),
              card("병목 후보", kv([("가장 긴 실제 작업", "후륜 체결 대기 → R 이동"), ("병렬이 깨진 구간", "체결 L·R 재장전 후 42 s 대기"), ("다음 확인", "체결 캐리지 이동 조건(장착 PARK) 대기 여부")])
                   + p("대기 원인은 시퀀서 상태 토픽(phase·기다리는 대상)이 있어야 확정된다."), "일부", grow="1 1 360px")))
    page("Developer", "공정 분석", "dev", body, 1300, ["전체", "시간", "병렬 작업", "병목"], 0)


def robot():
    vals = [["—"] * 6 for _ in range(4)]
    heat = (f'<div style="display: grid; grid-template-columns: 90px repeat(6, minmax(0, 1fr)); gap: 6px; font-size: 13px">'
            + '<span></span>' + "".join(f'<span style="text-align: center; color: {MUTED}">J{i}</span>' for i in range(1, 7))
            + "".join(f'<span style="color: {SUB}; align-self: center">{r}</span>' + "".join(
                f'<span class="num" style="text-align: center; padding: 14px 0; border-radius: 6px; background: {SURF2}; color: {DIM}">—</span>' for _ in range(6))
                for r in ("장착 L", "장착 R", "체결 L", "체결 R")) + '</div>')
    body = (
        f'<div style="display: flex; align-items: center; gap: 10px"><span style="font-size: 13px; color: {MUTED}">로봇</span>'
        f'<div style="display: flex; background: {SURF}; border: 1px solid {LINE}; border-radius: 6px; padding: 3px">' + "".join(
            f'<span style="padding: 5px 12px; border-radius: 4px; font-size: 13px; {"background: " + LINE + "; color: " + TEXT if i == 2 else "color: " + MUTED}">{n}</span>'
            for i, n in enumerate(("장착 L", "장착 R", "체결 L", "체결 R"))) + '</div></div>'
        + row(card("관절 부하 히트맵 · 단계별 최대 |effort|", heat + p("가상 상대 부하 지표. effort가 구동 토크인지 확인 전이라 정격 부하율이 아니다. 칸을 누르면 아래 시계열로."), "조건부", grow="1 1 560px"),
              card("관절 시간 비교 · 두 실행", kv([("기준 / 비교 실행", "#43 / #44"), ("공통 이동 구간", "J2 −40° → 10°"), ("소요 시간", "[s] → [s]"), ("변화율", "[%]")])
                   + p("기존 actuator_web 계산 재사용. 원본은 MinIO MCAP(읽기 키 필요)."), "조건부", grow="1 1 400px"))
        + row(card("위치 · 속도 시계열 · 체결 L J3", f'<svg viewBox="0 0 1000 160" preserveAspectRatio="none" style="width: 100%; height: 160px; background: #12171E; border-radius: 6px" role="img" aria-label="관절 위치와 속도 시계열 예시">'
                   f'<polyline fill="none" stroke="{WAIT}" stroke-width="2" points="0,120 150,118 260,60 420,58 520,100 700,102 820,40 1000,42"></polyline>'
                   f'<polyline fill="none" stroke="{STALL}" stroke-width="2" stroke-dasharray="6 4" points="0,120 150,118 250,58 420,58 515,102 700,102 815,38 1000,40"></polyline></svg>'
                   + p("실선 = 실제(joint_states 50 Hz), 점선 = 명령 목표. 명령 목표는 지금 발행되지 않는다."), "일부", grow="999 1 640px"),
              card("관절 추종 오차 · 유지보수", kv([("최대 추종 오차", "[°]"), ("정착 시간", "[s]"), ("누적 이동량(오늘)", "[rev]"), ("게인", "Kp 14000 · ζ 1.5 (730ada2)")])
                   + p("목표 각도가 없어 추가 수집 필요. 누적 이동량은 joint_states로 계산 가능."), "추가 필요", grow="1 1 360px")))
    page("Robot", "로봇 제어", "dev", body, 880, ["전체", "관절 시간", "위치", "속도", "부하"], 0)


def vision():
    stud = (f'<div style="position: relative; height: 200px; background: #12171E; border-radius: 8px">'
            f'<div style="position: absolute; left: 50%; top: 50%; width: 150px; height: 150px; margin: -75px 0 0 -75px; border: 1px dashed {DIM}; border-radius: 50%"></div>'
            + "".join(f'<div style="position: absolute; left: calc(50% + {x}px); top: calc(50% + {y}px); width: 22px; height: 22px; margin: -11px 0 0 -11px; border: 2px solid {OK}; border-radius: 50%"></div>'
                      f'<div style="position: absolute; left: calc(50% + {x + dx}px); top: calc(50% + {y + dy}px); width: 8px; height: 8px; margin: -4px 0 0 -4px; background: {STALL}; border-radius: 50%"></div>'
                      for x, y, dx, dy in ((0, -75, 2, 1), (71, -23, 1, 2), (44, 61, -2, 1), (-44, 61, 1, -1), (-71, -23, 2, 0)))
            + f'<div class="num" style="position: absolute; left: 12px; bottom: 10px; font-size: 12px; color: {SUB}">PCD 114.3 mm · 72° 간격</div></div>')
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
        f'<span class="num" style="font-size: 12px; color: {SUB}">{w} · {v}</span></div>' for w, h, v in (("FL", 18, "0.09"), ("FR", 30, "[mm]"), ("RL", 24, "[mm]"), ("RR", 28, "[mm]")))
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
    sel = lambda label, v: (f'<label style="flex: 1 1 260px; display: flex; flex-direction: column; gap: 6px; font-size: 12px; color: {MUTED}">{label}'
                            f'<select style="background: {SURF2}; color: {TEXT}; border: 1px solid {LINE}; border-radius: 6px; padding: 9px 10px; font-size: 13px"><option>{v}</option></select></label>')
    body = (
        card("비교 대상", '<div style="display: flex; flex-wrap: wrap; gap: 16px">' + sel("기준 실행", "#43 · 커밋 [hash] · 시드 [n]") + sel("개선 실행", "#44 · 커밋 [hash] · 시드 [n]") + '</div>'
             + f'<div style="display: flex; gap: 10px; align-items: center; font-size: 13px">{pill("조건 일치 확인 불가", NONE, False)}<span style="color: {MUTED}">DB runs에 커밋·시드가 없다 → 추가 수집 필요</span></div>', "일부")
        + kpis(kpi("사이클 시간", "452.8 → 340.8 s", "", "있음"), kpi("시간 감소율", "24.7 %", "", "있음", OK), kpi("이론 처리량 변화", "+32.9 %", "사이클에 반비례 가정", "있음"),
               kpi("성공률", "[%] → [%]", "같은 조건 N회", "일부"))
        + row(card("단계별 차이", table(["단계", "기준 #43", "개선 #44", "차이"],
                                       [["레일 이동", "약 195 s", "55.2 s", f'<span style="color: {OK}">−140 s</span>'], ["전륜 체결", "[s]", "28.4 s", "[s]"], ["후륜 체결", "[s]", "28.3 s", "[s]"]], right=(1, 2, 3)), "있음", grow="999 1 600px"),
              card("원격 실험", kv([("대상", "다른 Isaac PC · 도메인 101"), ("바꾸는 값", "관절 강성·감쇠 1개"), ("결과", "이 화면의 비교로")])
                   + f'<p style="margin: 0; font-size: 12px; color: {STALL}">명령을 보내는 도구다. 관제(수신 전용) 화면과 분리해 여기에만 둔다.</p>', "있음", grow="1 1 360px")))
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
            f'<div style="flex: 1 1 180px; background: {SURF2}; border-radius: 8px; padding: 12px 14px; display: flex; flex-direction: column; gap: 8px">{pill(n, c)}<span class="num" style="font-size: 12px; color: {MUTED}">{c}</span><span style="font-size: 13px; color: {SUB}">{d}</span></div>'
            for n, c, d in st) + '</div>' + p("색은 상태를 말할 때만 쓴다. 알람 심각도: 경고 = 정체색, 작업 중단 = 고장색, 안전 정지 = 보라."))
        + row(card("데이터 상태 배지", '<div style="display: flex; flex-wrap: wrap; gap: 10px">' + "".join(badge(k) for k in BADGE) + '</div>'
                   + p("README 7.4절 기준. 데이터가 있는 칸은 배지를 달지 않는다. 상태 색과 헷갈리지 않게 회색만 쓴다. 값 표기: [단위] = 예시 자리, — = 지금 수집 안 됨.")),
              card("표기", kv([("sim 시각", "01:42:16.2"), ("경과", "3:12"), ("소요", "28.4 s"), ("벽시계", "12-02 20:47 KST"), ("거리", "0.09 mm · x 2.27 m")])),
              card("메뉴", kv([("관리자", "종합 관제 · 생산 실적 · 품질 관리 · 장애 관리"), ("개발자", "공정 분석 · 로봇 제어 · 비전 · 정밀도 · AMR · 실험 · 진단"), ("탭", "대메뉴 안 둥근 탭")]))))
    page("Tokens", "양식 규칙", "dev", body, 900)


for f in (main, production, quality, alarms, developer, robot, vision, precision, amr, experiment, diagnostics, tokens):
    f()

boards, order = {}, []
H = {"Main": 1240, "Production": 1100, "Quality": 1100, "Alarms": 1010, "Developer": 1300, "Robot": 880, "Vision": 940,
     "Precision": 820, "AmrAnalysis": 900, "Experiment": 900, "Diagnostics": 830, "Tokens": 900}
place = {"Main": ("admin", 0, 0), "Production": ("admin", 1520, 0), "Quality": ("admin", 0, 1560), "Alarms": ("admin", 1520, 1560),
         "Developer": ("dev", 0, 0), "Robot": ("dev", 1520, 0), "Vision": ("dev", 3040, 0),
         "Precision": ("dev", 0, 1620), "AmrAnalysis": ("dev", 1520, 1620), "Experiment": ("dev", 3040, 1620),
         "Diagnostics": ("dev", 0, 3060), "Tokens": ("style", 0, 0)}
names = dict(ADMIN + DEV + [("Tokens", "양식")])
for k, (pg, x, y) in place.items():
    boards[f"{k}.dc.html"] = {"x": x, "y": y, "w": 1440, "h": H[k], "title": ("관리자 · " if pg == "admin" else "개발자 · " if pg == "dev" else "") + names[k],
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
