"""기존 system_monitor 개발자 페이지를 중앙 DB 원본으로 바꿔 화면마다 PNG로 저장한다.

    CELL_DB_URL=postgresql://... QT_QPA_PLATFORM=offscreen \
        venvs/app/bin/python services/control_tower/tools/capture_developer_db.py [출력 폴더]
각 화면에서 원본을 DB로 바꾸고 기록을 고른 뒤 WAIT_MS 기다려 찍는다.
"""
import os
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "system_monitor"))

from PySide6.QtCore import Qt, QTimer  # noqa: E402
from PySide6.QtWebEngineWidgets import QWebEngineView  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from cn7_monitor.current_settings import save_current_config  # noqa: E402
from cn7_monitor.model import defaults  # noqa: E402
from cn7_monitor.ui import MainWindow, configure_fonts  # noqa: E402

WAIT_MS = 5000
out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "services/control_tower" / "captures" / "developer_db"
out.mkdir(parents=True, exist_ok=True)
db_url = os.environ.get("CELL_DB_URL")
if not db_url:
    sys.exit("CELL_DB_URL이 필요하다")
config = Path(tempfile.mkdtemp()) / "bindings.json"
save_current_config(config, defaults())

QApplication.setAttribute(Qt.ApplicationAttribute.AA_ShareOpenGLContexts)
app = QApplication([])
configure_fonts(app)
win = MainWindow(config, auto_connect=False, db_url=db_url)
win.resize(1480, 2400)
win.show()
win.show_developer_page()

# 화면 JS 조각: 원본 select를 database로, 기록 select를 n번째 값으로
SET = """(function(sel, value){const el=document.querySelector(sel); if(!el) return 'no '+sel;
 if(value===null){const o=[...el.options].filter(o=>o.value); if(!o.length) return 'empty '+sel; value=o[0].value;}
 else if(typeof value==='number'){const o=[...el.options].filter(o=>o.value); if(o.length<=value) return 'short '+sel; value=o[value].value;}
 el.value=value; el.dispatchEvent(new Event('change',{bubbles:true})); return 'ok '+sel+'='+value;})(%s,%s)"""
NAV = "document.querySelector('[data-view=\"%s\"]').click(); 'nav %s'"
DUMP = ("[...document.querySelectorAll('#content select')].map(s=>(s.id||s.name||s.dataset.jointRun||'?')+':'+"
        "s.options.length).join(' ')+' | '+(document.querySelector('#content .info-bar.orange,[role=alert]')"
        "?.textContent||'').slice(0,200)")


def js(code):
    return ("js", code)


def wait(ms=WAIT_MS):
    return ("wait", ms)


def shot(name):
    return ("shot", name)


def s(sel, value):
    import json
    return js(SET % (json.dumps(sel), json.dumps(value)))


CLICK = "(e=>{if(!e) return 'no %s'; e.click(); return 'click %s';})(document.querySelector(%s))"
OPEN = "document.querySelectorAll('#content details').forEach(d=>d.open=true); 'open details'"
# 체크할 때마다 화면이 다시 그려지므로 한 번에 하나씩 다시 찾아 누른다
CHECK = ("(k=>{const b=document.querySelectorAll('#content input[type=checkbox]')[k];"
         "if(!b) return 'no checkbox '+k; if(!b.checked) b.click(); return 'checked '+k;})(%d)")


def c(sel):
    import json
    return js(CLICK % (sel, sel, json.dumps(sel)))


def nav(view_id):
    return [js(NAV % (view_id, view_id)), wait(1500)]


ACTORS = ["mount_left", "mount_right", "fasten_left", "fasten_right", "rail_left", "rail_right"]
STEPS = [wait(3000)]
# 1. 공정 시간 분석
STEPS += nav("timing") + [s("#timing-source", "database"), wait(), s("#timing-run", 0), wait(), js(DUMP),
                          shot("1-1_공정시간_실행44_전체")]
for n in range(1, 7):     # timing-actor 옵션 1~6: 로봇별 흐름
    STEPS += [s("#timing-actor", n), wait(), shot(f"1-2_공정시간_로봇{n}")]
STEPS += [s("#timing-actor", 0), wait(2000)]
for seg in (0, 4, 6):     # 구간 클릭: 타이어 파지, 레일 이동, 바퀴 미확인 체결
    STEPS += [c(f'[data-timing-segment="{seg}"]'), wait(), shot(f"1-3_공정시간_구간{seg}_상세")]
STEPS += [x for k in range(5) for x in (js(CHECK % k), wait(2000))]
STEPS += [wait(), shot("1-4_공정시간_5회비교_소요"),
          s("#timing-metric", 1), wait(), shot("1-5_공정시간_5회비교_대기"),
          s("#timing-run", 3), wait(), js(DUMP), shot("1-6_공정시간_실행41_aborted")]
# 2. 관절 시간 비교
STEPS += nav("joint_time") + [s("#jt-source", "database"), wait(), js(OPEN), wait(1000),
                              shot("2-1_관절시간_출처_진단_펼침"),
                              c("[data-jt-load]"), wait(8000), js(OPEN), js(DUMP), shot("2-2_관절시간_MCAP조회"),
                              s("#mode", 1), wait(), js(OPEN), shot("2-3_관절시간_수동구간")]
# 3. 관절 부하 분석
STEPS += nav("joint_load") + [s("#jl-source", "database"), wait(),
                              c("#jl-use-available"), wait(), js(DUMP), shot("3-1_관절부하_데이터있는최신"),
                              c("[data-jl-load]"), wait(8000), js(DUMP), shot("3-2_관절부하_MCAP조회"),
                              s("#jl-source", "live"), wait(), js(DUMP), shot("3-3_관절부하_ROS2실시간")]
# 4. 원격 파라미터 실험(SSH 실행 동작은 누르지 않는다)
STEPS += nav("remote") + [js(OPEN), wait(), shot("4-1_원격실험")]


def view():
    return win.actuator_page.findChild(QWebEngineView)


def run(i=0):
    if i >= len(STEPS):
        app.quit()
        return
    kind, arg = STEPS[i]
    if kind == "wait":
        QTimer.singleShot(arg, lambda: run(i + 1))
    elif kind == "js":
        v = view()
        if v is None:
            print("웹 화면 없음")
            app.quit()
            return
        v.page().runJavaScript(arg, 0, lambda r: (print("  js:", r), run(i + 1)))
    else:
        win.grab().save(str(out / f"{arg}.png"))
        print("saved", arg)
        run(i + 1)


QTimer.singleShot(500, run)
app.exec()
