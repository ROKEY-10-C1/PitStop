"""기존 system_monitor 화면을 ROS 연결 없이 띄워 탭마다 PNG로 저장한다.

system_monitor/.venv의 Python으로 실행한다:
    system_monitor/.venv/bin/python control_tower/tools/capture_legacy_ui.py [출력 폴더]
사용자 설정(~/.config)을 건드리지 않도록 임시 bindings.json을 쓴다.
"""
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "system_monitor"))

from PySide6.QtCore import Qt, QTimer  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from cn7_monitor.current_settings import save_current_config  # noqa: E402
from cn7_monitor.model import defaults  # noqa: E402
from cn7_monitor.ui import MainWindow, configure_fonts  # noqa: E402

out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "control_tower" / "captures"
out.mkdir(parents=True, exist_ok=True)
config = Path(tempfile.mkdtemp()) / "bindings.json"
save_current_config(config, defaults())

QApplication.setAttribute(Qt.ApplicationAttribute.AA_ShareOpenGLContexts)
app = QApplication([])
configure_fonts(app)
win = MainWindow(config, auto_connect=False, db_url=None)
win.resize(1480, 900)
win.show()

shots = [(i, win.tabs.tabText(i)) for i in range(win.tabs.count())]


def grab(index=0):
    if index < len(shots):
        i, name = shots[index]
        win.tabs.setCurrentIndex(i)
        QTimer.singleShot(600, lambda: (win.grab().save(str(out / f"{i:02d}_{name.replace(' ', '_')}.png")),
                                        grab(index + 1)))
    else:
        win.show_developer_page()
        QTimer.singleShot(1500, lambda: (win.grab().save(str(out / "99_개발자_페이지.png")), app.quit()))


QTimer.singleShot(1500, grab)
app.exec()
print("saved:", *sorted(p.name for p in out.glob("*.png")), sep="\n  ")
