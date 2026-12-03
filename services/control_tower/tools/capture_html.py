"""로컬 HTML 파일을 Qt WebEngine으로 열어 PNG로 저장한다(화면 없이 offscreen).

    QT_QPA_PLATFORM=offscreen system_monitor/.venv/bin/python services/control_tower/tools/capture_html.py <html> <png> [너비] [높이]
"""
import sys
from pathlib import Path

from PySide6.QtCore import QTimer, QUrl
from PySide6.QtWebEngineWidgets import QWebEngineView
from PySide6.QtWidgets import QApplication

src, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2])
w, h = (int(sys.argv[3]), int(sys.argv[4])) if len(sys.argv) > 4 else (1440, 2000)
app = QApplication([])
view = QWebEngineView()
view.resize(w, h)
view.load(QUrl.fromLocalFile(str(src)))
view.show()
view.loadFinished.connect(lambda ok: QTimer.singleShot(2500, lambda: (view.grab().save(str(out)), app.quit())))
app.exec()
print("saved", out)
