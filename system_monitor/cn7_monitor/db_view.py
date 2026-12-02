"""중앙 PostgreSQL(collectors가 쓰는 runs·step_results·wheel_results·events) 읽기 전용 조회.

질의 함수는 Qt 없이 시험할 수 있게 연결 객체만 받는다. 화면은 질의마다 새로 연결하고
읽기 전용 세션으로 연 뒤 닫는다. 접속 주소는 CELL_DB_URL 또는 --db-url로 받는다.
"""
from __future__ import annotations
import os
import re

from PySide6.QtCore import QThread, Signal
from PySide6.QtWidgets import (QHBoxLayout, QLabel, QLineEdit, QPushButton, QSpinBox, QSplitter,
                               QTabWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget, QCheckBox, QHeaderView)
from PySide6.QtCore import Qt
from PySide6.QtGui import QColor

RUN_COLS = ["run_id", "host", "started_at", "ended_at", "result", "total_s", "complete"]
STEP_COLS = ["vehicle", "actor", "wheel", "step", "attempt", "start_s", "duration_s", "result", "fail_code"]
WHEEL_COLS = ["vehicle", "wheel", "mounted", "fastened", "retries", "total_s"]
EVENT_COLS = ["seq", "sim_s", "source", "code", "detail"]
STAT_COLS = ["actor", "step", "n", "fails", "avg_s", "min_s", "max_s"]


def mask_url(url):
    """화면 표시용: 비밀번호를 가린다."""
    return re.sub(r"(://[^:/@]+:)[^@]*@", r"\1***@", url or "")


def _rows(conn, sql, params=()):
    with conn.cursor() as cur:
        cur.execute(sql, params)
        return [list(r) for r in cur.fetchall()]


def fetch_runs(conn, limit=50, failed_only=False):
    where = "WHERE result IS DISTINCT FROM 'ok'" if failed_only else ""
    return _rows(conn, f"SELECT {', '.join(RUN_COLS)} FROM runs {where} "
                       "ORDER BY started_at DESC NULLS LAST LIMIT %s", (int(limit),))


def fetch_run_detail(conn, run_id):
    return {
        "steps": _rows(conn, f"SELECT {', '.join(STEP_COLS)} FROM step_results WHERE run_id = %s "
                             "ORDER BY start_s NULLS LAST, vehicle, actor", (run_id,)),
        "wheels": _rows(conn, f"SELECT {', '.join(WHEEL_COLS)} FROM wheel_results WHERE run_id = %s "
                              "ORDER BY vehicle, wheel", (run_id,)),
        "events": _rows(conn, f"SELECT {', '.join(EVENT_COLS)} FROM events WHERE run_id = %s ORDER BY seq",
                        (run_id,)),
    }


def fetch_step_stats(conn, limit=50):
    """최근 limit개 실행의 단계별 횟수·실패·소요 시간."""
    return _rows(conn,
                 "WITH recent AS (SELECT run_id FROM runs ORDER BY started_at DESC NULLS LAST LIMIT %s) "
                 "SELECT actor, step, count(*), count(*) FILTER (WHERE result IS DISTINCT FROM 'done' "
                 "AND result IS DISTINCT FROM 'ok'), round(avg(duration_s)::numeric, 2), "
                 "round(min(duration_s)::numeric, 2), round(max(duration_s)::numeric, 2) "
                 "FROM step_results WHERE run_id IN (SELECT run_id FROM recent) "
                 "GROUP BY actor, step ORDER BY actor, step", (int(limit),))


DAILY_COLS = ["day", "runs", "ok", "fault", "other", "all_fastened", "avg_ok_s", "best_ok_s"]


def fetch_daily(conn, days=14):
    """하루(한국시간)별 실행 수와 성공 수. 성공 = result 'ok'(빈 AMR 충전 칸 도착),
    all_fastened = 그중 네 바퀴 모두 체결(wheel_results)된 실행."""
    return _rows(conn,
                 "WITH r AS (SELECT run_id, result, total_s, (started_at AT TIME ZONE 'Asia/Seoul')::date AS day "
                 "FROM runs WHERE started_at >= now() - make_interval(days => %s)), "
                 "f AS (SELECT run_id, count(*) FILTER (WHERE fastened) AS n FROM wheel_results GROUP BY run_id) "
                 "SELECT to_char(r.day, 'YYYY-MM-DD'), count(*), count(*) FILTER (WHERE result = 'ok'), "
                 "count(*) FILTER (WHERE result = 'fault'), "
                 "count(*) FILTER (WHERE result IS DISTINCT FROM 'ok' AND result IS DISTINCT FROM 'fault'), "
                 "count(*) FILTER (WHERE result = 'ok' AND coalesce(f.n, 0) >= 4), "
                 "round(avg(total_s) FILTER (WHERE result = 'ok')::numeric, 1), "
                 "round(min(total_s) FILTER (WHERE result = 'ok')::numeric, 1) "
                 "FROM r LEFT JOIN f USING (run_id) GROUP BY r.day ORDER BY r.day DESC", (int(days),))


def run_query(url, job, *args):
    """job(conn, *args)를 읽기 전용 세션에서 실행한다."""
    import psycopg
    with psycopg.connect(url, connect_timeout=3) as conn:
        conn.read_only = True
        return job(conn, *args)


class DbWorker(QThread):
    done = Signal(str, object)      # kind, result
    failed = Signal(str, str)       # kind, message

    def __init__(self, url, kind, job, *args):
        super().__init__()
        self.url, self.kind, self.job, self.args = url, kind, job, args

    def run(self):
        try:
            self.done.emit(self.kind, run_query(self.url, self.job, *self.args))
        except ModuleNotFoundError:
            self.failed.emit(self.kind, "psycopg 미설치: pip install \"psycopg[binary]\"")
        except Exception as exc:
            self.failed.emit(self.kind, f"{type(exc).__name__}: {str(exc).strip()[:300]}")


def _table(headers):
    w = QTableWidget(0, len(headers))
    w.setHorizontalHeaderLabels(headers)
    w.verticalHeader().setVisible(False)
    w.setAlternatingRowColors(True)
    w.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    w.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
    w.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
    w.horizontalHeader().setStretchLastSection(True)
    return w


def _text(v):
    if v is None:
        return ""
    if hasattr(v, "strftime"):
        return v.strftime("%m-%d %H:%M:%S")
    if isinstance(v, float):
        return f"{v:.2f}"
    return str(v)


BAD = ("fail", "fault", "error", "timeout")


def _fill(w, rows, status_col=None):
    w.setRowCount(len(rows))
    for r, row in enumerate(rows):
        bad = status_col is not None and any(b in str(row[status_col]).lower() for b in BAD)
        for c, v in enumerate(row):
            item = QTableWidgetItem(_text(v))
            item.setToolTip(str(v))
            if bad:
                item.setForeground(QColor("#fb7185"))
            w.setItem(r, c, item)
    w.resizeColumnsToContents()


class DbPage(QWidget):
    """Read-only connection check with a single execution summary table."""

    def __init__(self, url=None):
        super().__init__()
        self.workers = set()
        self.run_ids = []
        v = QVBoxLayout(self)
        v.setContentsMargins(0, 12, 0, 0)
        v.setSpacing(8)
        row = QHBoxLayout()
        self.url_edit = QLineEdit(url or os.getenv("CELL_DB_URL", ""))
        self.url_edit.setEchoMode(QLineEdit.EchoMode.Password)
        self.url_edit.setPlaceholderText("postgresql://user:pass@host:5432/cell  (CELL_DB_URL)")
        show = QCheckBox("주소 보기")
        show.toggled.connect(lambda on: self.url_edit.setEchoMode(
            QLineEdit.EchoMode.Normal if on else QLineEdit.EchoMode.Password))
        self.query_button = QPushButton("조회")
        self.query_button.setObjectName("primary")
        self.query_button.clicked.connect(self.query_runs)
        row.addWidget(QLabel("DB"))
        row.addWidget(self.url_edit, 1)
        row.addWidget(show)
        row.addWidget(self.query_button)
        v.addLayout(row)
        self.status = QLabel("조회 대기")
        self.status.setObjectName("muted")
        self.status.setWordWrap(True)
        v.addWidget(self.status)
        self.runs = _table(["ID", "시작", "끝", "결과", "총 걸린 시간 (초)"])
        self.runs.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        v.addWidget(self.runs, 1)

    def _start(self, kind, job, *args):
        url = self.url_edit.text().strip()
        if not url:
            self.status.setText("DB 주소를 입력하세요.")
            return
        w = DbWorker(url, kind, job, *args)
        w.done.connect(self.on_done)
        w.failed.connect(self.on_failed)
        w.finished.connect(lambda: self.workers.discard(w))
        self.workers.add(w)
        self.query_button.setEnabled(False)
        self.status.setText("DB 조회 중…")
        w.start()

    def query_runs(self):
        self.runs.setRowCount(0)
        self.run_ids = []
        self._start("runs", fetch_runs, 50, False)

    def on_done(self, kind, result):
        if kind != "runs":
            return
        self.query_button.setEnabled(True)
        self.run_ids = [r[0] for r in result]
        rows = []
        for r in result:
            values = [r[0], r[2], r[3], r[4], r[5]]
            rows.append(["—" if value is None else
                         value.strftime("%Y-%m-%d %H:%M:%S") if hasattr(value, "strftime") else
                         value for value in values])
        _fill(self.runs, rows, status_col=3)
        self.status.setText(f"DB 조회 성공 · 최근 실행 {len(result)}개" if result else
                            "DB 조회 성공 · 저장된 실행 기록이 없습니다.")

    def on_failed(self, kind, message):
        self.query_button.setEnabled(True)
        self.runs.setRowCount(0)
        self.run_ids = []
        self.status.setText(f"DB 조회 실패: {message}")

    def shutdown(self):
        for w in list(self.workers):
            w.wait(4000)
