import unittest

try:
    from cn7_monitor import db_view
except ModuleNotFoundError:          # PySide6 없는 환경
    db_view = None


class FakeCursor:
    def __init__(self, log, rows):
        self.log, self.rows = log, rows
    def __enter__(self): return self
    def __exit__(self, *a): return False
    def execute(self, sql, params=()): self.log.append((sql, params))
    def fetchall(self): return self.rows


class FakeConn:
    def __init__(self, rows=()):
        self.log, self.rows = [], list(rows)
    def cursor(self): return FakeCursor(self.log, self.rows)


@unittest.skipIf(db_view is None, "PySide6 미설치")
class DbViewTest(unittest.TestCase):
    def test_mask_url(self):
        self.assertEqual(db_view.mask_url("postgresql://u:secret@h:5432/cell"), "postgresql://u:***@h:5432/cell")
        self.assertEqual(db_view.mask_url("postgresql://h/cell"), "postgresql://h/cell")

    def test_runs_select_only_with_limit(self):
        conn = FakeConn([("id", "host", None, None, "ok", 1.0, True)])
        rows = db_view.fetch_runs(conn, 7, failed_only=True)
        sql, params = conn.log[0]
        self.assertTrue(sql.startswith("SELECT"))
        self.assertIn("IS DISTINCT FROM 'ok'", sql)
        self.assertEqual(params, (7,))
        self.assertEqual(rows, [["id", "host", None, None, "ok", 1.0, True]])

    def test_detail_queries_three_tables_by_run(self):
        conn = FakeConn()
        detail = db_view.fetch_run_detail(conn, "rid")
        self.assertEqual(set(detail), {"steps", "wheels", "events"})
        self.assertEqual([p for _, p in conn.log], [("rid",)] * 3)
        self.assertTrue(all(s.startswith("SELECT") for s, _ in conn.log))

    def test_daily_counts_ok_by_korean_day(self):
        conn = FakeConn([("2026-11-30", 5, 3, 1, 1, 3, 152.3, 140.0)])
        rows = db_view.fetch_daily(conn, 7)
        sql, params = conn.log[0]
        self.assertTrue(sql.startswith("WITH") and "SELECT" in sql)
        self.assertIn("Asia/Seoul", sql)
        self.assertIn("result = 'ok'", sql)
        self.assertEqual(params, (7,))
        self.assertEqual(rows[0][2], 3)


if __name__ == "__main__":
    unittest.main()
