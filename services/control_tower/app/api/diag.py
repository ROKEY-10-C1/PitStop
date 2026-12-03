"""시스템 진단(DB·서버): DB 응답 시간, 표마다 행 수·마지막 기록 시각, 이 서버의 ROS 환경."""
import os
import time

from db import rows

TABLES = (("runs", "started_at"), ("step_results", None), ("wheel_results", None), ("events", None),
          ("tire_inspections", "created_at"))


def summary(q):
    env = {k: os.environ.get(k) for k in ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY", "FASTRTPS_DEFAULT_PROFILES_FILE")}
    t0 = time.time()
    try:
        ver = rows("select version() as v, now() as now")[0]
    except Exception as exc:     # noqa: BLE001  DB가 없어도 ROS 환경은 보인다
        return {"env": env, "db": {"ok": False, "error": "%s: %s" % (type(exc).__name__, exc)}}
    ping_ms = round((time.time() - t0) * 1000, 1)
    tables = []
    for name, col in TABLES:
        r = rows(f"select count(*) as n{', max(' + col + ') as last' if col else ''} from {name}")[0]
        tables.append({"table": name, "n": r["n"], "last": r.get("last").isoformat() if r.get("last") else None})
    last_run = rows("select run_no, host, started_at, ended_at, result, counts from runs order by started_at desc limit 5")
    for r in last_run:
        r["started_at"] = r["started_at"].isoformat() if r["started_at"] else None
        r["ended_at"] = r["ended_at"].isoformat() if r["ended_at"] else None
    return {"env": env, "db": {"ok": True, "ping_ms": ping_ms, "version": ver["v"].split(" on ")[0], "now": ver["now"].isoformat()},
            "tables": tables, "runs": last_run}


ROUTES = {"/api/diag": summary}
