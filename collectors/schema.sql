-- 셀 실행 결과. complete: 실행 처음부터 끝(charging)까지 받았는가
CREATE TABLE IF NOT EXISTS runs (
  run_id UUID PRIMARY KEY, host TEXT NOT NULL, started_at TIMESTAMPTZ, ended_at TIMESTAMPTZ,
  result TEXT, total_s REAL, counts JSONB, complete BOOLEAN);
CREATE TABLE IF NOT EXISTS step_results (
  run_id UUID REFERENCES runs, vehicle SMALLINT, actor TEXT, wheel TEXT, step TEXT, attempt SMALLINT,
  start_s REAL, duration_s REAL, result TEXT, fail_code TEXT,
  PRIMARY KEY (run_id, vehicle, actor, wheel, step, attempt));
CREATE TABLE IF NOT EXISTS wheel_results (
  run_id UUID REFERENCES runs, vehicle SMALLINT, wheel TEXT, mounted BOOLEAN, fastened BOOLEAN,
  retries SMALLINT, total_s REAL,
  PRIMARY KEY (run_id, vehicle, wheel));
CREATE TABLE IF NOT EXISTS events (
  run_id UUID REFERENCES runs, seq INTEGER, sim_s REAL, source TEXT, code TEXT, detail TEXT,
  PRIMARY KEY (run_id, seq));
