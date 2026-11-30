-- 셀 실행 결과. complete: 실행 처음부터 끝(charging)까지 받았는가
-- DB에는 요약·검색용 값만 둔다. 관절/F-T/pose 같은 고주파 원본은 MinIO의 MCAP 파일로 두고 recordings에 메타데이터만 남긴다.
CREATE TABLE IF NOT EXISTS runs (
  run_id UUID PRIMARY KEY, host TEXT NOT NULL, started_at TIMESTAMPTZ, ended_at TIMESTAMPTZ,
  result TEXT, total_s REAL, counts JSONB, complete BOOLEAN);
CREATE TABLE IF NOT EXISTS step_results (
  run_id UUID REFERENCES runs, vehicle SMALLINT, actor TEXT, wheel TEXT, step TEXT, attempt SMALLINT,
  start_s REAL, duration_s REAL, result TEXT, fail_code TEXT, metrics JSONB,
  PRIMARY KEY (run_id, vehicle, actor, wheel, step, attempt));
ALTER TABLE step_results ADD COLUMN IF NOT EXISTS metrics JSONB;
CREATE TABLE IF NOT EXISTS wheel_results (
  run_id UUID REFERENCES runs, vehicle SMALLINT, wheel TEXT, mounted BOOLEAN, fastened BOOLEAN,
  retries SMALLINT, total_s REAL,
  PRIMARY KEY (run_id, vehicle, wheel));
CREATE TABLE IF NOT EXISTS events (
  run_id UUID REFERENCES runs, seq INTEGER, sim_s REAL, source TEXT, code TEXT, detail TEXT,
  PRIMARY KEY (run_id, seq));
CREATE TABLE IF NOT EXISTS recordings (
  recording_id UUID PRIMARY KEY, run_id UUID REFERENCES runs, vehicle SMALLINT, actor TEXT, wheel TEXT,
  step TEXT, attempt SMALLINT, reason TEXT, bucket TEXT NOT NULL, object_key TEXT NOT NULL,
  format TEXT NOT NULL DEFAULT 'mcap', size_bytes BIGINT, sha256 TEXT, sim_start_s REAL, sim_end_s REAL,
  topics JSONB, created_at TIMESTAMPTZ DEFAULT now());
CREATE INDEX IF NOT EXISTS recordings_run_id_idx ON recordings (run_id);
CREATE INDEX IF NOT EXISTS recordings_fail_idx ON recordings (run_id, wheel, step, attempt) WHERE reason = 'fail';
