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

-- 사람이 보는 실행 번호(1, 2, 3 …). run_id(UUID)는 표 연결·MinIO 키용으로 그대로 둔다. DB가 넣을 때 매긴다
ALTER TABLE runs ADD COLUMN IF NOT EXISTS run_no BIGINT GENERATED ALWAYS AS IDENTITY UNIQUE;
-- 차 번호(같은 Play 안 1 → 2 → 3)와 AMR 작업 order(/amr_<k>/work_station)
ALTER TABLE runs ADD COLUMN IF NOT EXISTS vehicle SMALLINT;
ALTER TABLE runs ADD COLUMN IF NOT EXISTS order_id TEXT;

-- 보기용 뷰: run_no로 찾는다. 예) SELECT * FROM run_list LIMIT 10;  SELECT * FROM step_list WHERE run_no = 41;
CREATE OR REPLACE VIEW run_list AS
SELECT r.run_no, to_char(r.started_at AT TIME ZONE 'Asia/Seoul', 'MM-DD HH24:MI:SS') AS started_kst,
       r.result, round(r.total_s::numeric, 1) AS total_s, r.complete,
       (SELECT count(*) FROM step_results s WHERE s.run_id = r.run_id) AS steps,
       (SELECT count(*) FROM step_results s WHERE s.run_id = r.run_id AND s.result IS DISTINCT FROM 'done') AS step_fails,
       (SELECT count(*) FROM wheel_results w WHERE w.run_id = r.run_id AND w.mounted) AS mounted,
       (SELECT count(*) FROM wheel_results w WHERE w.run_id = r.run_id AND w.fastened) AS fastened,
       r.host, r.run_id
FROM runs r ORDER BY r.run_no DESC;
CREATE OR REPLACE VIEW step_list AS
SELECT r.run_no, s.vehicle, s.actor, s.wheel, s.step, s.attempt, s.start_s, s.duration_s, s.result, s.fail_code, s.metrics
FROM step_results s JOIN runs r USING (run_id) ORDER BY r.run_no DESC, s.start_s NULLS LAST;
CREATE OR REPLACE VIEW wheel_list AS
SELECT r.run_no, w.vehicle, w.wheel, w.mounted, w.fastened, w.retries, w.total_s
FROM wheel_results w JOIN runs r USING (run_id) ORDER BY r.run_no DESC, w.vehicle, w.wheel;
CREATE OR REPLACE VIEW event_list AS
SELECT r.run_no, e.seq, e.sim_s, e.source, e.code, e.detail
FROM events e JOIN runs r USING (run_id) ORDER BY r.run_no DESC, e.seq;
CREATE OR REPLACE VIEW recording_list AS
SELECT r.run_no, c.vehicle, c.actor, c.wheel, c.step, c.attempt, c.reason, c.bucket, c.object_key, c.size_bytes,
       c.sim_start_s, c.sim_end_s, c.created_at
FROM recordings c JOIN runs r USING (run_id) ORDER BY r.run_no DESC, c.created_at;

-- 배출구 카메라 타이어 판별(services/vision/tire_judge). 이미지 본문은 MinIO(inspection/<run_id>/<car>_<자리>_<시도>.png),
-- 불량·시간 초과는 항상, 정상은 일부만 올린다. run_id는 실행 밖 시험이면 비어 있다.
CREATE TABLE IF NOT EXISTS tire_inspections (
  inspection_id UUID PRIMARY KEY, run_id UUID REFERENCES runs, tire_id TEXT NOT NULL, vehicle SMALLINT,
  station TEXT, attempt SMALLINT, sim_s REAL, ok BOOLEAN NOT NULL, decision TEXT NOT NULL, score REAL, model TEXT,
  bucket TEXT, object_key TEXT, size_bytes BIGINT, sha256 TEXT, created_at TIMESTAMPTZ DEFAULT now());
-- 2026-12-01: 센서 구간 연속 촬영. frames 받은 장 수, ng_frames NG 장 수, frame 저장한 장(점수 최고) 번호
ALTER TABLE tire_inspections ADD COLUMN IF NOT EXISTS frames SMALLINT;
ALTER TABLE tire_inspections ADD COLUMN IF NOT EXISTS ng_frames SMALLINT;
ALTER TABLE tire_inspections ADD COLUMN IF NOT EXISTS frame SMALLINT;
CREATE INDEX IF NOT EXISTS tire_inspections_run_idx ON tire_inspections (run_id, vehicle, station);
CREATE INDEX IF NOT EXISTS tire_inspections_ng_idx ON tire_inspections (created_at) WHERE decision <> 'pass';
CREATE OR REPLACE VIEW tire_inspection_list AS
SELECT r.run_no, t.vehicle, t.station, t.attempt, t.decision, round(t.score::numeric, 3) AS score,
       t.ng_frames, t.frames, t.model,
       t.sim_s, t.bucket, t.object_key, to_char(t.created_at AT TIME ZONE 'Asia/Seoul', 'MM-DD HH24:MI:SS') AS at_kst,
       t.tire_id
FROM tire_inspections t LEFT JOIN runs r USING (run_id) ORDER BY t.created_at DESC;
