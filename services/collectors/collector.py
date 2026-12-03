"""셀 수집기: 도메인 103 레일 셀 토픽 → derive → 중앙 PostgreSQL에 바로 쓴다.

    source /opt/ros/jazzy/setup.bash; set -a; . ./.env; set +a     # CELL_DB_URL
    ROS_DOMAIN_ID=102 python3 -m collectors.collector [--host 10.10.0.2]

DB와 같은 PC(10.10.0.4)에서 돈다. DB 연결이 끊기면 종료한다(pm2가 다시 켠다: services/collectors/ecosystem.config.js, 그 사이 실행은 기록 없음).
장착·체결 로봇 단계마다 원본 토픽을 MCAP으로 남겨 MinIO에 올린다(services/collectors/recorder.py, CN7_REC=0이면 끔).
"""
import argparse
import os
import queue
import shutil
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import Image, JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from services.collectors import db, guard, inspection, recorder  # noqa: E402
from services.collectors.derive import Deriver  # noqa: E402


class Uploader(threading.Thread):
    """녹화 Job → MCAP 파일 → MinIO → recordings. ROS 수신을 막지 않게 따로 돌고 DB 연결도 따로 연다."""
    RETRIES, RETRY_S = 5, 10.

    def __init__(self, url, logger, env=None):
        super().__init__(name="recorder-upload", daemon=True)
        self.url, self.log, self.env = url, logger, dict(os.environ if env is None else env)
        self.bucket = self.env.get("CELL_S3_BUCKET", "cn7-cell-bags")
        self.out_dir = Path(recorder.out_dir_default())
        self.jobs = queue.Queue()
        self.uploaded = self.failed = self.skipped = 0
        self.conn = None
        limit_gb = float(self.env.get("CN7_REC_MAX_GB", 50))
        self.quota = recorder.Quota(limit_gb * 1e9, lambda: recorder.bucket_bytes(self.bucket, self.env))
        self.stopped = False

    def put(self, jobs):
        for job in jobs:
            self.jobs.put(job)

    def close(self, timeout=10.):
        self.jobs.put(None)
        self.join(timeout)
        if self.is_alive():
            self.log.error("녹화 업로드가 %.0f s 안에 안 끝남, 남은 %d개는 버림" % (timeout, self.jobs.qsize()))

    def run(self):
        while (job := self.jobs.get()) is not None:
            if self.over_quota():
                self.skipped += 1
                continue
            for attempt in range(1, self.RETRIES + 1):
                try:
                    self.save(job)
                    self.uploaded += 1
                    break
                except Exception as error:
                    self.log.error("녹화 %s 실패(%d/%d): %s" % (job.object_key, attempt, self.RETRIES, error))
                    if self.conn is not None:
                        self.conn.close()
                        self.conn = None
                    time.sleep(self.RETRY_S)
            else:
                self.failed += 1
                self.log.error("녹화 %s 포기, 파일은 %s에 남김" % (job.object_key, self.out_dir / job.recording_id))
        if self.conn is not None:
            self.conn.close()

    def over_quota(self):
        """버킷이 한도 이상이면 True. 멈춤·재개가 바뀔 때만 로그."""
        full = self.quota.full()
        if full != self.stopped:
            self.stopped = full
            used = (self.quota.used or 0) / 1e9
            if full:
                self.log.warning("녹화 멈춤: 버킷 %.1f GB ≥ 한도 %.1f GB (CN7_REC_MAX_GB)" % (used, self.quota.limit / 1e9))
            else:
                self.log.info("녹화 다시 시작: 버킷 %.1f GB" % used)
        return full

    def save(self, job):
        if isinstance(job, inspection.InspectionJob):
            return self.save_inspection(job)
        path = self.out_dir / job.recording_id
        mcap = next(path.glob("*.mcap"), None) if path.exists() else None
        if mcap is None:
            self.out_dir.mkdir(parents=True, exist_ok=True)
            mcap = recorder.write_mcap(job, self.out_dir)
        recorder.upload(mcap, self.bucket, job.object_key, env=self.env)
        if self.conn is None:
            self.conn = db.connect(self.url)
        values = recorder.recording_values(job, self.bucket, mcap, recorder.sha256(mcap))
        db.insert_recording(self.conn, values)
        self.quota.add(values["size_bytes"])
        shutil.rmtree(path, ignore_errors=True)       # 올리고 적었으면 로컬 임시는 지운다


    def save_inspection(self, job):
        """판별 이미지(PNG) → MinIO → tire_inspections. 로컬 임시 파일은 올린 뒤 지운다."""
        values = dict(job.values, bucket=self.bucket)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        path = self.out_dir / (values["inspection_id"] + ".png")
        path.write_bytes(job.png)
        recorder.upload(path, self.bucket, values["object_key"], env=self.env)
        if self.conn is None:
            self.conn = db.connect(self.url)
        inspection.insert_inspection(self.conn, values)
        self.quota.add(values["size_bytes"])
        path.unlink(missing_ok=True)


class Collector(Node):
    def __init__(self, conn, host, uploader=None):
        super().__init__("cell_collector")
        self.conn, self.deriver = conn, Deriver(host=host)
        self.received = self.written = 0
        self.rec, self.uploader = None, uploader
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        for topic in self.deriver.topics():
            self.create_subscription(String, topic, lambda msg, t=topic: self.on_message(t, msg.data), qos)
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        if uploader is not None:
            env = os.environ
            self.rec = recorder.Recorder(float(env.get("CN7_REC_PRE_S", 2)), float(env.get("CN7_REC_POST_S", 2)),
                                         float(env.get("CN7_REC_MAX_S", 600)))
            types = {recorder.STRING: String, recorder.JOINT_STATE: JointState}
            for topic, type_name in recorder.topic_types().items():
                q = qos_profile_sensor_data if type_name == recorder.JOINT_STATE else qos
                self.create_subscription(types[type_name], topic,
                                         lambda data, t=topic: self.rec.add(t, data, self.deriver.now(time.time())),
                                         q, raw=True)
            self.create_timer(1., self.record_due)
        self.inspect = None
        if os.environ.get("CN7_INSPECT", "1") != "0":
            # 배출구 판별(services/vision/tire_judge): 이미지·판정 짝 → tire_inspections, 이미지는 MinIO
            self.inspect = inspection.InspectionLog(keep_ok=float(os.environ.get("CN7_INSPECT_KEEP_OK", 0.05)))
            self.create_subscription(Image, "/tire_inspection/image", self.on_inspection_image, qos)
            self.create_subscription(String, "/tire_inspection/verdict",
                                     lambda m: self.on_inspection(self.inspect.on_verdict, m.data), qos)
            self.create_subscription(String, "/tire_inspection/event",
                                     lambda m: self.on_inspection(self.inspect.on_event, m.data), qos)
        self.create_timer(10., self.report)
        self.get_logger().info("구독 %d개 + /clock, 녹화 %s" % (
            len(self.deriver.topics()), "%d개 토픽" % len(recorder.topic_types()) if self.rec else "끔"))

    def report(self):
        text = "받음 %d, 쓴 줄 %d, 실행 %s" % (self.received, self.written,
                                         self.deriver.run.id[:8] if self.deriver.run else "-")
        if self.uploader is not None:
            u = self.uploader
            text += ", 녹화 올림 %d 대기 %d 포기 %d 한도초과 %d%s" % (u.uploaded, u.jobs.qsize(), u.failed, u.skipped,
                                                           " (멈춤)" if u.stopped else "")
        self.get_logger().info(text)

    def record_due(self):
        run = self.deriver.run
        starts = [p[2] for slot, p in (run.pending.items() if run else ()) if slot in self.rec.slots]
        self.uploader.put(self.rec.due(self.deriver.now(time.time()), min(starts) if starts else None))

    def record_flush(self):
        if self.rec is not None:
            self.uploader.put(self.rec.flush())

    def save(self, rows):
        if not rows:
            return
        if self.rec is not None:
            self.rec.on_rows(rows)
        import psycopg
        try:
            db.insert(self.conn, rows)
            self.written += len(rows)
        except psycopg.OperationalError as error:       # DB 연결 끊김: 종료하고 다시 켜지게
            self.get_logger().fatal("DB 연결 끊김, 종료: %s" % error)
            raise SystemExit(1)
        except Exception as error:                      # 그 줄의 문제: 기록하고 계속
            self.get_logger().error("쓰기 실패 %s: %s" % ([r.table for r in rows], error))

    def on_inspection_image(self, msg):
        try:
            self.inspect.on_image(msg.header.frame_id, inspection.rgb_from_image(msg))
        except Exception as error:
            self.get_logger().error("판별 이미지 해석 실패 %s: %s" % (msg.header.frame_id, error))

    def on_inspection(self, handler, text):
        run_id = self.deriver.run.id if self.deriver.run else None
        try:
            job = handler(text, run_id)
        except Exception as error:
            self.get_logger().error("판별 메시지 해석 실패: %s (%s)" % (error, text[:120]))
            return
        if job is None:
            return
        if job.png is not None and self.uploader is not None:
            self.uploader.put([job])                    # 이미지와 줄을 같이 올림(업로드 스레드)
            return
        values = {k: v for k, v in job.values.items() if k not in ("object_key", "size_bytes", "sha256")}
        import psycopg
        try:
            inspection.insert_inspection(self.conn, values)
        except psycopg.OperationalError as error:
            self.get_logger().fatal("DB 연결 끊김, 종료: %s" % error)
            raise SystemExit(1)
        except Exception as error:
            self.get_logger().error("판별 줄 쓰기 실패 %s: %s" % (values.get("tire_id"), error))

    def on_message(self, topic, text):
        self.received += 1
        self.save(self.deriver.on_message(topic, text, time.time()))

    def on_clock(self, msg):
        sim = msg.clock.sec + msg.clock.nanosec * 1e-9
        rewind = self.deriver.rewinds(sim)
        rows = self.deriver.on_clock(sim, time.time())
        self.save(rows)
        if rewind:                                      # Stop → Play: 기다리던 단계를 지금 데이터로 쓰고 버퍼를 비움
            self.record_flush()


def cleanup_step(log, name, fn):
    """종료 정리 한 단계. 실패해도 다음 단계로 넘어간다(SystemExit 포함, 두 번째 Ctrl-C는 그대로 끝냄)."""
    try:
        fn()
    except (Exception, SystemExit) as error:
        log.error("종료 정리 '%s' 실패: %r" % (name, error))


def main():
    ap = argparse.ArgumentParser(description="셀 수집기 (도메인은 ROS_DOMAIN_ID)")
    ap.add_argument("--host", default="10.10.0.2", help="runs.host에 넣을 셀 PC")
    args = ap.parse_args()
    if not guard.allowed_here():
        print("셀 수집기는 관제 PC(%s)에서만 돈다. 다른 PC에서 켜면 같은 사이클이 DB에 두 번 들어간다. "
              "시험이면 CN7_COLLECTOR_FORCE=1" % guard.COLLECTOR_IP, file=sys.stderr)
        sys.exit(guard.NOT_HERE)
    url = os.environ.get("CELL_DB_URL")
    if not url:
        sys.exit("CELL_DB_URL 없음 (.env)")
    conn = db.connect(url)
    uploader = None
    if os.environ.get("CN7_REC", "1") != "0":
        missing = [k for k in ("CELL_S3_ENDPOINT", "CELL_S3_ACCESS_KEY", "CELL_S3_SECRET_KEY") if not os.environ.get(k)]
        if missing:
            print("녹화 끔: .env에 %s 없음 (services/collectors/minio/setup.sh)" % ", ".join(missing), file=sys.stderr)
        else:
            import logging
            logging.basicConfig(level=logging.INFO)
            uploader = Uploader(url, logging.getLogger("recorder"))
            uploader.start()
    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("CN7_ROS_DOMAIN", "103"))   # 기본 운영 도메인 103
    rclpy.init()
    node = Collector(conn, args.host, uploader)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # pm2 stop(SIGINT)·재부팅·kill(SIGTERM)
        pass
    finally:
        # 한 단계가 실패해도(DB 끊김이면 save가 SystemExit) 녹화 업로드·정리는 이어서 한다
        log = node.get_logger()
        cleanup_step(log, "진행 중 실행 기록", lambda: node.save(node.deriver.close(time.time())))
        cleanup_step(log, "녹화 넘기기", node.record_flush)
        if uploader is not None:
            cleanup_step(log, "녹화 업로드 마무리", uploader.close)
        cleanup_step(log, "노드 정리", node.destroy_node)
        cleanup_step(log, "DB 연결 닫기", conn.close)
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
