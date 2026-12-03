"""로봇팔 단계 녹화: 장착·체결 로봇 단계마다(성공·실패 모두) 그 칸의 원본 토픽을 MCAP으로 써서 MinIO에 올린다.

collector가 받은 원본 메시지(직렬화 바이트)를 메모리 버퍼에 들고 있다가, derive가 장착·체결 칸의 step_results
줄을 내면 [시작 − 앞여유, 끝 + 뒤여유] 구간을 잘라 MCAP으로 쓰고 올린 뒤 recordings에 메타데이터를 넣는다.
레일 캐리지(P+:move)·AMR 구간은 녹화하지 않는다.

    키      <reason>/<run_id>/<wheel>/<step>/<attempt>.mcap     reason = fail | success
    토픽    그 칸의 cmd·state·joint_states·feedback + /wheel_cell/events

시각은 derive와 같은 기준(/clock sim 초, 없으면 wall 상대 초)이다. /clock이 뒤로 가면(Stop → Play) 대기 중인 단계를
가진 데이터로 바로 쓰고 버퍼를 비운다. Recorder는 ROS·DB·MinIO를 모른다: 아래 write_mcap/upload가 파일을 다룬다.

설정(환경 변수): CN7_REC=0 끔, CN7_REC_PRE_S(기본 2), CN7_REC_POST_S(기본 2), CN7_REC_MAX_S(버퍼 최대 600 s),
CN7_REC_DIR(로컬 임시, 기본 ~/.cn7/recorder-spool), CN7_MCLI(기본 ~/.cn7/minio/current/mcli),
CN7_REC_MAX_GB(버킷 한도, 기본 50: 넘으면 새 녹화를 건너뛰고 보관 기간 만료로 줄면 다시 녹화),
CELL_S3_ENDPOINT/BUCKET/ACCESS_KEY/SECRET_KEY(.env, services/collectors/minio/setup.sh가 만듦).
"""
import hashlib
import json
import os
import shutil
import subprocess
import uuid
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import NamedTuple
from urllib.parse import quote, urlsplit

from common.contract import ROBOT_KINDS, SIDE_NAMES, robot_topics

EVENTS_TOPIC = "/wheel_cell/events"
STRING = "std_msgs/msg/String"
JOINT_STATE = "sensor_msgs/msg/JointState"


def arm_slots():
    """녹화할 칸 → {토픽: 메시지 형식}. 장착·체결 좌우 4칸."""
    out = {}
    for kind in ROBOT_KINDS:
        for side in SIDE_NAMES:
            cmd, state = robot_topics(kind, side)
            base = "/" + cmd.rsplit("/", 1)[0]
            out[f"{kind}_{side}"] = {"/" + cmd: STRING, "/" + state: STRING,
                                     base + "/joint_states": JOINT_STATE, base + "/feedback": STRING,
                                     EVENTS_TOPIC: STRING}
    return out


def topic_types():
    """녹화기가 구독할 토픽 전체 → 형식."""
    out = {}
    for topics in arm_slots().values():
        out.update(topics)
    return out


class Msg(NamedTuple):
    t: float              # derive 시각 기준(s)
    topic: str
    data: bytes           # 직렬화된 메시지(CDR)


class Job(NamedTuple):
    recording_id: str
    run_id: str
    vehicle: int
    actor: str
    wheel: str
    step: str
    attempt: int
    reason: str           # fail | success
    start_s: float        # 구간(앞뒤 여유 포함)
    end_s: float
    topics: dict          # 토픽 → 형식
    msgs: list            # [Msg], 시각 순

    @property
    def object_key(self):
        return "%s/%s/%s/%s/%d.mcap" % (self.reason, self.run_id, self.wheel, self.step, self.attempt)


class Recorder:
    def __init__(self, pre_s=2., post_s=2., max_s=600., new_id=uuid.uuid4):
        self.pre_s, self.post_s, self.max_s = float(pre_s), float(post_s), float(max_s)
        self._new_id = new_id
        self.slots = arm_slots()
        self.buf = deque()
        self.waiting = []                    # 뒤여유를 기다리는 (끝 시각, step 줄 값)
        self.last_t = None

    def add(self, topic, data, t):
        """원본 메시지 1개. 시각이 뒤로 가면 reset이 먼저 불려야 한다(collector가 /clock에서 부름)."""
        self.buf.append(Msg(float(t), topic, bytes(data)))
        self.last_t = t if self.last_t is None else max(self.last_t, t)

    def on_rows(self, rows):
        """derive가 낸 줄 중 장착·체결 칸 step_results를 녹화 대기에 넣는다."""
        for r in rows:
            v = r.values
            if r.table == "step_results" and v.get("actor") in self.slots:
                self.waiting.append((v["start_s"] + v["duration_s"], v))

    def due(self, now, oldest_pending=None):
        """뒤여유가 지난 단계의 Job들. oldest_pending = 아직 답이 안 온 단계 중 가장 이른 시작 시각(버퍼를 지키는 선)."""
        ready = [v for end, v in self.waiting if end + self.post_s <= now]
        self.waiting = [(end, v) for end, v in self.waiting if end + self.post_s > now]
        jobs = [self._job(v) for v in ready]
        self._prune(now, oldest_pending)
        return jobs

    def flush(self):
        """기다리는 단계를 지금 가진 데이터로 모두 쓰고 버퍼를 비운다(/clock 되감기, 종료)."""
        jobs = [self._job(v) for _, v in self.waiting]
        self.waiting, self.buf, self.last_t = [], deque(), None
        return jobs

    def _job(self, v):
        start = v["start_s"] - self.pre_s
        end = v["start_s"] + v["duration_s"] + self.post_s
        topics = self.slots[v["actor"]]
        msgs = [m for m in self.buf if start <= m.t <= end and m.topic in topics]
        return Job(str(self._new_id()), v["run_id"], v["vehicle"], v["actor"], v["wheel"], v["step"],
                   v["attempt"], "fail" if v["result"] == "fail" else "success", start, end,
                   {t: topics[t] for t in topics}, msgs)

    def _prune(self, now, oldest_pending):
        keep = now - self.pre_s
        for _, v in self.waiting:
            keep = min(keep, v["start_s"] - self.pre_s)
        if oldest_pending is not None:
            keep = min(keep, oldest_pending - self.pre_s)
        keep = max(keep, now - self.max_s)   # 답이 안 오는 단계가 있어도 버퍼는 max_s까지만
        while self.buf and self.buf[0].t < keep:
            self.buf.popleft()


# ---- 파일 (ROS 2 rosbag2_py, MinIO mcli)

def write_mcap(job, out_dir):
    """Job을 rosbag2 MCAP으로 쓰고 .mcap 파일 경로를 낸다. 메시지 시각 = derive 시각(ns)."""
    import rosbag2_py
    bag_dir = Path(out_dir) / job.recording_id
    if bag_dir.exists():
        shutil.rmtree(bag_dir)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    for i, (topic, type_name) in enumerate(job.topics.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=topic, type=type_name, serialization_format="cdr"))
    for m in job.msgs:
        writer.write(m.topic, m.data, max(0, int(m.t * 1e9)))
    del writer                               # 닫아야 MCAP 끝(footer)이 써진다
    [path] = sorted(bag_dir.glob("*.mcap"))
    return path


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def mc_host(endpoint, access, secret):
    """mcli MC_HOST_<alias> 값: 설정 파일 없이 업로드 계정을 넘긴다."""
    u = urlsplit(endpoint)
    return "%s://%s:%s@%s" % (u.scheme, quote(access, safe=""), quote(secret, safe=""), u.netloc)


def _mcli(args, env=None, mcli=None, timeout=60):
    """업로드 계정(alias cn7rec)으로 mcli를 부르고 stdout을 낸다."""
    env = os.environ if env is None else env
    mcli = mcli or env.get("CN7_MCLI") or str(Path.home() / ".cn7/minio/current/mcli")
    run_env = dict(env, MC_HOST_cn7rec=mc_host(env["CELL_S3_ENDPOINT"], env["CELL_S3_ACCESS_KEY"],
                                               env["CELL_S3_SECRET_KEY"]))
    r = subprocess.run([mcli, "--quiet", "--config-dir", str(Path(out_dir_default()) / ".mcli")] + list(args),
                       env=run_env, capture_output=True, text=True, timeout=timeout)
    if r.returncode != 0:
        raise RuntimeError("mcli %s 실패(%d): %s" % (args[0], r.returncode, (r.stderr or r.stdout).strip()[-300:]))
    return r.stdout


def upload(path, bucket, key, env=None, mcli=None):
    _mcli(["cp", str(path), "cn7rec/%s/%s" % (bucket, key)], env, mcli)


def parse_du(text):
    """`mcli du --json` 출력에서 바이트 수. 줄마다 JSON이고 마지막 size가 버킷 전체다."""
    size = None
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("{"):
            size = json.loads(line).get("size", size)
    if size is None:
        raise ValueError("du 출력에 size 없음: %r" % text[-200:])
    return int(size)


def bucket_bytes(bucket, env=None, mcli=None):
    """버킷이 지금 차지하는 바이트."""
    return parse_du(_mcli(["du", "--json", "cn7rec/%s" % bucket], env, mcli))


class Quota:
    """버킷 사용량이 한도 이상이면 녹화를 멈춘다. 사용량은 check_s마다 다시 재고, 그 사이는 올린 크기를 더해 본다.
    잴 수 없으면(MinIO 꺼짐 등) 막지 않는다: 업로드가 실패해 다시 시도한다."""

    def __init__(self, limit_bytes, measure, check_s=60., clock=None):
        import time
        self.limit, self.measure, self.check_s = limit_bytes, measure, check_s
        self.clock = clock or time.monotonic
        self.used, self.at = None, None

    def full(self):
        now = self.clock()
        if self.at is None or now - self.at >= self.check_s:
            self.at = now
            try:
                self.used = self.measure()
            except Exception:
                self.used = None
        return self.used is not None and self.used >= self.limit

    def add(self, size):
        if self.used is not None:
            self.used += size


def out_dir_default():
    return os.environ.get("CN7_REC_DIR") or str(Path.home() / ".cn7/recorder-spool")


def recording_values(job, bucket, path, digest):
    return dict(recording_id=job.recording_id, run_id=job.run_id, vehicle=job.vehicle, actor=job.actor,
                wheel=job.wheel, step=job.step, attempt=job.attempt, reason=job.reason, bucket=bucket,
                object_key=job.object_key, format="mcap", size_bytes=Path(path).stat().st_size, sha256=digest,
                sim_start_s=round(job.start_s, 3), sim_end_s=round(job.end_s, 3), topics=sorted(job.topics),
                created_at=datetime.now(timezone.utc))
