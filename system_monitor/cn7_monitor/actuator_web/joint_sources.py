"""Read-only run→recordings→MCAP linkage. DB summaries are never joint samples."""
from copy import deepcopy
import hashlib
import io
import json
import os
from pathlib import Path
import threading
import uuid
from urllib.parse import urlsplit
from .timing import database
from .live import default_config
from .mcap_import import import_mcap,MAX_MCAP_BYTES


def run_recordings(url,run_id):
    run_id=str(uuid.UUID(run_id))
    with database(url) as conn:
        row=conn.execute('SELECT run_no,result,complete FROM runs WHERE run_id=%s',(run_id,)).fetchone()
        if not row:raise ValueError('실행 ID가 중앙 DB에 없습니다.')
        data=conn.execute('SELECT q.recording_id::text,q.actor,q.wheel,q.step,q.attempt,q.vehicle,q.bucket,q.object_key,q.size_bytes,q.sha256,q.sim_start_s,q.sim_end_s,s.start_s,s.duration_s,q.topics FROM recordings q LEFT JOIN step_results s ON s.run_id=q.run_id AND s.vehicle=q.vehicle AND s.actor=q.actor AND s.wheel=q.wheel AND s.step=q.step AND s.attempt=q.attempt WHERE q.run_id=%s ORDER BY q.sim_start_s,q.actor LIMIT 501',(run_id,)).fetchall()
    if len(data)>500:raise ValueError('한 번에 조회할 MCAP 파일은 500개 이하입니다. 실행을 나눠 조회하세요.')
    keys=('recording_id','actor','wheel','step','attempt','vehicle','bucket','object_key','size_bytes','sha256','sim_start_s','sim_end_s','step_start_s','step_duration_s','topics')
    return dict(run_id=run_id,run_no=row[0],result=row[1],complete=bool(row[2]),recordings=[dict(zip(keys,r)) for r in data])


class JointSources:
    def __init__(self,store,db_context=None,collection_config=None,path=None,fetch=None):
        self.store=store;self.db_context=db_context if db_context is not None else {};self.collection_config=collection_config or default_config()
        self.path=Path(path or store.path.parent/'joint_source_settings.json');self.lock=threading.RLock();self.jobs={};self.fetch=fetch or self._fetch
        self.settings={'endpoint':os.getenv('CELL_S3_ENDPOINT',''),'access_key':os.getenv('CELL_S3_ACCESS_KEY',''),'secret_key':os.getenv('CELL_S3_SECRET_KEY','')}
        self.config_error=None
        if self.path.exists():
            try:self.settings.update(json.loads(self.path.read_text(encoding='utf-8-sig')))
            except (ValueError,OSError):self.config_error='MCAP 저장소 설정을 읽지 못했습니다. 다시 저장하세요.'
    def public(self):
        with self.lock:return dict(endpoint=self.settings.get('endpoint',''),credentials_set=bool(self.settings.get('access_key') and self.settings.get('secret_key')),config_error=self.config_error,jobs=deepcopy(list(self.jobs.values())[-10:]))
    def configure(self,payload):
        endpoint=str(payload.get('endpoint','')).strip();u=urlsplit(endpoint)
        if endpoint and (u.scheme not in ('http','https') or not u.hostname or u.username or u.password or u.query or u.fragment or u.path not in ('','/')):raise ValueError('MinIO 주소는 http(s)://호스트:포트 형식입니다.')
        with self.lock:
            value=dict(self.settings,endpoint=endpoint)
            if payload.get('clear_credentials'):value.update(access_key='',secret_key='')
            elif payload.get('access_key') or payload.get('secret_key'):
                if not payload.get('access_key') or not payload.get('secret_key'):raise ValueError('Access Key와 Secret Key를 함께 입력하세요.')
                value.update(access_key=str(payload['access_key']),secret_key=str(payload['secret_key']))
            self.path.parent.mkdir(parents=True,exist_ok=True);temp=self.path.with_suffix('.tmp')
            temp.write_text(json.dumps(value,ensure_ascii=False),encoding='utf-8')
            if os.name!='nt':temp.chmod(0o600)
            temp.replace(self.path);self.settings=value;self.config_error=None
        return self.public()
    def _fetch(self,item):
        if int(item.get('size_bytes') or 0)>MAX_MCAP_BYTES:raise ValueError('원본 MCAP이 128MB를 초과합니다. 파일을 나눠 가져오세요.')
        with self.lock:cfg=dict(self.settings)
        endpoint=cfg.get('endpoint','')
        if not endpoint:raise ValueError('원본 MCAP의 MinIO 접속 주소를 먼저 설정하세요. DB 접속 주소와 별도입니다.')
        try:
            from minio import Minio
            import urllib3
        except ImportError:raise ValueError('원본 MCAP 조회에는 minio 패키지가 필요합니다. requirements.txt를 설치하세요.')
        u=urlsplit(endpoint)
        client=Minio(endpoint=u.netloc,access_key=cfg.get('access_key') or None,secret_key=cfg.get('secret_key') or None,secure=u.scheme=='https',
                     http_client=urllib3.PoolManager(timeout=urllib3.Timeout(connect=4,read=20),retries=False))
        response=None
        try:
            response=client.get_object(bucket_name=item['bucket'],object_name=item['object_key'])
            data=response.read(MAX_MCAP_BYTES+1)
            if len(data)>MAX_MCAP_BYTES:raise ValueError('원본 MCAP이 128MB를 초과합니다.')
            return data
        except ValueError:raise
        except Exception as error:
            code=getattr(error,'code',None)
            if code in ('AccessDenied','InvalidAccessKeyId','SignatureDoesNotMatch'):raise ValueError('MinIO 원본 읽기 인증이 필요하거나 인증 정보가 맞지 않습니다.')
            if code in ('NoSuchKey','NoSuchBucket'):raise ValueError('DB에는 녹화 경로가 있지만 저장소에서 원본 파일을 찾지 못했습니다.')
            raise ValueError('MinIO 원본을 읽지 못했습니다. 접속 주소·네트워크·읽기 권한을 확인하세요.')
        finally:
            if response is not None:response.close();response.release_conn()
    def start(self,run_id):
        run_id=str(uuid.UUID(run_id))
        with self.lock:
            for job in self.jobs.values():
                if job['run_id']==run_id and job['state']=='loading':return job
            job={'id':uuid.uuid4().hex,'run_id':run_id,'state':'loading','done':0,'total':None,'joint_samples':0,'errors':[]};self.jobs[job['id']]=job
        threading.Thread(target=self._load,args=(job,),name='joint-mcap-source',daemon=True).start()
        return deepcopy(job)
    def _load(self,job):
        try:
            info=run_recordings(self.db_context.get('url',''),job['run_id'])
            with self.lock:job['total']=len(info['recordings'])
            existing={r.get('source_recording_id'):r for r in self.store.list() if r.get('source_run_id')==job['run_id'] and r.get('kind')=='imported'}
            for item in info['recordings']:
                if item['actor'] not in self.collection_config['slots']:continue
                if item['recording_id'] in existing:
                    with self.lock:job['done']+=1;job['joint_samples']+=existing[item['recording_id']].get('joint_sample_count',0)
                    continue
                try:
                    content=self.fetch(item)
                    if item.get('sha256') and hashlib.sha256(content).hexdigest()!=item['sha256']:raise ValueError('MCAP 해시가 DB 기록과 다릅니다. 연결하지 않았습니다.')
                    cache=self.path.parent/'joint_source_cache'/info['run_id'];cache.mkdir(parents=True,exist_ok=True)
                    (cache/(item['recording_id']+'.mcap')).write_bytes(content)
                    try:
                        record=import_mcap(io.BytesIO(content),{'robot':item['actor'].split('_')[0],'filename':Path(item['object_key']).name,'time_basis_hint':'sim'},self.collection_config)
                    except ValueError as error:
                        if not str(error).startswith(('선택한 로봇의 지원 토픽이 없습니다.','해석할 관절·상태 데이터가 없습니다.')):raise
                        # An empty per-step pre-roll is still a real downloaded
                        # recording. Retain it without inventing observations or
                        # aborting the rest of this run's files.
                        record=dict(robot=item['actor'].split('_')[0],source_format='.mcap',telemetry=[],phases=[],metrics={},parameters={},
                                    observation={'partial':True},warnings=[str(error)],mcap={'diagnostics':{'no_supported_messages':1}})
                    # Step's pre/post-roll windows overlap. Clip using the matching
                    # DB step boundaries and the recorder's raw sim-clock timestamp.
                    a=item.get('step_start_s');length=item.get('step_duration_s');b=float(a)+float(length) if a is not None and length is not None else None
                    filtered=[]
                    for p in record['telemetry']:
                        if p.get('side')!=item['actor']:continue
                        stamp=p.get('raw_log_t',p['t'])
                        if a is not None and b is not None and not float(a)-1e-6<=stamp<=b+1e-6:continue
                        if a is None or b is None:
                            if p.get('phase')!=item['step'] or p.get('wheel')!=item['wheel']:continue
                        filtered.append({**p,'phase':item['step'],'wheel':item['wheel'],'attempt':str(item['attempt']),
                                         'vehicle':str(item['vehicle']),'run_id':info['run_id'],'recording_id':item['recording_id']})
                    record.update(telemetry=filtered,source_run_id=info['run_id'],source_recording_id=item['recording_id'],source_recording=item,
                                  source_run={'run_no':info['run_no'],'result':info['result'],'complete':info['complete']},
                                  joint_sample_count=sum(bool(p.get('joint_positions_deg') or p.get('q_deg')) for p in filtered),
                                  name=f"실행 {info['run_no']} · {item['actor']} · {item['wheel']}:{item['step']} · 원본 MCAP")
                    record['observation']['partial']=not info['complete']
                    self.store.put('imported',record)
                    with self.lock:job['done']+=1;job['joint_samples']+=record['joint_sample_count']
                except Exception as error:
                    with self.lock:job['errors'].append({'recording_id':item['recording_id'],'reason':str(error)})
                    # Network/auth failures affect the same repository. Stop rather
                    # than retrying a failed connection hundreds of times.
                    break
            with self.lock:job['state']='partial' if job['errors'] else 'loaded';job['run_result']=info['result'];job['complete']=info['complete']
        except Exception as error:
            with self.lock:job['state']='unavailable';job['errors'].append({'reason':str(error)})
        finally:
            with self.lock:value=deepcopy(job)
            self.store.put('joint_source_state',value)
