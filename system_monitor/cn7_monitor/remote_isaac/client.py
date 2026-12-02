"""SSH-only remote experiments and local real-log analysis. No simulator import."""
import base64
from copy import deepcopy
import hashlib
import io
import json
import math
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import tempfile
import threading
import time
import uuid
from ..actuator_web.mcap_import import import_mcap
from ..actuator_web.live import default_config

BOOTSTRAP='import sys,json; p=json.load(sys.stdin); exec(compile(p["agent"],"<cn7 approved agent>","exec"),{"__name__":"__main__","REQUEST":p["request"],"ADAPTER_SOURCE":p["adapter"]})'
DEFAULT={'host':'','user':'','port':22,'repo':'','isaac_dir':''}
PROVENANCE={'repository_commit':'02b5e31ee6beb4dac192b522d026707d2d00ada6','documented_isaac_host':'10.10.0.2',
            'host_verified':False,'documented_version':'Isaac Sim 5.1 계열 · 원격 설치 버전 미확인',
            'repo_candidate':'~/project/cn7-map (collector 문서의 예시, Isaac PC 경로는 미확인)',
            'isaac_candidate':'ISAAC_SIM 또는 ~/isaacsim (기존 run.sh 검색 규칙)',
            'domain_id':101,'domain_note':'저장소 기본값 102·일부 모니터/collector 177과 다름. 사용자 지정 101로 실험용 그래프만 빌드.'}


def config(value):
    if not isinstance(value,dict):raise ValueError('접속 설정은 객체여야 합니다.')
    out={**DEFAULT,**{k:value[k] for k in DEFAULT if k in value}}
    for k in ('host','user','repo','isaac_dir'):
        if not isinstance(out[k],str) or len(out[k])>500 or any(ord(c)<32 for c in out[k]):raise ValueError('잘못된 접속 설정입니다.')
        out[k]=out[k].strip()
    if out['host'] and not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9._:-]*',out['host']):raise ValueError('SSH Host 이름 또는 IP만 입력하세요.')
    if out['user'] and not re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_.-]*',out['user']):raise ValueError('SSH 계정 이름을 확인하세요.')
    if isinstance(out['port'],bool):raise ValueError('포트를 확인하세요.')
    if isinstance(out['port'],float) and not out['port'].is_integer():raise ValueError('포트는 정수여야 합니다.')
    out['port']=int(out['port'])
    if not 1<=out['port']<=65535:raise ValueError('포트는 1~65535입니다.')
    return out


class Transport:
    def __init__(self):self.lock=threading.Lock();self.processes=set()
    def call(self,cfg,request,receive):
        cfg=config(cfg)
        if not cfg['host']:raise ValueError('SSH 접속 이름 또는 IP를 먼저 입력하세요. 문서상의 IP는 확인되지 않은 후보입니다.')
        executable=shutil.which('ssh')
        if not executable:raise ValueError('이 컴퓨터에 OpenSSH 클라이언트가 없습니다.')
        peer=(cfg['user']+'@' if cfg['user'] else '')+cfg['host']
        args=[executable,'-T','-p',str(cfg['port']),'-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
              '-o','ConnectTimeout=5','-o','ServerAliveInterval=5','-o','ServerAliveCountMax=3',peer,
              'python3 -c '+shlex.quote(BOOTSTRAP)]
        here=Path(__file__).parent
        body=json.dumps({'agent':(here/'agent.py').read_text(encoding='utf-8'),'adapter':(here/'adapter.py').read_text(encoding='utf-8'),
                         'request':{**request,'config':cfg}},ensure_ascii=False).encode()
        options={'creationflags':getattr(subprocess,'CREATE_NO_WINDOW',0)}
        with tempfile.TemporaryFile() as errors:
            proc=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=errors,**options)
            with self.lock:self.processes.add(proc)
            deadline={'probe':30,'inspect':600,'run':2500,'artifact':180,'cancel':30}.get(request.get('action'),30)
            expired=threading.Event()
            def timeout():
                if proc.poll() is None:expired.set();proc.kill()
            timer=threading.Timer(deadline,timeout);timer.daemon=True;timer.start()
            try:
                proc.stdin.write(body);proc.stdin.close()
                for line in proc.stdout:
                    if len(line)>180*1024*1024:raise ValueError('원격 응답이 너무 큽니다.')
                    try:result=json.loads(line)
                    except ValueError:continue
                    if isinstance(result,dict):receive(result)
                code=proc.wait(timeout=10)
                if expired.is_set():raise RuntimeError(f'원격 {request.get("action")} 응답이 {deadline}초 안에 완료되지 않았습니다.')
                if code:
                    errors.seek(0);detail=errors.read(4000).decode('utf-8',errors='replace').strip()
                    raise RuntimeError('SSH 또는 원격 실험 실패'+(': '+detail if detail else '. 원격 상태 메시지를 확인하세요.'))
            finally:
                timer.cancel()
                if proc.poll() is None:proc.kill();proc.wait(timeout=5)
                with self.lock:self.processes.discard(proc)
    def close(self):
        with self.lock:
            for proc in self.processes:
                if proc.poll() is None:proc.kill()


class RemoteExperiments:
    def __init__(self,store,path,collection_config=None,transport=None):
        self.store=store;self.path=Path(path);self.collection_config=collection_config or default_config()
        self.transport=transport or Transport();self.lock=threading.RLock();self.tasks={};self.active=None;self.profile=None;self.environment=None
        self.config_error=None
        try:self.settings=config(json.loads(self.path.read_text(encoding='utf-8-sig'))) if self.path.exists() else dict(DEFAULT)
        except (ValueError,OSError,TypeError) as error:
            self.settings=dict(DEFAULT);self.config_error='원격 설정 파일을 읽지 못했습니다. 접속 설정을 다시 저장하세요: '+str(error)
    def configure(self,value):
        cfg=config(value)
        with self.lock:
            if self.active:raise ValueError('진행 중인 작업을 마친 뒤 접속 설정을 변경하세요.')
            self.path.parent.mkdir(parents=True,exist_ok=True);tmp=self.path.with_suffix('.tmp')
            tmp.write_text(json.dumps(cfg,ensure_ascii=False,indent=2),encoding='utf-8');tmp.replace(self.path)
            self.settings=cfg;self.profile=None;self.environment=None;self.config_error=None
        return self.snapshot()
    def snapshot(self,include_records=True):
        with self.lock:
            history=[dict(id=r['id'],name=r['name'],robot=r.get('robot'),metadata=r.get('remote_experiment')) for r in self.store.list() if r['kind']=='imported'][:100] if include_records else None
            return deepcopy(dict(config=self.settings,config_error=self.config_error,provenance=PROVENANCE,environment=self.environment,profile=self.profile,
                                 active=self.active,tasks=list(self.tasks.values())[-10:],records=history,
                                 collection_joint_names={s:v['arm_joint_names'] for s,v in self.collection_config['slots'].items()}))
    def start(self,payload):
        action=payload.get('action')
        if action not in ('probe','inspect','run'):raise ValueError('지원하는 원격 작업이 아닙니다.')
        with self.lock:
            if self.active:raise ValueError('원격 작업은 하나씩 실행합니다.')
            cfg=config(self.settings)
            if not cfg['host']:raise ValueError('SSH 접속 설정을 먼저 저장하세요.')
            robot=payload.get('robot');seed=payload.get('seed',42)
            if action!='probe':
                if robot not in default_config()['slots']:raise ValueError('장착·체결 로봇을 선택하세요.')
                if isinstance(seed,bool) or not isinstance(seed,int) or not 0<=seed<2**31:raise ValueError('시드는 0~2^31−1 정수입니다.')
                if payload.get('idle_confirmed') is not True:raise ValueError('기존 공정 종료를 확인하세요.')
            req={'action':action,'robot':robot,'seed':seed,'idle_confirmed':payload.get('idle_confirmed') is True,'job_id':uuid.uuid4().hex,'t_max':400}
            if action=='run':
                if not self.profile or self.profile['robot']!=robot or self.profile['seed']!=seed:raise ValueError('같은 로봇·시드로 실제 설정을 먼저 조회하세요.')
                req['expected_fingerprint']=self.profile['fingerprint']
                change=payload.get('change')
                if change:
                    if not isinstance(change,dict):raise ValueError('한 관절의 한 파라미터만 변경하세요.')
                    joint=next((j for j in self.profile['joints'] if j['name']==change.get('joint')),None)
                    param=next((p for p in joint['parameters'] if p['name']==change.get('parameter') and p['writable']),None) if joint else None
                    if not param:raise ValueError('실제 조회에서 변경 가능하다고 확인되지 않은 항목입니다.')
                    if isinstance(change.get('value'),bool):raise ValueError('변경값을 확인하세요.')
                    value=float(change['value'])
                    if not math.isfinite(value) or value<0:raise ValueError('변경값은 유한한 0 이상의 수입니다.')
                    baselines=[r for r in self.store.list() if r.get('kind')=='imported' and
                               (r.get('remote_experiment') or {}).get('manifest',{}).get('fingerprint')==self.profile['fingerprint'] and
                               (r.get('remote_experiment') or {}).get('manifest',{}).get('applied') is None]
                    if not baselines:raise ValueError('같은 조건의 기준 실험과 실제 로그를 먼저 확보하세요.')
                    req['change']={'joint':joint['name'],'parameter':param['name'],'value':value}
            task={'id':req['job_id'],'action':action,'robot':robot,'seed':seed,'state':'connecting','detail':'SSH 연결 및 실제 실행 환경 확인 중','started_at':time.time()}
            self.tasks[task['id']]=task;self.active=task['id']
        threading.Thread(target=self._work,args=(cfg,req),name='remote-isaac-experiment',daemon=True).start()
        return {'task_id':task['id']}
    def _work(self,cfg,req):
        task=self.tasks[req['job_id']];final={}
        def receive(value):
            final.update(value)
            with self.lock:
                for k in ('state','detail','wall_elapsed_s','error'):
                    if k in value:task[k]=value[k]
                if value.get('environment'):self.environment=value['environment']
                if value.get('manifest'):task['manifest']=value['manifest']
        try:
            self.transport.call(cfg,req,receive)
            if final.get('state') not in ('completed','environment_checked'):raise RuntimeError(final.get('error','원격 작업의 완료 응답이 없습니다.'))
            if final.get('outcome'):
                outcome=final['outcome']
                with self.lock:task['outcome']=outcome
                if req['action']=='inspect':
                    with self.lock:self.profile=outcome['manifest'];self.environment=outcome['environment']
                else:
                    with self.lock:task['state']='importing';task['detail']='실제 ROS2 MCAP 회수·분석 중'
                    ids=[]
                    for artifact in outcome['artifacts']:
                        answer={};self.transport.call(cfg,{'action':'artifact','job_id':req['job_id'],'name':artifact['name']},answer.update)
                        raw=base64.b64decode(answer['content_b64'],validate=True)
                        if hashlib.sha256(raw).hexdigest()!=artifact['sha256']:raise RuntimeError('회수한 MCAP의 해시가 다릅니다.')
                        name=artifact['name']
                        if not isinstance(name,str) or Path(name).name!=name or Path(name).suffix!='.mcap':raise RuntimeError('원격 MCAP 파일 이름이 잘못되었습니다.')
                        cache=self.path.parent/'remote_experiment_data'/req['job_id'];cache.mkdir(parents=True,exist_ok=True)
                        (cache/name).write_bytes(raw)
                        (cache/'outcome.json').write_text(json.dumps(outcome,ensure_ascii=False,allow_nan=False),encoding='utf-8')
                        cc=deepcopy(self.collection_config);cc['slots'][req['robot']]['arm_joint_names']=[j['name'] for j in outcome['manifest']['joints']]
                        record=import_mcap(io.BytesIO(raw),{'robot':req['robot'].split('_')[0],'filename':artifact['name'],'scope':'원격 기존 셀 실험','commit':outcome['environment']['project_commit']},cc)
                        record['name']=('변경' if req.get('change') else '기준')+' 실험 · '+req['robot']+' · '+time.strftime('%m-%d %H:%M')
                        record['remote_experiment']={'id':req['job_id'],'manifest':outcome['manifest'],'result':outcome['result'],
                                                     'domain_id':101,'seed':req['seed'],'source_sha256':artifact['sha256'],
                                                     'local_mcap':str(Path(req['job_id'])/name),'original_layers_unchanged':outcome['original_layers_unchanged']}
                        ids.append(self.store.put('imported',record)['id'])
                    with self.lock:task['record_ids']=ids
                with self.lock:task['state']='completed'
            with self.lock:persisted=deepcopy(task)
            self.store.put('remote_experiment',{'name':'원격 '+req['action'],'task':persisted})
        except Exception as error:
            with self.lock:
                task['state']='cancelled' if task.get('cancel_requested') else 'failed'
                task['error']=final.get('error') or str(error)
                if req['action'] in ('probe','inspect'):self.environment=None;self.profile=None
        finally:
            with self.lock:self.active=None;task['finished_at']=time.time()
    def cancel(self):
        with self.lock:
            if not self.active:raise ValueError('진행 중인 실험이 없습니다.')
            task=self.tasks[self.active]
            if task['state'] not in ('initializing','running','inspecting'):raise ValueError('초기화·실행 중인 Isaac 작업만 중단할 수 있습니다.')
            task['cancel_requested']=True;cfg=dict(self.settings);job=task['id']
        def send():
            try:self.transport.call(cfg,{'action':'cancel','job_id':job},lambda _:None)
            except Exception as error:
                with self.lock:task['cancel_error']=str(error)
        threading.Thread(target=send,daemon=True).start();return {'cancel_requested':True}
    def close(self):self.transport.close()


def analysis(store,payload):
    a,b=payload.get('before'),payload.get('after')
    if not a or not b or a==b:raise ValueError('서로 다른 두 실제 기록을 선택하세요.')
    left,right=store.get(a),store.get(b)
    if any(r.get('kind')!='imported' for r in (left,right)):raise ValueError('실측 기록을 선택하세요.')
    robot=payload.get('robot');joint=payload.get('joint')
    if robot not in default_config()['slots'] or joint not in [f'joint_{i}' for i in range(1,7)]:raise ValueError('확인된 로봇과 팔 관절을 선택하세요.')
    data=[]
    for record in (left,right):
        manifest=(record.get('remote_experiment') or {}).get('manifest',{})
        order=[j['name'] for j in manifest.get('joints',[])] or default_config()['slots'][robot]['arm_joint_names']
        if joint not in order:raise ValueError('기록에 해당 관절 이름이 없습니다.')
        idx=order.index(joint);points=[]
        for p in record.get('telemetry',[]):
            actor=p.get('side','')
            if actor in ('left','right'):actor=record.get('robot','')+'_'+actor
            if actor!=robot:continue
            if not any(k in p for k in ('q_deg','dq_deg_s','joint_torque_nm')):continue
            row={'t':float(p['t'])}
            for key in ('q_deg','dq_deg_s','joint_torque_nm'):
                if isinstance(p.get(key),list) and len(p[key])==6:
                    destination='derived_velocity_deg_s' if key=='dq_deg_s' and p.get('velocity_source') else key
                    row[destination]=float(p[key][idx])
            points.append(row)
        points.sort(key=lambda p:p['t']);origin=points[0]['t'] if points else 0
        for p in points:p['t']-=origin
        previous=None
        for p in points:
            if 'dq_deg_s' in p:
                if previous and 0<p['t']-previous['t']<=.25:p['accel_deg_s2']=(p['dq_deg_s']-previous['dq_deg_s'])/(p['t']-previous['t'])
                previous=p
        if len(points)>50000:raise ValueError('시점이 너무 많습니다. 단계별 기록으로 나눠 비교하세요.')
        velocity=[p['dq_deg_s'] for p in points if 'dq_deg_s' in p]
        spans=[(q['t']-p['t'],(abs(p['dq_deg_s'])+abs(q['dq_deg_s']))/2) for p,q in zip(points,points[1:]) if 'dq_deg_s' in p and 'dq_deg_s' in q and 0<q['t']-p['t']<=.25]
        span=sum(dt for dt,_ in spans)
        metrics={'observed_s':points[-1]['t'] if points else None,
                 'max_abs_velocity_deg_s':max(map(abs,velocity)) if velocity else None,
                 'mean_abs_velocity_deg_s':sum(dt*v for dt,v in spans)/span if span else None}
        data.append({'name':record['name'],'points':points,'metrics':metrics,'metadata':record.get('remote_experiment')})
    metrics=[]
    for key,label,unit in [('observed_s','관측 구간 길이','초'),('max_abs_velocity_deg_s','최대 절대 관절 속도','°/초'),('mean_abs_velocity_deg_s','시간 가중 평균 절대 속도','°/초')]:
        av,bv=data[0]['metrics'][key],data[1]['metrics'][key]
        metrics.append(dict(name=label,unit=unit,before=av,after=bv,delta=bv-av if av is not None and bv is not None else None,
                            percent=(bv-av)/av*100 if av is not None and bv is not None and av!=0 else None))
    met=[d['metadata'] or {} for d in data];man=[m.get('manifest',{}) for m in met]
    same=bool(man[0].get('fingerprint') and man[0].get('fingerprint')==man[1].get('fingerprint'))
    return {'series':data,'metrics':metrics,'same_initial_fingerprint':same,
            'notes':['목표값이 없어 추종 오차·오버슈트·정착 시간은 계산하지 않습니다.',
                     '각 기록의 첫 관측 시각을 상대 시간 0으로 맞춥니다. 같은 물리 사건의 완전한 동기화를 뜻하지 않습니다.',
                     '원본 시점을 사용하며 긴 공백은 그래프에서 연결하지 않습니다. 각도 차로 계산한 속도는 실측 속도와 분리합니다. Effort는 실제 물리적 의미를 확인하기 전 토크·에너지로 단정하지 않습니다.',
                     '관측 구간 길이는 전체 공정 시간이 아닙니다. 값의 증감만으로 개선·악화를 판정하지 않습니다.',
                     '기준 조건 확인됨' if same else '초기 조건·모델·코드·시드가 같은 실험인지 확인되지 않았습니다. 단일 변수 효과로 단정하지 마세요.']}
