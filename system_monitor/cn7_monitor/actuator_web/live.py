"""Read-only ROS observations. No ROS import, publishing, simulator control or DB credentials."""
from collections import deque
from copy import deepcopy
from dataclasses import dataclass
import json
import math
import queue
import re
import threading
import time
import uuid
from .joint_data import joint_fields,stamp_seconds

SLOTS=tuple(f'{kind}_{side}' for kind in ('mount','fasten') for side in ('left','right'))
CMD=re.compile(r'^(FL|FR|RL|RR):([a-z_]+)$')
STATE=re.compile(r'^(FL|FR|RL|RR):([a-z_]+):(done|busy|fail)(?::(.*))?$')
SCALARS={'gap_mm':'gap_mm','wheel_gap_mm':'gap_mm','radial_mm':'radial_mm','tilt_deg':'tilt_deg',
         'wheel_tilt_deg':'tilt_deg','force_n':'force_n','f_axial_N':'force_n','jaw_N':'jaw_N',
         'seat_error_mm':'seat_error_mm','axis_error_deg':'axis_error_deg','pattern_error_deg':'pattern_error_deg',
         'nut_drift_mm':'nut_drift_mm'}
ARRAYS={'q_target_deg':6,'dq_target_deg_s':6,'spindle_rpm':5,'spindle_target_rpm':5,
        'turns':5,'required_turns':5,'tool_xyz_mm':3,'target_xyz_mm':3}

def finite(v):
    if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v):raise ValueError('유효한 수치가 필요합니다.')
    return float(v)

def default_config():
    return {'schema_version':1,'stale_s':3.,'window_s':60.,'max_points':10000,'time_tolerance_s':2.,
            'clock_topic':'/clock','station_topic':'/amr/work_station','events_topic':'/wheel_cell/events',
            'slots':{slot:{'base_topic':'/'+slot.replace('_','_robot/',1),
                          'arm_joint_names':[f'joint_{i}' for i in range(1,7)],'spindle_joint_names':[]}
                     for slot in SLOTS}}

def validate_config(raw):
    cfg=deepcopy(raw)
    cfg.setdefault('time_tolerance_s',2.)
    for key in ('clock_topic','station_topic','events_topic'):
        if not isinstance(cfg.get(key),str) or not cfg[key].startswith('/'):raise ValueError(f'{key}: 절대 토픽명을 지정하세요.')
    for key,lo,hi in [('stale_s',.2,60),('window_s',5,600),('max_points',100,50000),('time_tolerance_s',.01,30)]:
        value=finite(cfg.get(key));
        if not lo<=value<=hi:raise ValueError(f'{key}: {lo}~{hi} 범위입니다.')
    if not isinstance(cfg['max_points'],int):raise ValueError('max_points는 정수입니다.')
    bases=[]
    for slot in SLOTS:
        s=cfg['slots'][slot];base=s['base_topic']
        if not isinstance(base,str) or not base.startswith('/') or base.endswith('/'):raise ValueError('base_topic 형식 오류')
        bases.append(base)
        for key,n in [('arm_joint_names',6),('spindle_joint_names',5)]:
            names=s.get(key,[])
            if not isinstance(names,list) or (names and len(names)!=n) or any(not isinstance(x,str) or not x for x in names) or len(set(names))!=len(names):
                raise ValueError(f'{slot}.{key}: 중복 없는 {n}개 이름 또는 빈 배열이 필요합니다.')
    if len(set(bases))!=4:raise ValueError('로봇별 토픽은 서로 달라야 합니다.')
    return cfg

@dataclass
class Subscription:
    topic:str
    message_type:str
    reliability:str='best_effort'
    durability:str='volatile'
    depth:int=100
    configured:bool=True

def subscriptions(cfg):
    out=[Subscription(cfg['clock_topic'],'rosgraph_msgs/msg/Clock'),
         Subscription(cfg['station_topic'],'std_msgs/msg/String'),Subscription(cfg['events_topic'],'std_msgs/msg/String')]
    for spec in cfg['slots'].values():
        for suffix,typ in [('joint_states','sensor_msgs/msg/JointState'),('feedback','std_msgs/msg/String'),
                           ('cmd','std_msgs/msg/String'),('state','std_msgs/msg/String')]:
            out.append(Subscription(spec['base_topic']+'/'+suffix,typ))
    return out

class LiveHub:
    def __init__(self,store,config=None):
        self.store=store;self.config=validate_config(config or default_config());self.lock=threading.RLock()
        self.epoch=uuid.uuid4().hex;self.clock=None;self.identity=None;self.version=0
        self.connection='DISCONNECTED';self.connection_detail='중앙 모니터에서 ROS2를 연결하세요.'
        self.error='';self.rejected=0;self.dropped=0;self.saved=0;self.queue=queue.Queue(maxsize=4000)
        self.upstream_dropped=0
        self.streams={};self.thread=None
        self.topics={s['base_topic']+'/'+suffix:(slot,suffix) for slot,s in self.config['slots'].items()
                     for suffix in ('joint_states','feedback','cmd','state')}
        for slot in SLOTS:self.streams[slot]=self._stream(slot)

    def _stream(self,slot):
        return {'slot':slot,'points':deque(maxlen=self.config['max_points']),'last':None,'last_t':None,
                'job':None,'wheel':None,'phase':'미수신','status':'미수신','pending':None,
                'fields':{},'joint_names':[],'warning':'','count':0,'serial':0,'joint_buffer':[],'clock_segment':0}

    def start(self):
        if self.thread:return
        self.thread=threading.Thread(target=self._pump,name='actuator-observations',daemon=True);self.thread.start()

    def close(self):
        if not self.thread:
            with self.lock:
                for s in self.streams.values():self._checkpoint(s,'관측 종료')
            return
        # A bounded sentinel enqueue; queued observations are processed before shutdown.
        try:self.queue.put(None,timeout=1.)
        except queue.Full:return
        self.thread.join(timeout=4.)
        if not self.thread.is_alive():
            with self.lock:
                for s in self.streams.values():self._checkpoint(s,'관측 종료')

    def submit(self,topic,typ,data,stamp):
        if topic not in self.topics and topic not in (self.config['clock_topic'],self.config['station_topic'],self.config['events_topic']):return
        try:self.queue.put_nowait((topic,typ,data,stamp))
        except queue.Full:self.dropped+=1

    def _pump(self):
        while True:
            item=self.queue.get()
            try:
                if item is None:return
                if isinstance(item,dict):
                    with self.lock:
                        self.new_session(item['reason']);self.clock=None
                    item['event'].set();continue
                self.ingest(*item)
            except Exception as e:
                with self.lock:self.error='수집 오류: '+str(e)[:160];self.rejected+=1
            finally:self.queue.task_done()

    def health(self,state,detail=''):
        with self.lock:
            if state!='CONNECTED' and self.connection=='CONNECTED':
                for s in self.streams.values():self._checkpoint(s,'연결 종료·부분 관측')
            self.connection=state;self.connection_detail=detail

    def reset_ordered(self,reason):
        if not self.thread:
            with self.lock:self.new_session(reason);self.clock=None
            return
        event=threading.Event();self.queue.put({'reason':reason,'event':event},timeout=1.)
        if not event.wait(3.):raise ValueError('수집 큐 정리가 지연됩니다. 잠시 후 다시 연결하세요.')

    def new_session(self,reason):
        for s in self.streams.values():self._checkpoint(s,reason)
        self.epoch=uuid.uuid4().hex;self.streams={slot:self._stream(slot) for slot in SLOTS};self.identity=None
        self.error=reason;self.version+=1

    def ingest(self,topic,typ,data,received=None):
        now=time.monotonic() if received is None else received
        with self.lock:
            try:self._ingest(topic,typ,data,now)
            except (ValueError,TypeError,KeyError,IndexError,OverflowError) as e:
                self.rejected+=1;self.error=f'{topic}: {str(e)[:180]}'

    def _ingest(self,topic,typ,data,now):
        if topic==self.config['clock_topic']:
            if typ!='rosgraph_msgs/msg/Clock':raise ValueError('Clock 타입이 다릅니다.')
            t=finite(data['clock']['sec'])+finite(data['clock']['nanosec'])*1e-9
            if self.clock is not None and t<self.clock-1e-6:self.new_session('시뮬레이션 시각 역행으로 관측 세션을 분리했습니다.')
            self.clock=t;return
        if topic in (self.config['station_topic'],self.config['events_topic']):
            if typ!='std_msgs/msg/String':raise ValueError('String 타입이 다릅니다.')
            raw=json.loads(data['data'],parse_constant=lambda x:(_ for _ in ()).throw(ValueError('유효하지 않은 숫자')))
            if not isinstance(raw,dict):return
            if topic==self.config['station_topic']:
                if any(raw.get(k) in (None,'') for k in ('amr','order','cycle')):return
                identity=tuple(str(raw[k]) for k in ('amr','order','cycle'))
                if self.identity is not None and identity!=self.identity:self.new_session('차량 공정 식별자가 바뀌어 세션을 분리했습니다.')
                self.identity=identity;return
            self._event(raw,now);return
        if topic not in self.topics:return
        slot,suffix=self.topics[topic];s=self.streams[slot]
        expected='sensor_msgs/msg/JointState' if suffix=='joint_states' else 'std_msgs/msg/String'
        if typ!=expected:raise ValueError('토픽 메시지 타입이 다릅니다.')
        if suffix in ('cmd','state'):
            self._command(s,suffix,data['data'],now);return
        if suffix=='joint_states':
            stamp=data.get('header',{}).get('stamp')
            if not isinstance(stamp,dict):raise ValueError('JointState header.stamp가 없습니다.')
            t=stamp_seconds(stamp)
            if self.clock is not None and abs(t-self.clock)>finite(self.config.get('time_tolerance_s',2.)):
                raise ValueError('JointState.header.stamp와 /clock의 시간 기준이 다릅니다.')
            names=data.get('name',[])
            if not isinstance(names,list):raise ValueError('잘못된 관절 이름 배열입니다.')
            s['joint_names']=names
            spec=self.config['slots'][slot];p={'t':t,'source':topic,'phase':s['phase'],'wheel':s['wheel'] or '?','side':slot}
            arm=spec['arm_joint_names'];missing=[n for n in arm if n not in names]
            s['warning']='관절 이름 설정 확인: '+', '.join(missing) if missing else ''
            normalized,missing=joint_fields(names,data,arm)
            s['warning']='관절 이름 설정 확인: '+', '.join(missing) if missing else ''
            p.update(normalized);p['header_t']=t;p['time_basis']='simulation_header';p['stream_segment']=str(s['clock_segment'])
            spindle=spec['spindle_joint_names'];velocity=data.get('velocity',[])
            if spindle and all(n in names for n in spindle) and len(velocity)==len(names):
                p['spindle_rpm']=[finite(velocity[names.index(n)])*60/(2*math.pi) for n in spindle]
            self._point(s,p,now);return
        raw=json.loads(data['data'],parse_constant=lambda x:(_ for _ in ()).throw(ValueError('유효하지 않은 숫자')))
        if not isinstance(raw,dict):raise ValueError('피드백은 JSON 객체여야 합니다.')
        if raw.get('slot') not in (None,slot):raise ValueError('피드백 slot과 수신 토픽이 다릅니다.')
        t=finite(raw['t']);job=raw.get('job');ctrl=raw.get('ctrl') or {}
        if self.clock is not None and abs(t-self.clock)>finite(self.config.get('time_tolerance_s',2.)):
            raise ValueError('feedback.t와 /clock의 시간 기준이 다릅니다.')
        if not isinstance(ctrl,dict):raise ValueError('ctrl은 객체여야 합니다.')
        # Feedback job changes may restore observation context, but cannot create a command/ack pair.
        if isinstance(job,str) and CMD.fullmatch(job):
            wheel=job.split(':',1)[0]
            if (wheel in ('FL','RL')) != slot.endswith('left'):raise ValueError('피드백 바퀴와 로봇 좌우가 다릅니다.')
            if s['pending'] and s['pending']['job']!=job:
                s['warning']='현재 명령과 다른 피드백 job은 연결하지 않았습니다.';return
            if s['job']!=job:s['fields']={}
            s['job']=job;s['wheel'],s['phase']=job.split(':',1)
        s['status']=str(ctrl.get('state',('작업 중' if raw.get('busy') else '대기')))[:80]
        p={'t':t,'source':topic,'phase':s['phase'],'wheel':s['wheel'] or '?','side':slot}
        self._metrics(p,raw);self._metrics(p,ctrl)
        self._point(s,p,now)

    def _metrics(self,p,raw):
        for source,dest in SCALARS.items():
            if source in raw and raw[source] is not None:p[dest]=finite(raw[source])
        for k,n in ARRAYS.items():
            if raw.get(k) is not None:
                values=raw[k]
                if not isinstance(values,list) or len(values)!=n:raise ValueError(f'{k} 길이는 {n}입니다.')
                p[k]=[finite(x) for x in values]

    def _event(self,raw,now):
        side={'left':'left','right':'right','L':'left','R':'right'}.get(raw.get('side'))
        wheel=raw.get('wheel');kind=raw.get('kind',raw.get('robot'))
        if kind not in ('mount','fasten'):
            # Existing MountSide.event has these explicit fields, unlike generic cell events.
            if side and wheel in ('FL','FR','RL','RR') and isinstance(raw.get('event'),str):kind='mount'
            else:return
        if not side or wheel not in ('FL','FR','RL','RR'):return
        s=self.streams[kind+'_'+side]
        if s['wheel'] and s['wheel']!=wheel:return
        if not s['wheel']:s['wheel']=wheel;s['phase']='이벤트 관측'
        p={'t':finite(raw['t']),'side':s['slot'],'wheel':wheel,'phase':str(raw.get('event','event'))[:100],
           'source':self.config['events_topic']}
        self._metrics(p,raw);self._point(s,p,now)

    def _point(self,s,p,now):
        # Per-topic time must not move backwards; independent sources may be interleaved.
        source=p['source'];last=s.setdefault('source_t',{}).get(source)
        if last is not None and p['t']<last-1e-6:
            self._checkpoint(s,'토픽 시각 역행·구간 분리');s['clock_segment']+=1
            p['stream_segment']=str(s['clock_segment']);s['warning']='토픽 시각이 역행해 이동 구간을 분리했습니다.'
        s['source_t'][source]=p['t'];s['serial']+=1;p['_seq']=s['serial']
        s['points'].append(p);s['last']=now;s['last_t']=p['t'];s['count']+=1
        if p.get('q_deg') or p.get('joint_positions_deg') or p.get('joint_efforts') or p.get('raw_joint_names'):
            s['joint_buffer'].append({k:v for k,v in p.items() if k!='_seq'})
            if len(s['joint_buffer'])>=min(250,max(10,self.config['max_points']//2)):self._checkpoint(s,'연속 관절 기록')
        for k,v in p.items():
            if k in SCALARS.values() or k in ARRAYS or k in ('q_deg','dq_deg_s','joint_torque_nm'):
                s['fields'][k]={'value':v,'t':p['t'],'received':now,'source':source,'wheel':p['wheel']}
        self.version+=1

    def _checkpoint(self,s,reason):
        if not s['joint_buffer']:return
        points=list(s['joint_buffer'])
        self.store.put('imported',dict(name='ROS2 관절 원본 · '+s['slot'],robot=s['slot'].split('_')[0],
                       source_format='ros2-joint-chunk',source_session_id=self.epoch,telemetry=points,phases=[],metrics={},parameters={},
                       joint_sample_count=len(points),outcome='부분 관측 · '+reason,
                       observation={'epoch':self.epoch,'identity':self.identity,'joint_chunk':True,'partial':True,
                                    'command_seen':bool(s['job']),'run_id_source':'local_observation_epoch_not_central_uuid'}))
        s['joint_buffer'].clear()

    def _command(self,s,kind,text,now):
        if not isinstance(text,str):raise ValueError('명령과 응답은 문자열입니다.')
        if kind=='cmd':
            match=CMD.fullmatch(text)
            if not match:return
            wheel,step=match.groups()
            if (wheel in ('FL','RL')) != s['slot'].endswith('left'):raise ValueError('바퀴와 로봇 좌우가 다릅니다.')
            if s['job']!=text:s['fields']={}
            s['wheel']=wheel;s['phase']=step;s['job']=text;s['status']='명령 관측'
            s['pending']={'job':text,'seq':s['serial'],'t':self.clock,'received':now}
            self.version+=1;return
        match=STATE.fullmatch(text)
        if not match:return
        wheel,step,status,reason=match.groups();job=f'{wheel}:{step}'
        pending=s['pending']
        if not pending or pending['job']!=job:return
        s['status']=status+(':'+reason if reason else '')
        if status=='busy':return
        points=[{k:v for k,v in p.items() if k!='_seq'} for p in s['points'] if p['_seq']>pending['seq'] and p['wheel']==wheel]
        # Only same-source time series are combined as observed points; no generated targets or settings.
        points.sort(key=lambda p:p['t'])
        record={'name':f"ROS {s['slot']} {job} {status}",'robot':s['slot'].split('_')[0],
                'telemetry':points,'metrics':{},'phases':[],'outcome':s['status'],
                'scope':f'ROS 단계 관측 {job} {s["slot"]}','tool':None,'condition':None,'seed':None,'commit':None,
                'parameters':{},'warnings':[],'observation':{'epoch':self.epoch,'identity':self.identity,
                'command_seen':True,'response_seen':True,'partial':True,'limit':'접속 이후 관측 범위이며 적용 설정과 전체 실행은 확인되지 않음'}}
        if points:record['metrics']['observed_span_s']=max(p['t'] for p in points)-min(p['t'] for p in points)
        for key in ('seat_error_mm','axis_error_deg','pattern_error_deg','nut_drift_mm'):
            values=[p[key] for p in points if key in p]
            if values:record['metrics'][key]=values[-1]
        record['observation']['metric_semantics']='대응 응답 전 마지막으로 관측한 값이며 별도 최종 검사값을 만들지 않음'
        if self.clock is not None and pending['t'] is not None and self.clock>=pending['t']:
            record['phases']=[{'name':step,'start':pending['t'],'end':self.clock,'duration':self.clock-pending['t'],'side':s['slot'],'wheel':wheel}]
        if not points:record['warnings'].append('summary_only')
        if not any(any(k.startswith(('q_target','dq_target','spindle_target','target_xyz')) for k in p) for p in points):record['warnings'].append('no_targets')
        self.store.put('imported',record);self.saved+=1;s['pending']=None;self.version+=1

    def snapshot(self,slot=None):
        now=time.monotonic()
        with self.lock:
            slot=slot if slot in SLOTS else 'fasten_left';selected=self.streams[slot]
            def info(s):
                age=now-s['last'] if s['last'] is not None else None
                return {'slot':s['slot'],'job':s['job'],'wheel':s['wheel'],'phase':s['phase'],'status':s['status'],
                        'age_s':age,'stale':age is None or age>self.config['stale_s'] or self.connection!='CONNECTED',
                        'count':s['count'],'warning':s['warning'],'joint_names':s['joint_names'],
                        'fields':{k:{**{a:b for a,b in v.items() if a!='received'},'age_s':now-v['received'],
                                     'stale':now-v['received']>self.config['stale_s'] or self.connection!='CONNECTED'} for k,v in s['fields'].items()}}
            points=list(selected['points']);last=max((p['t'] for p in points),default=0.)
            points=[{k:v for k,v in p.items() if k!='_seq'} for p in points if p['t']>=last-self.config['window_s'] and p['wheel']==(selected['wheel'] or '?')]
            points.sort(key=lambda p:p['t'])
            return {'available':True,'connection':self.connection,'detail':self.connection_detail,'epoch':self.epoch,
                    'version':self.version,'saved':self.saved,'dropped':self.dropped+self.upstream_dropped,'rejected':self.rejected,'error':self.error,
                    'window_s':self.config['window_s'],'identity':self.identity,'streams':[info(s) for s in self.streams.values()],
                    'selected':info(selected),'points':points,'queue_size':self.queue.qsize()}
