"""Read-only load statistics of observed JointState.effort; no inverse dynamics.

Effort semantics are intentionally unverified for the current 5.1 publisher.
A drive maxForce is NOT a validated denominator for a solver/generalized effort.
"""
from collections import Counter,defaultdict
from copy import deepcopy
import math
from statistics import mean,median
import threading
import uuid
from .joint_analysis import numeric,percentile,sample_values,analyze as angle_analyze
from .joint_timing import records,choices,db_choices
from .live import default_config
from .timing import ACTORS,ACTOR_NAMES

METRICS=('max_abs','mean_abs','rms','p95_abs','time_mean_abs','time_rms')
STATUS={'missing':'Effort 필드가 기록되지 않음','empty':'Effort 배열이 비어 있음','invalid_length':'관절 이름과 Effort 배열 길이가 다름',
        'unidentified':'Effort의 관절 이름을 식별하지 못함','invalid_timestamp':'유효한 Timestamp가 없음',
        'unknown_robot':'로봇 식별 실패','invalid_value':'유효하지 않은 Effort 값','unknown_joint':'설정된 팔 관절 이름과 불일치',
        'duplicate':'중복 원본 표본 제거','time_reset':'시각 역행을 별도 구간으로 분리',
        'all_zero':'기록된 Effort가 모두 0 · 초기값/미지원 여부 미확인'}


def finite_or_none(value):
    try:return numeric(value)
    except (TypeError,ValueError,OverflowError):return None

def load_choices(store,url=None,config=None):
    result=db_choices(store,url) if url is not None else choices(store)
    listed=store.list()
    for c in result:
        data=collect(records(store,c['id'],listed),config)
        c['effort_samples']=sum(len(ps) for ps in data['rows'].values())
        c['effort_diagnostics']=data['diagnostics']
        if c['effort_samples']:c['coverage']=f"실제 Effort {c['effort_samples']}개 · 의미/단위 미확인"
        elif data['joint_messages']:c['coverage']='관절 기록 있음 · 유효 Effort 없음 · '+', '.join(STATUS[k] for k in data['diagnostics'] if k in STATUS)
    return result


def collect(items,config=None):
    cfg=config or default_config();rows=defaultdict(list);diag=Counter();seen=set();partial=False;barriers=Counter();joint_messages=0
    for index,item in enumerate(items):
        previous_times={}
        partial|=bool(item.get('observation',{}).get('partial') or item.get('source_run',{}).get('complete') is False or item.get('source_run',{}).get('result')=='aborted')
        source=str(item.get('source_run_id') or item.get('source_session_id') or item.get('id') or index)
        for p in item.get('telemetry',[]):
            if not isinstance(p,dict):continue
            is_joint=any(k in p for k in ('q_deg','joint_positions_deg','joint_efforts','joint_torque_nm','raw_joint_names','effort_status'))
            if not is_joint:continue
            joint_messages+=1;actor,pos,vel=sample_values(p,item,cfg)
            if actor not in ACTORS:diag['unknown_robot']+=1;continue
            expected=cfg['slots'][actor]['arm_joint_names'];names=p.get('joint_names') or expected
            values=p.get('joint_efforts')
            if not isinstance(values,dict):
                values={};array=p.get('joint_torque_nm')
                if isinstance(array,list):
                    if len(array)==len(names):values=dict(zip(names,array))
                    else:diag['invalid_length']+=1
            if not values:
                diag[p.get('effort_status') if p.get('effort_status') in STATUS else 'missing']+=1
                # Missing Effort is a boundary; preserve no-data rather than
                # connecting the samples surrounding this message.
                barriers[(source,actor)]+=1
                continue
            t=finite_or_none(p.get('t'))
            if t is None:diag['invalid_timestamp']+=1;barriers[(source,actor)]+=1;continue
            if actor in previous_times and t<previous_times[actor]:
                barriers[(source,actor)]+=1;diag['time_reset']+=1
            previous_times[actor]=t
            basis=str(p.get('time_basis','provided_simulation'))
            basis='recording_clock_unknown' if basis=='recording_clock_unknown' else 'simulation'
            context=(str(p.get('phase') or '미확인'),str(p.get('wheel') or '?'),str(p.get('vehicle','?')),str(p.get('attempt','?')),basis)
            epoch=str(p.get('clock_epoch',item.get('observation',{}).get('epoch','0')))
            origin=str(p.get('source') or 'imported_joint_record')
            segment=(str(p.get('stream_segment','0')),barriers[(source,actor)])
            for name,value in values.items():
                if name not in expected:diag['unknown_joint']+=1;continue
                effort=finite_or_none(value)
                if effort is None or abs(effort)>1e100:diag['invalid_value']+=1;barriers[(source,actor)]+=1;continue
                signature=(source,actor,name,epoch,context,t,effort,origin,segment)
                if signature in seen:diag['duplicate']+=1;continue
                seen.add(signature)
                rows[(actor,name)].append(dict(t=t,e=effort,q=finite_or_none(pos.get(name)),v=finite_or_none(vel.get(name)),
                    phase=context[0],wheel=context[1],vehicle=context[2],attempt=context[3],time_basis=basis,
                    source=source,epoch=epoch,origin=origin,segment=segment,
                    quantity='unverified_joint_effort',unit='unverified',declared_quantity=p.get('effort_quantity'),declared_unit=p.get('effort_unit')))
                if len(seen)>300000:raise ValueError('관절 부하 표본이 300,000개를 초과합니다. 실행·공정 단위로 나눠 가져오세요.')
    return dict(rows=rows,diagnostics=dict(diag),joint_messages=joint_messages,partial=partial,
                warnings=[STATUS[k]+f' ({v}건)' for k,v in diag.items() if k in STATUS])


def split_lines(points,gap=None):
    streams=defaultdict(list)
    for p in points:
        # Source/epoch/context changes are never interpolated across.
        key=(p['source'],p['epoch'],p['origin'],p['segment'],p['phase'],p['wheel'],p['vehicle'],p['attempt'],p['time_basis'])
        streams[key].append(p)
    all_ds=[]
    for ps in streams.values():
        ps.sort(key=lambda p:p['t']);all_ds.extend(b['t']-a['t'] for a,b in zip(ps,ps[1:]) if b['t']>a['t'])
    limit=gap if gap is not None else 3*median(all_ds) if len(all_ds)>=3 else None
    lines=[];breaks=0
    for ps in streams.values():
        line=[]
        for p in ps:
            if line and (limit is None or not 0<p['t']-line[-1]['t']<=limit):
                lines.append(line);line=[];breaks+=1
            line.append(p)
        if line:lines.append(line)
    return lines,dict(median_s=median(all_ds) if all_ds else None,p95_s=percentile(all_ds,.95),max_s=max(all_ds) if all_ds else None,
                     max_gap_s=limit,breaks=breaks,interval_count=len(all_ds))


def statistics(points,gap=None):
    ps=list(points);lines,sampling=split_lines(ps,gap);abses=[abs(p['e']) for p in ps]
    peak=max(ps,key=lambda p:abs(p['e'])) if ps else None;area=squares=duration=0.
    for line in lines:
        for a,b in zip(line,line[1:]):
            dt=b['t']-a['t'];x,y=a['e'],b['e'];duration+=dt
            # Exact integral of |linear effort|, including a zero crossing.
            area+=dt*((abs(x)+abs(y))/2 if x*y>=0 else (x*x+y*y)/(2*(abs(x)+abs(y))))
            squares+=dt*(x*x+x*y+y*y)/3
    result=dict(samples=len(ps),max_abs=max(abses) if abses else None,mean_abs=mean(abses) if abses else None,
                rms=math.sqrt(mean(x*x for x in abses)) if abses else None,p95_abs=percentile(abses,.95),
                time_mean_abs=area/duration if duration>0 else None,time_rms=math.sqrt(max(0,squares/duration)) if duration>0 else None,
                observed_s=duration if duration>0 else None,start_s=min((p['t'] for p in ps),default=None),end_s=max((p['t'] for p in ps),default=None),
                peak=peak,all_zero=bool(ps) and all(p['e']==0 for p in ps),sampling=sampling,
                max_limit=None,mean_utilization_pct=None,max_utilization_pct=None,rms_utilization_pct=None,high_load_s=None,high_load_pct=None,
                limit_reason='발행 Effort의 물리량·단위와 호환되는 실행 시점별 구동 제한값이 검증되지 않음',
                quantity='관절 Effort',unit='미확인',quantity_verified=False)
    return result,lines


def filtered(points,payload):
    a=payload.get('time_start');b=payload.get('time_end')
    a=numeric(a) if a not in (None,'') else None;b=numeric(b) if b not in (None,'') else None
    if a is not None and b is not None and a>b:raise ValueError('시간 범위의 시작은 종료보다 작아야 합니다.')
    return [p for p in points if (payload.get('phase') in (None,'all',p['phase'])) and
            payload.get('wheel') in (None,'all',p['wheel']) and (a is None or p['t']>=a) and (b is None or p['t']<=b)]


def difference(a,b,compatible=True):
    return {m:dict(before=a[m],after=b[m],delta=b[m]-a[m] if compatible and a[m] is not None and b[m] is not None else None,
                   change_pct=(b[m]-a[m])/a[m]*100 if compatible and a[m] not in (None,0) and b[m] is not None else None) for m in METRICS}


def analyze_load(left,right=None,payload=None,config=None):
    payload=payload or {};cfg=config or default_config();sets=[collect(left,cfg)]+([collect(right,cfg)] if right is not None else [])
    gap=payload.get('max_gap_s');gap=numeric(gap) if gap not in (None,'') else None
    if gap is not None and not .001<=gap<=10:raise ValueError('최대 표본 간격은 0.001~10초입니다.')
    phases=sorted({p['phase'] for d in sets for ps in d['rows'].values() for p in ps});wheels=sorted({p['wheel'] for d in sets for ps in d['rows'].values() for p in ps})
    rows=[];traces={};by_phase=[];summary=[]
    for actor in ACTORS:
        for index,name in enumerate(cfg['slots'][actor]['arm_joint_names']):
            if payload.get('actor') not in (None,'all',actor) or payload.get('joint') not in (None,'all',f'J{index+1}',name):continue
            ps=[filtered(d['rows'].get((actor,name),[]),payload) for d in sets];computed=[statistics(p,gap) for p in ps];stats=[c[0] for c in computed]
            row_id=actor+':'+name;contexts=[{(p['phase'],p['wheel'],p['attempt'],p['time_basis']) for p in pointset} for pointset in ps]
            compatible=(len(stats)==2 and bool(contexts[0]) and contexts[0]==contexts[1] and
                        all(c[0] not in ('기록','미확인','미수신','') and c[1] in ('FL','FR','RL','RR') for c in contexts[0]))
            row=dict(id=row_id,actor=actor,robot=ACTOR_NAMES[actor],joint=f'J{index+1}',joint_name=name,before=stats[0],after=stats[1] if len(stats)>1 else None,
                     comparison=difference(stats[0],stats[1],compatible) if len(stats)>1 else None,comparable=compatible,
                     comparison_note='동일 문맥의 원본 수치 비교 · 하중/다른 관절 자세/성공 여부 동일성은 별도 확인' if compatible else '같은 로봇·관절의 개별 값이며 작업·바퀴·시도·시간 기준이 다르거나 표본이 없어 변화율 계산 안 함')
            rows.append(row);traces[row_id]=dict(row=row,series=[dict(label='기준' if i==0 else '비교',lines=c[1]) for i,c in enumerate(computed)])
            for i,points in enumerate(ps):
                groups=defaultdict(list)
                for p in points:groups[(p['phase'],p['wheel'],p['attempt'],p['time_basis'])].append(p)
                for (phase,wheel,attempt,basis),values in groups.items():
                    stat,_=statistics(values,gap);by_phase.append(dict(side=i,actor=actor,robot=ACTOR_NAMES[actor],joint=row['joint'],joint_name=name,phase=phase,wheel=wheel,attempt=attempt,time_basis=basis,**stat))
    for i,d in enumerate(sets):
        available=[r for r in rows if (r['before'] if i==0 else r['after'])['samples']]
        peakrow=max(available,key=lambda r:(r['before'] if i==0 else r['after'])['max_abs']) if available else None
        peakstat=(peakrow['before'] if i==0 else peakrow['after']) if peakrow else None
        summary.append(dict(joints=len(available),samples=sum((r['before'] if i==0 else r['after'])['samples'] for r in rows),
                            peak=peakstat['peak'] if peakstat else None,max_abs=peakstat['max_abs'] if peakstat else None,
                            actor=peakrow['actor'] if peakrow else None,robot=peakrow['robot'] if peakrow else None,joint=peakrow['joint'] if peakrow else None,
                            partial=d['partial'],joint_messages=d['joint_messages'],diagnostics=d['diagnostics'],warnings=d['warnings']))
    conditions=[]
    for items in ([left,right] if right is not None else [left]):
        item=items[0] if items else {}
        conditions.append({k:item[k] for k in ('outcome','commit','conditions','parameters','source_run') if k in item})
    return dict(rows=rows,summary=summary,conditions=conditions,by_phase=by_phase,filters={'phases':phases,'wheels':wheels,'actors':[[a,ACTOR_NAMES[a]] for a in ACTORS]},
                quantity='관절 Effort',unit='미확인',limit_available=False,
                notes=['Effort 원본 필드의 수치 분석입니다. 구동 토크·반력·전체 일반화 힘 중 정확한 의미 및 단위는 아직 확인되지 않았습니다.',
                       '배열에 0이 기록된 경우 0으로 표시하지만 실제 무부하·초기값·미지원 여부를 확인했다고 주장하지 않습니다.',
                       '히트맵은 상대적인 값의 크기입니다. 위험·과부하·제조사 허용치를 나타내지 않습니다.',
                       '평균·RMS·P95는 표본 기준입니다. 시간 가중 지표는 허용 간격 내 실제 표본 사이의 선형 모델로 계산하며 공백은 제외합니다.',
                       '부하 변화율 = (비교−기준)/기준 × 100. 기준 0 또는 비교 불가 문맥에서는 계산하지 않습니다. 감소를 자동으로 개선 판정하지 않습니다.',
                       '위치·속도·Effort 산점도는 같은 메시지·시각에 실제 기록된 쌍만 사용합니다. 서로 다른 시간 기준을 결합하거나 위치로 토크를 역산하지 않습니다.'],_traces=traces)


def live_items(live):
    if live is None:return [],dict(connection='미연결',stale=True,detail='중앙 시스템 모니터에서 ROS2를 연결하세요.')
    with live.lock:
        result=[];latest=max((s['last_t'] for s in live.streams.values() if s['last_t'] is not None),default=None)
        for actor,s in live.streams.items():
            ps=[{k:v for k,v in p.items() if k!='_seq'} for p in s['points'] if latest is None or p['t']>=latest-live.config['window_s']]
            result.append(dict(id='live:'+actor,robot=actor.split('_')[0],telemetry=ps,source_session_id=live.epoch,observation={'partial':True,'epoch':live.epoch}))
        import time
        stale=live.connection!='CONNECTED' or not any(s['last'] is not None and time.monotonic()-s['last']<=live.config['stale_s'] for s in live.streams.values())
        return result,dict(connection=live.connection,stale=stale,detail=live.connection_detail,window_s=live.config['window_s'],epoch=live.epoch,dropped=live.dropped+live.upstream_dropped)


class JointLoad:
    def __init__(self,store,live=None):self.store=store;self.live=live;self.cache={};self.lock=threading.RLock()
    def analyze(self,payload):
        realtime=payload.get('source')=='live';cfg=self.live.config if self.live else default_config()
        if realtime:left,status=live_items(self.live);right=None
        else:
            left=records(self.store,payload.get('before'));right=records(self.store,payload['after']) if payload.get('after') else None;status=None
            if payload.get('before')==payload.get('after'):raise ValueError('비교할 때는 서로 다른 실행을 선택하세요.')
        data=analyze_load(left,right,payload,cfg);traces=data.pop('_traces');key=uuid.uuid4().hex
        with self.lock:
            self.cache[key]=dict(traces=traces,left=left,right=right,config=deepcopy(cfg),payload=deepcopy(payload))
            while len(self.cache)>2:self.cache.pop(next(iter(self.cache)))
        return dict(data,analysis_id=key,live=status,names=[left[0].get('name','실시간 관측/원본 미조회') if left else '원본 미조회']+([right[0].get('name','비교 실행') if right else '원본 미조회'] if right is not None else []))
    def trace(self,payload):
        with self.lock:
            try:cached=self.cache[payload['analysis_id']];trace=deepcopy(cached['traces'][payload['row_id']])
            except KeyError:raise ValueError('분석 결과가 만료되었습니다. 다시 분석하세요.')
        shared=[];row=trace['row']
        if payload.get('shared') and cached['right'] is not None:
            form=dict(cached['payload'],actor=row['actor'],joint_name=row['joint_name'],mode=payload.get('mode','auto'))
            if form['mode']=='manual':form.update(start_deg=payload.get('start_deg'),end_deg=payload.get('end_deg'))
            def selected_items(items):
                selected=[]
                for item in items:
                    ps=[dict(p,phase=p.get('phase','미확인'),wheel=p.get('wheel','?')) for p in item.get('telemetry',[]) if finite_or_none(p.get('t')) is not None]
                    selected.append(dict(item,telemetry=filtered(ps,cached['payload'])))
                return selected
            compared=angle_analyze(selected_items(cached['left']),selected_items(cached['right']),form,cached['config'])
            for r in compared['rows']:
                if r['joint_name']!=row['joint_name']:continue
                stats=[]
                for i,s in enumerate((r['before'],r['after'])):
                    points=[]
                    for line in trace['series'][i]['lines']:
                        for p in line:
                            if p['phase']!=r['phase'] or p['wheel']!=r['wheel'] or p['vehicle']!=r['vehicle'] or p['attempt']!=r['attempt'] or p['time_basis']!=r['time_basis']:continue
                            for passage_index,q in enumerate(s['passes']):
                                if p['source']==q['source'] and p['epoch']==q['epoch'] and q['start_s']<=p['t']<=q['end_s']:
                                    points.append(dict(p,segment=(*p['segment'],'pass',passage_index)));break
                    rawgap=cached['payload'].get('max_gap_s');gap=numeric(rawgap) if rawgap not in (None,'') else None
                    st,_=statistics(points,gap);stats.append(st)
                shared.append(dict(phase=r['phase'],wheel=r['wheel'],start_deg=r['start_deg'],end_deg=r['end_deg'],direction=r['direction'],
                                   before_time_s=r['before_s'],after_time_s=r['after_s'],before_speed=r['before']['mean_progress_velocity_deg_s'],after_speed=r['after']['mean_progress_velocity_deg_s'],
                                   before=stats[0],after=stats[1],reasons=r['reasons'],comparable=r['comparable'],
                                   note='통과 경계 안에서 실제 관측된 Effort 표본만 사용. 경계 사이 표본이 없으면 부하 미측정.'))
        return dict(trace,shared_ranges=shared)
