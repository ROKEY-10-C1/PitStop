"""Directed, observed angle crossings with per-joint ranges and explicit diagnostics."""
from collections import Counter,defaultdict
import hashlib
import json
import math
from statistics import mean,median,pstdev
from .live import default_config
from .timing import ACTORS,ACTOR_NAMES

REASONS={
 'NO_JOINT_DATA':'해당 실행에 불러온 관절 시계열이 없음',
 'UNKNOWN_JOINT_NAMES':'관절 이름을 식별할 수 없음',
 'NO_ROBOT_DATA':'선택한 로봇의 데이터가 없음',
 'NO_JOINT_SAMPLES':'선택한 관절의 데이터가 없음',
 'INVALID_TIMESTAMP':'Timestamp가 유효하지 않음',
 'INSUFFICIENT_SAMPLES':'유효한 데이터 샘플이 부족함',
 'UNKNOWN_CONTEXT':'작업 단계·작업 대상을 식별할 수 없음',
 'CONTEXT_MISMATCH':'비교 대상 작업 단계·바퀴·시도·시간 기준이 일치하지 않음',
 'NO_COMMON_PATH':'두 기록이 같은 방향으로 실제 통과한 공통 이동 구간이 없음',
 'RANGE_REQUIRED':'이 관절의 수동 시작·종료 각도를 입력해야 함',
 'INVALID_RANGE':'시작·종료 각도는 서로 다른 유한한 값이어야 함',
 'START_NOT_CROSSED':'시작 각도를 지정 방향으로 통과하지 않음',
 'END_NOT_REACHED':'시작 각도 통과 후 종료 각도에 도달하지 않음',
 'DIRECTION_MISMATCH':'이동 방향이 일치하지 않음',
 'GAP_EXCEEDED':'기록 간격이 허용 범위를 초과하여 이동 구간이 끊김',
 'ANGLE_DISCONTINUITY':'각도 불연속 감지·원본 각도는 임의로 래핑 보정하지 않음',
 'TIME_RESET':'시각 역행·중복 충돌 구간을 분리함',
 'INTERVAL_UNCERTAIN':'수집 간격을 추정할 표본이 부족함·수동 간격 설정 필요'}

def numeric(v):
    if isinstance(v,bool):raise ValueError('숫자가 필요합니다.')
    v=float(v)
    if not math.isfinite(v):raise ValueError('유한한 숫자가 필요합니다.')
    return v

def percentile(values,fraction):
    if not values:return None
    values=sorted(values);p=(len(values)-1)*fraction;a=int(p);b=min(a+1,len(values)-1)
    return values[a]+(values[b]-values[a])*(p-a)

def sample_values(point,item,config):
    actor=point.get('side',point.get('actor',''))
    if actor in ('left','right'):actor=item.get('robot','')+'_'+actor
    if actor not in ACTORS:return actor,{},{}
    names=point.get('joint_names') or [j['name'] for j in item.get('remote_experiment',{}).get('manifest',{}).get('joints',[])] or config['slots'][actor]['arm_joint_names']
    pos=point.get('joint_positions_deg') or {}
    vel=point.get('joint_velocities_deg_s') or {}
    if not pos and isinstance(point.get('q_deg'),list) and len(names)==len(point['q_deg']):pos=dict(zip(names,point['q_deg']))
    if not vel and not point.get('velocity_source') and isinstance(point.get('dq_deg_s'),list) and len(names)==len(point['dq_deg_s']):vel=dict(zip(names,point['dq_deg_s']))
    return actor,pos,vel

def prepare(items,config=None):
    config=config or default_config();streams=defaultdict(list);diagnostics=Counter();seen=set();partial=False;warnings=[]
    for index,item in enumerate(items):
        partial|=bool(item.get('observation',{}).get('partial') or item.get('source_run',{}).get('complete') is False or item.get('source_run',{}).get('result')=='aborted')
        warnings+=item.get('warnings',[])
        verified=item.get('source_run_id') or item.get('source_session_id')
        source_id=verified or item.get('id') or str(index)
        for order,p in enumerate(item.get('telemetry',[])):
            if not p.get('q_deg') and not p.get('joint_positions_deg') and not p.get('raw_joint_names'):continue
            diagnostics['raw_joint_samples']+=1;actor,pos,vel=sample_values(p,item,config)
            if actor not in ACTORS:diagnostics['unknown_actor']+=1;continue
            if not pos:diagnostics['unknown_joint_names']+=1;continue
            try:t=numeric(p.get('t'))
            except (TypeError,ValueError):
                diagnostics['invalid_timestamps']+=1
                # A corrupt timestamp must break this actor's currently observed
                # trajectory, never an unrelated "invalid" stream.
                for key in list(streams):
                    if key[:2]==(actor,source_id):streams[key].append(None)
                continue
            phase=str(p.get('phase') or '기록');wheel=str(p.get('wheel') or '?')
            basis=p.get('time_basis','provided_simulation')
            kind='recording_clock_unknown' if basis=='recording_clock_unknown' else 'simulation'
            context=(actor,phase,wheel,str(p.get('vehicle','?')),str(p.get('attempt','?')),kind)
            epoch=str(p.get('clock_epoch',item.get('observation',{}).get('epoch','0')))
            values={};speeds={}
            for name,v in pos.items():
                try:values[str(name)]=numeric(v)
                except (TypeError,ValueError):diagnostics['invalid_angles']+=1
            for name,v in vel.items():
                try:speeds[str(name)]=numeric(v)
                except (TypeError,ValueError):pass
            if not values:continue
            signature=(source_id,actor,epoch,str(p.get('stream_segment','0')),context,t,tuple(sorted(values.items())))
            if signature in seen:diagnostics['duplicate_samples']+=1;continue
            seen.add(signature);diagnostics['mapped_joint_samples']+=1
            streams[(actor,source_id,epoch,bool(verified))].append(dict(t=t,values=values,speeds=speeds,context=context,
                          clock_segment=str(p.get('stream_segment','0')),source=str(source_id),epoch=epoch,order=order))
    groups=defaultdict(lambda:defaultdict(list));full=defaultdict(list)
    for (actor,source_id,epoch,verified),points in streams.items():
        if not points or points==[None]:continue
        if verified and None not in points:
            # Ingestors explicitly mark rewinds. Sort within those segments only.
            points=sorted(points,key=lambda p:(p['clock_segment'],p['t']))
        lines={};previous=None;segment=0
        for p in points:
            if p is None:previous=None;lines={};segment+=1;continue
            if previous and (p['context']!=previous['context'] or p['clock_segment']!=previous['clock_segment'] or p['t']<=previous['t']):
                if p['t']<=previous['t']:diagnostics['timestamp_boundaries']+=1
                lines={};segment+=1
            for name in list(lines):
                if name not in p['values']:del lines[name]
            for name,q in p['values'].items():
                if name not in lines:
                    line=[];groups[p['context']][name].append(line);lines[name]=line
                sample=dict(t=p['t'],q=q,raw_q=q,v=p['speeds'].get(name),source=p['source'],epoch=epoch,segment=str(segment))
                lines[name].append(sample);full[(actor,name)].append(sample)
            previous=p
    return dict(groups=groups,full=full,diagnostics=dict(diagnostics),partial=partial,warnings=list(dict.fromkeys(warnings)))

def sampling(segments):
    ds=[b['t']-a['t'] for line in segments for a,b in zip(line,line[1:]) if b['t']>a['t']]
    return dict(count=len(ds),median_s=median(ds) if ds else None,p95_s=percentile(ds,.95),min_s=min(ds) if ds else None,
                max_s=max(ds) if ds else None,suggested_gap_s=3*median(ds) if len(ds)>=3 else None)

def full_segments(points,gap,representation):
    lines=[];previous=None
    for point in points:
        key=(point['source'],point['epoch'],point['segment'])
        if previous is None or key!=previous[0] or point['t']<=previous[1]:lines.append([])
        lines[-1].append(point);previous=(key,point['t'])
    return clean(lines,gap,representation)[0]

def clean(segments,gap,representation='linear'):
    output=[];counts=Counter()
    for raw in segments:
        line=[];offset=0.;previous=None
        for source in raw:
            p=dict(source);q=p['q']
            if previous is not None:
                dt=p['t']-previous['t'];raw_delta=q-previous['raw_q']
                if dt<=0 or gap is None or dt>gap:
                    if dt<=0:counts['time_boundaries']+=1
                    elif gap is None:counts['interval_uncertain']+=1
                    else:counts['gap_boundaries']+=1
                    if line:output.append(line)
                    line=[];offset=0.
                elif abs(raw_delta)>180:
                    if representation in ('wrapped180','wrapped360'):
                        offset-=360*round(raw_delta/360);counts['wrap_corrections']+=1
                    else:
                        counts['angle_boundaries']+=1
                        if line:output.append(line)
                        line=[];offset=0.
            p['q']=q+offset;line.append(p);previous=p
        if line:output.append(line)
    return output,dict(counts)

def passages(segments,start,end):
    sign=1 if end>start else -1;low,high=sign*start,sign*end;found=[];starts=0;incomplete=0
    for line in segments:
        began=None;reversals=0
        for a,b in zip(line,line[1:]):
            q0,q1=sign*a['q'],sign*b['q'];dq=q1-q0;dt=b['t']-a['t']
            if dq>0 and began is None and q0<=low<q1:
                began=a['t']+(low-q0)/dq*dt;starts+=1;reversals=0
            if began is not None and dq<0:reversals+=1
            if began is not None and q1<low:
                incomplete+=1;began=None
            if began is not None and dq>0 and q0<high<=q1:
                finish=a['t']+(high-q0)/dq*dt
                if finish>began:
                    inside=[p for p in line if began-1e-9<=p['t']<=finish+1e-9]
                    velocities=[abs(p['v']) for p in inside if p.get('v') is not None]
                    slopes=[abs((y['q']-x['q'])/(y['t']-x['t'])) for x,y in zip(line,line[1:]) if y['t']>began and x['t']<finish and y['t']>x['t']]
                    found.append(dict(start_s=began,end_s=finish,duration_s=finish-began,mean_progress_velocity_deg_s=abs(end-start)/(finish-began),
                                      max_velocity_deg_s=max(velocities) if velocities else (max(slopes) if slopes else None),
                                      velocity_source='JointState.velocity' if velocities else '위치 차분 추정',reversals=reversals,
                                      source=a['source'],epoch=a['epoch']))
                began=None
        if began is not None:incomplete+=1
    return found,dict(start_crossings=starts,incomplete_crossings=incomplete)

def legs(segments):
    result=[]
    for line in segments:
        if len(line)<2:continue
        first=last=line[0];direction=0
        for p in line[1:]:
            dq=p['q']-last['q'];d=1 if dq>1e-7 else -1 if dq< -1e-7 else 0
            if direction and d and d!=direction:
                if abs(last['q']-first['q'])>1e-6:result.append((direction,min(first['q'],last['q']),max(first['q'],last['q'])))
                first=last;direction=d
            elif d and not direction:direction=d
            last=p
        if direction and abs(last['q']-first['q'])>1e-6:result.append((direction,min(first['q'],last['q']),max(first['q'],last['q'])))
    return sorted(result,key=lambda r:r[2]-r[1],reverse=True)

def common_path(a,b):
    aa,bb=legs(a),legs(b);best=None;best_width=1e-6;checks=0
    for sign,lo,hi in aa:
        if hi-lo<=best_width:break
        for other,low,high in bb:
            if high-low<=best_width:break
            if sign!=other:continue
            checks+=1
            x,y=max(lo,low),min(hi,high)
            if y-x>best_width:
                start,end=(x,y) if sign>0 else (y,x)
                pa,_=passages(a,start,end);pb,_=passages(b,start,end)
                if pa and pb:best=(start,end);best_width=y-x
            if checks>=250000:return best
    return best

def summary(segments,passes,interval,counts):
    ps=[p for line in segments for p in line];qs=[p['q'] for p in ps];durations=[p['duration_s'] for p in passes]
    velocities=[p['max_velocity_deg_s'] for p in passes if p['max_velocity_deg_s'] is not None]
    return dict(samples=len(ps),min_deg=min(qs) if qs else None,max_deg=max(qs) if qs else None,
                raw_min_deg=min((p['raw_q'] for p in ps),default=None),raw_max_deg=max((p['raw_q'] for p in ps),default=None),
                directions=sorted(set('증가' if d>0 else '감소' for d,_,_ in legs(segments))),sampling=interval,boundaries=counts,
                passes=passes,count=len(passes),times_s=durations,mean_s=mean(durations) if durations else None,
                median_s=median(durations) if durations else None,min_s=min(durations) if durations else None,max_s=max(durations) if durations else None,
                std_s=pstdev(durations) if durations else None,
                mean_progress_velocity_deg_s=mean(p['mean_progress_velocity_deg_s'] for p in passes) if passes else None,
                max_velocity_deg_s=max(velocities) if velocities else None,
                velocity_source='JointState.velocity' if passes and all(p['velocity_source']=='JointState.velocity' for p in passes) else '위치 차분 추정 포함')

def failure(stats,pass_diag,start,end):
    if not stats['samples']:return 'NO_JOINT_SAMPLES'
    if stats['samples']<2:return 'INSUFFICIENT_SAMPLES'
    if stats['sampling']['suggested_gap_s'] is None and stats['boundaries'].get('interval_uncertain'):return 'INTERVAL_UNCERTAIN'
    if stats['boundaries'].get('gap_boundaries'):return 'GAP_EXCEEDED'
    if stats['boundaries'].get('angle_boundaries'):return 'ANGLE_DISCONTINUITY'
    if pass_diag['start_crossings']:return 'END_NOT_REACHED'
    if start<stats['min_deg']-1e-8 or start>stats['max_deg']+1e-8:return 'START_NOT_CROSSED'
    if ('증가' if end>start else '감소') not in stats['directions']:return 'DIRECTION_MISMATCH'
    return 'START_NOT_CROSSED'

def analyze(left,right,payload,config=None):
    datasets=[prepare(items,config) for items in (left,right)];groups=[d['groups'] for d in datasets];contexts=sorted(set(groups[0])|set(groups[1]))
    mode=payload.get('mode','manual' if 'start_deg' in payload else 'auto');manual_gap=payload.get('max_gap_s')
    if mode not in ('auto','manual'):raise ValueError('자동 또는 수동 비교 모드를 선택하세요.')
    if manual_gap not in (None,''):
        manual_gap=numeric(manual_gap)
        if not .001<=manual_gap<=10:raise ValueError('수동 최대 간격은 0.001~10초입니다.')
    else:manual_gap=None
    ranges=payload.get('ranges') or {};rows=[];traces={}
    for context in contexts:
        actor,phase,wheel,vehicle,attempt,basis=context
        if payload.get('actor') not in (None,'all',actor):continue
        if payload.get('phase') not in (None,'all',phase):continue
        names=sorted(set(groups[0].get(context,{}))|set(groups[1].get(context,{})))
        for name in names:
            if payload.get('joint_name') not in (None,name):continue
            row_id=hashlib.sha1(json.dumps([context,name]).encode()).hexdigest()[:20]
            rule=ranges.get(row_id,ranges.get(name,{}));representation=rule.get('representation',payload.get('representation','linear'))
            if representation not in ('linear','wrapped180','wrapped360'):raise ValueError('각도 표현 설정이 잘못되었습니다.')
            raw=[g.get(context,{}).get(name,[]) for g in groups];intervals=[sampling(r) for r in raw]
            limits=[manual_gap if manual_gap is not None else interval['suggested_gap_s'] for interval in intervals]
            cleaned=[clean(r,g,representation) for r,g in zip(raw,limits)];segments=[c[0] for c in cleaned]
            suggested=common_path(*segments);chosen=suggested;range_error=None
            if mode=='manual':
                try:
                    a=rule.get('start_deg',payload.get('start_deg'));b=rule.get('end_deg',payload.get('end_deg'))
                    if a in (None,'') or b in (None,''):range_error='RANGE_REQUIRED';chosen=None
                    else:
                        a,b=numeric(a),numeric(b)
                        if a==b:raise ValueError()
                        chosen=(a,b)
                except (ValueError,TypeError):chosen=None;range_error='INVALID_RANGE'
            if chosen:
                found=[passages(s,*chosen) for s in segments]
            else:found=[([],{'start_crossings':0,'incomplete_crossings':0}) for _ in segments]
            stats=[summary(s,f[0],interval,c[1]) for s,f,interval,c in zip(segments,found,intervals,cleaned)]
            causes=[]
            for i,stat in enumerate(stats):
                cause=None
                if not stat['samples']:
                    diag=datasets[i]['diagnostics']
                    cause='NO_JOINT_DATA' if not diag.get('raw_joint_samples') else 'UNKNOWN_JOINT_NAMES' if diag.get('unknown_joint_names') and not diag.get('mapped_joint_samples') else 'INVALID_TIMESTAMP' if diag.get('invalid_timestamps') and not diag.get('mapped_joint_samples') else 'NO_ROBOT_DATA' if not any(k[0]==actor for k in groups[i]) else 'CONTEXT_MISMATCH'
                elif not payload.get('allow_unknown_context') and (phase in ('기록','미수신','') or wheel not in ('FL','FR','RL','RR')):cause='UNKNOWN_CONTEXT'
                elif range_error:cause=range_error
                elif not chosen:cause='NO_COMMON_PATH' if limits[i] is not None else 'INTERVAL_UNCERTAIN'
                elif not stat['count']:cause=failure(stat,found[i][1],*chosen)
                causes.append(cause)
            valid=not any(causes);av=stats[0]['mean_s'];bv=stats[1]['mean_s']
            joint='J'+name.rsplit('_',1)[-1] if name.startswith('joint_') and name.rsplit('_',1)[-1].isdigit() else name
            row=dict(id=row_id,actor=actor,robot=ACTOR_NAMES[actor],phase=phase,wheel=wheel,vehicle=vehicle,attempt=attempt,time_basis=basis,joint=joint,joint_name=name,
                     start_deg=chosen[0] if chosen else None,end_deg=chosen[1] if chosen else None,suggested_range=list(suggested) if suggested else None,
                     direction=('증가' if chosen[1]>chosen[0] else '감소') if chosen else None,movement_deg=abs(chosen[1]-chosen[0]) if chosen else None,
                     representation=representation,before=stats[0],after=stats[1],before_s=av,after_s=bv,before_count=stats[0]['count'],after_count=stats[1]['count'],
                     delta_s=bv-av if valid and av is not None and bv is not None else None,
                     change_pct=(bv-av)/av*100 if valid and av and bv is not None else None,
                     reduction_pct=(av-bv)/av*100 if valid and av and bv is not None else None,
                     comparable=valid,reasons=[{'side':'기준' if i==0 else '비교','code':c,'message':REASONS[c]} for i,c in enumerate(causes) if c],gap_limits_s=limits)
            rows.append(row)
            traces[row_id]={'series':[{'name':'기준 실행' if i==0 else '비교 실행','segments':s,'passes':found[i][0],
                                       'full_segments':full_segments(datasets[i]['full'].get((actor,name),[]),limits[i],representation),'gap_s':limits[i]} for i,s in enumerate(segments)],
                            'row':row,'partial':[d['partial'] for d in datasets]}
    if len(rows)>2000:raise ValueError('비교 항목이 너무 많습니다. 로봇·작업 단계로 범위를 좁히세요.')
    return dict(mode=mode,rows=rows,before_samples=datasets[0]['diagnostics'].get('mapped_joint_samples',0),after_samples=datasets[1]['diagnostics'].get('mapped_joint_samples',0),
                diagnostics=[d['diagnostics'] for d in datasets],partial=[d['partial'] for d in datasets],
                contexts=[{'actor':c[0],'phase':c[1],'wheel':c[2]} for c in contexts],
                notes=['시간 감소율 = (기준 평균 이동 시간 − 비교 평균 이동 시간) / 기준 평균 이동 시간 × 100. 양수는 단축입니다.',
                       '자동 구간은 두 실행의 같은 작업·같은 방향의 연속 이동을 실제로 통과했는지 확인한 구간입니다.',
                       '시작·종료 통과 시각은 인접 실제 표본 사이의 선형 보간 추정입니다. 가상 위치 표본을 생성하지 않습니다.',
                       '중간 역행·정지는 이동 시간에 포함합니다. 시작 각도 밖으로 되돌아가면 해당 통과를 중단하고 다시 시작합니다.',
                       '자동 허용 기록 간격은 각 실행·관절·작업의 양의 간격 중앙값 × 3입니다. 표본이 부족하면 수동 설정이 필요합니다.',
                       'aborted·부분 관측 실행도 유효 이동 구간은 사용합니다. 관측되지 않은 구간이나 성공 여부는 복원하지 않습니다.',
                       '각도 래핑 보정은 사용자가 표현 방식을 명시한 경우에만 적용합니다. 기본은 원본 각도입니다.'],_traces=traces)
