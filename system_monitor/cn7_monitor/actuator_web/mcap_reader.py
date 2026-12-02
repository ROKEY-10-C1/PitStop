"""Decode actual MCAP messages with explicit clock epochs and joint name maps."""
import bisect
from collections import Counter,defaultdict
import json
import math
from pathlib import Path
from statistics import median
from .joint_data import joint_fields,stamp_seconds
from .importers import import_record,strict_json
from .live import default_config,validate_config,CMD,STATE
from .validation import MAX_POINTS


def read_mcap(stream,payload,config=None):
    from mcap.reader import NonSeekingReader
    from rosbags.typesys import Stores,get_typestore
    from .mcap_import import add_metrics
    robot=payload.get('robot')
    if robot not in ('mount','fasten'):raise ValueError('장착 또는 체결 로봇을 선택하세요.')
    cfg=validate_config(config or default_config());topics={}
    for slot,spec in cfg['slots'].items():
        if slot.startswith(robot+'_'):
            for suffix in ('cmd','state','joint_states','feedback'):topics[spec['base_topic']+'/'+suffix]=(slot,suffix)
    types=get_typestore(Stores.ROS2_JAZZY);frames=[];counts=Counter();all_topics={};diag=Counter();anchors=defaultdict(list)
    epoch=0;last_clock=None;last_joint=None;last_log=None;clock_seen=False;total=decoded_bytes=0;skipped=0
    try:
        reader=NonSeekingReader(stream,validate_crcs=True,record_size_limit=64*1024*1024)
        for schema,channel,message in reader.iter_messages(log_time_order=False):
            total+=1
            if total>500000:raise ValueError('메시지가 너무 많습니다. 단계별 MCAP으로 나눠 가져오세요.')
            topic=channel.topic;typ=schema.name if schema else channel.metadata.get('type','')
            if '/msg/' not in typ and typ.count('/')==1:typ=typ.replace('/','/msg/')
            all_topics[topic]=typ
            if topic not in topics and topic not in (cfg['events_topic'],cfg['clock_topic']):skipped+=1;continue
            if channel.message_encoding!='cdr' or typ not in ('std_msgs/msg/String','sensor_msgs/msg/JointState','rosgraph_msgs/msg/Clock'):skipped+=1;continue
            decoded_bytes+=len(message.data)
            if decoded_bytes>256*1024*1024:raise ValueError('선택한 로봇의 원본 데이터가 너무 큽니다.')
            msg=types.deserialize_cdr(message.data,typ);log=message.log_time/1e9;native=None;raw=None
            slot,suffix=topics.get(topic,('','clock' if topic==cfg['clock_topic'] else 'event'))
            if suffix=='clock':
                if typ!='rosgraph_msgs/msg/Clock':continue
                native=stamp_seconds({'sec':int(msg.clock.sec),'nanosec':int(msg.clock.nanosec)})
            elif suffix=='joint_states':
                diag['raw_joint_messages']+=1
                if typ!='sensor_msgs/msg/JointState':diag['wrong_joint_type']+=1;continue
                try:native=stamp_seconds({'sec':int(msg.header.stamp.sec),'nanosec':int(msg.header.stamp.nanosec)})
                except (ValueError,TypeError):diag['invalid_header_stamp']+=1
            else:
                if typ!='std_msgs/msg/String':continue
                if suffix in ('feedback','event'):
                    try:raw=strict_json(msg.data)
                    except (ValueError,TypeError):diag['invalid_json']+=1;continue
                    if not isinstance(raw,dict):continue
                    if isinstance(raw.get('t'),(int,float)) and not isinstance(raw['t'],bool) and math.isfinite(raw['t']):native=float(raw['t'])
            rewind=(suffix=='clock' and last_clock is not None and native<last_clock-1e-6) or (not clock_seen and suffix=='joint_states' and native is not None and last_joint is not None and native<last_joint-1.) or (last_log is not None and log<last_log-2.)
            if rewind:epoch+=1;last_clock=last_joint=last_log=None;diag['clock_resets']+=1
            if suffix=='clock':last_clock=native;clock_seen=True
            if suffix=='joint_states' and native is not None:last_joint=native
            last_log=log;counts[topic]+=1
            f=dict(topic=topic,slot=slot,suffix=suffix,msg=msg,raw=raw,log=log,native=native,epoch=epoch)
            frames.append(f)
            if native is not None:anchors[epoch].append((log,native,suffix))
            if len(frames)>MAX_POINTS*2:raise ValueError('분석 시점이 너무 많습니다. 단계별 MCAP을 사용하세요.')
    except ValueError:raise
    except Exception as error:raise ValueError('MCAP 원본을 읽지 못했습니다. 완전한 ROS2 CDR 파일인지 확인하세요.') from error
    if not frames:raise ValueError('선택한 로봇의 지원 토픽이 없습니다. 수집 토픽 설정을 확인하세요.')
    # A default, never-filled header (all stamps zero while recording advances)
    # must not collapse an entire trajectory onto t=0. A genuine t=0 sample is
    # retained when later headers advance.
    for slot in cfg['slots']:
        js=[f for f in frames if f['slot']==slot and f['suffix']=='joint_states']
        if len(js)>1 and all(f['native']==0 for f in js) and max(f['log'] for f in js)>min(f['log'] for f in js):
            for f in js:f['native']=None
            diag['uninitialized_header_stamps']+=len(js)
            for ep in anchors:anchors[ep]=[(x,y,k) for x,y,k in anchors[ep] if k!='joint_states' or y!=0]
    calibration={}
    for ep in {f['epoch'] for f in frames}:
        aa=anchors[ep];clocks=sorted((x,y) for x,y,k in aa if k=='clock')
        natives=[(x,y) for x,y,k in aa if k in ('joint_states','clock')]
        sim=payload.get('time_basis_hint')=='sim' or bool(natives and median(abs(y-x) for x,y in natives)<=cfg['time_tolerance_s'])
        clocklogs=[x for x,_ in clocks];ds=[b-a for a,b in zip(clocklogs,clocklogs[1:]) if b>a]
        calibration[ep]=(sim,clocks,clocklogs,3*median(ds) if ds else 0.)
    points=[];phases=[];ends=[];warnings=[];states={};name_sets=defaultdict(set)
    for f in frames:
        ep=f['epoch'];sim,clocks,logs,clockgap=calibration[ep];log=f['log'];native=f['native'];suffix=f['suffix'];slot=f['slot'];raw=f['raw'];msg=f['msg']
        if suffix=='clock':continue
        if native is not None:t=native;basis='simulation_header' if suffix=='joint_states' else 'simulation_feedback'
        elif sim:t=log;basis='simulation_recording_clock'
        elif clocks:
            i=bisect.bisect_right(logs,log)-1
            t=clocks[i][1] if i>=0 and log-logs[i]<=clockgap else None;basis='simulation_clock_anchor'
        else:t=log;basis='recording_clock_unknown'
        key=(ep,slot);s=states.setdefault(key,{'wheel':'?','phase':'기록','pending':{}})
        p={'t':t,'raw_log_t':log,'clock_epoch':str(ep),'time_basis':basis,'source':f['topic'],'side':slot,'phase':s['phase'],'wheel':s['wheel']}
        if suffix in ('cmd','state'):
            match=(CMD if suffix=='cmd' else STATE).fullmatch(msg.data)
            if not match:continue
            wheel,step=match.group(1,2)
            if (wheel in ('FL','RL'))!=slot.endswith('left'):diag['wrong_side_messages']+=1;continue
            s.update(wheel=wheel,phase=step);p.update(wheel=wheel,phase=step)
            phase_key=wheel+':'+step
            if suffix=='cmd':s['pending'][phase_key]=t if basis!='recording_clock_unknown' else None
            elif match.group(3) in ('done','fail'):
                outcome=msg.data.split(':',2)[2];ends.append(dict(slot=slot,wheel=wheel,step=step,result=outcome,t=t))
                start=s['pending'].pop(phase_key,None)
                if start is not None and t is not None and basis!='recording_clock_unknown' and t>=start:phases.append(dict(name=step,side=slot,wheel=wheel,start=start,end=t,duration=t-start,clock_epoch=str(ep)))
        elif suffix=='joint_states':
            name_sets[slot].update(msg.name)
            try:fields,missing=joint_fields(msg.name,{k:getattr(msg,k) for k in ('position','velocity','effort')},cfg['slots'][slot]['arm_joint_names'])
            except ValueError:diag['invalid_joint_arrays']+=1;continue
            p.update(fields)
            if fields.get('ignored_duplicate_joint_names'):diag['messages_with_ignored_duplicate_names']+=1
            if any(k!=v for k,v in fields.get('joint_name_map',{}).items()):diag['messages_with_name_aliases']+=1
            if native is not None:p['header_t']=native
            if missing:diag['messages_with_missing_joint_names']+=1
            if p.get('joint_positions_deg'):diag['decoded_joint_samples']+=1
            else:diag['joint_samples_without_mapped_positions']+=1
        elif suffix=='feedback':
            if raw.get('slot') not in (None,slot):diag['wrong_slot_messages']+=1;continue
            job=raw.get('job')
            if isinstance(job,str) and CMD.fullmatch(job):p['wheel'],p['phase']=job.split(':')
            add_metrics(p,raw)
            if isinstance(raw.get('ctrl'),dict):add_metrics(p,raw['ctrl'])
        else:
            side={'left':'left','right':'right','L':'left','R':'right'}.get(raw.get('side'))
            kind=raw.get('kind',raw.get('robot')) or ('mount' if raw.get('event') and side else None)
            actor=f'{kind}_{side}'
            if kind!=robot or actor not in cfg['slots']:continue
            p.update(side=actor,phase=str(raw.get('event','이벤트')),wheel=str(raw.get('wheel','?')));add_metrics(p,raw)
        if t is None:diag['unmapped_timestamps']+=1;continue
        points.append(p)
    if len(points)>MAX_POINTS:raise ValueError('분석 시점이 너무 많습니다. 단계별 MCAP을 사용하세요.')
    if not points:raise ValueError('해석할 관절·상태 데이터가 없습니다. 관절 이름과 토픽 타입을 확인하세요.')
    points.sort(key=lambda p:(int(p['clock_epoch']),p['t']))
    result=import_record({**payload,'filename':'decoded.json','content':json.dumps({'telemetry':points},allow_nan=False)})
    if diag['clock_resets']:warnings.append('시뮬레이션 시간 초기화 구간을 별도 epoch로 분리했습니다.')
    if diag['messages_with_missing_joint_names']:warnings.append('일부 관절 이름이 수집 설정과 다릅니다. 확인된 관절만 이름별로 보관했습니다.')
    if diag['messages_with_ignored_duplicate_names']:warnings.append('분석 대상이 아닌 중복 이름(Bearing 등)은 제외하고 이름이 유일한 팔 관절만 분석했습니다.')
    if diag['messages_with_name_aliases']:warnings.append('실제 확인된 joint1↔joint_1 이름 대응으로 팔 관절을 식별했습니다. 배열 위치로 추측하지 않았습니다.')
    if any(p['time_basis']=='recording_clock_unknown' for p in points):warnings.append('일부 메시지의 기록 시각을 시뮬레이션 시각으로 확인하지 못했습니다.')
    result.update(name=Path(str(payload.get('filename','record.mcap')).replace('\\','/')).name[:200],source_format='.mcap',phases=phases,
                  joint_sample_count=diag['decoded_joint_samples'],outcome=f'단계 종료 {len(ends)}건 · 전체 공정 미판정',
                  mcap={'topics':dict(counts),'all_topics':all_topics,'skipped_messages':skipped,'step_results':ends,'diagnostics':dict(diag),
                        'joint_names_seen':{k:sorted(v) for k,v in name_sets.items()},'time_basis':'JointState header 우선 / 명령은 확인된 시뮬레이션 기록 시각',
                        'start_s':min(p['t'] for p in points),'end_s':max(p['t'] for p in points),'clock_epochs':epoch+1},observation={'partial':True,'source':'mcap'})
    result['warnings']+=warnings+['MCAP은 기록된 관측 범위입니다. aborted 여부만으로 정상 이동 구간을 버리지 않습니다.']
    return result
