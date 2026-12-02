"""Read existing CN7 JSON / JSONL / CSV / console logs without executing their contents."""
import csv
import io
import json
import re
from pathlib import Path
from .validation import finite, MAX_POINTS, ROBOT_IDS

def strict_json(text):
    def bad(value):raise ValueError(f"유효하지 않은 숫자: {value}")
    return json.loads(text,parse_constant=bad)

def number(value):
    if value is None or value=='':return None
    return finite(value)

def vector(value,n):
    if value is None:return None
    if not isinstance(value,(list,tuple)) or len(value)!=n:raise ValueError(f"좌표/관절 배열 길이는 {n}이어야 합니다.")
    return [finite(x) for x in value]

ALIASES={'f_axial_N':'force_n','f_ax':'force_n','rad':'radial_mm','gap':'gap_mm','tilt':'tilt_deg'}
ARRAYS={'q_deg':6,'q_target_deg':6,'dq_deg_s':6,'dq_target_deg_s':6,'joint_torque_nm':6,'spindle_rpm':5,'spindle_target_rpm':5,
        'turns':5,'required_turns':5,'tool_xyz_mm':3,'target_xyz_mm':3,'wheel_G_mm':3}
SCALARS=('gap_mm','radial_mm','tilt_deg','phase_err_deg','force_n','jaw_N','seat_error_mm','axis_error_deg','pattern_error_deg','nut_drift_mm')

def point(row):
    raw=row.get('t',row.get('time_s'))
    if raw is None:raise ValueError("시계열에는 t(시뮬레이션 초)가 필요합니다.")
    result={'t':finite(raw,'t'),'phase':str(row.get('phase',row.get('event','기록')))[:100]}
    for k in ('wheel','side','actor','source','run_id','recording_id','vehicle','attempt','clock_epoch','time_basis','velocity_source','stream_segment','effort_status','effort_source','effort_quantity','effort_unit'):
        if row.get(k) is not None:result[k]=str(row[k])[:200]
    for k in ('joint_names','raw_joint_names','ignored_duplicate_joint_names'):
        if isinstance(row.get(k),list) and all(isinstance(n,str) for n in row[k]):result[k]=row[k][:128]
    if isinstance(row.get('joint_name_map'),dict):result['joint_name_map']={str(k):str(v) for k,v in row['joint_name_map'].items()}
    for k in ('joint_positions_deg','joint_velocities_deg_s','joint_efforts'):
        if isinstance(row.get(k),dict):result[k]={str(n)[:100]:finite(v,k) for n,v in row[k].items()}
    for k in ('raw_log_t','header_t'):
        if row.get(k) is not None:result[k]=finite(row[k],k)
    for alias,key in ALIASES.items():
        if alias in row and key not in row:row={**row,key:row[alias]}
    for k in SCALARS:
        if row.get(k) not in (None,''):result[k]=finite(row[k],k)
    for k,n in ARRAYS.items():
        if row.get(k) is not None:result[k]=vector(row[k],n)
    if 'q_deg' not in result and row.get('joint_1_deg') not in (None,''):
        result['q_deg']=[finite(row.get(f'joint_{i}_deg'),f'joint_{i}_deg') for i in range(1,7)]
    if 'q_target_deg' not in result and row.get('target_joint_1_deg') not in (None,''):
        result['q_target_deg']=[finite(row.get(f'target_joint_{i}_deg'),f'target_joint_{i}_deg') for i in range(1,7)]
    return result

def telemetry(rows):
    if not isinstance(rows,list):raise ValueError("시계열은 배열이어야 합니다.")
    if len(rows)>MAX_POINTS:raise ValueError(f"한 파일은 최대 {MAX_POINTS:,}개 시점까지 지원합니다.")
    points=[];last={}
    for row in rows:
        if not isinstance(row,dict):raise ValueError("시계열 각 항목은 객체여야 합니다.")
        p=point(row);stream=(p.get('side',''),p.get('wheel',''),p.get('clock_epoch','0'))
        previous=last.get(stream)
        if previous is not None and p['t']<previous['t']:raise ValueError("시간이 역행합니다. 실행을 나누어 가져오세요.")
        if previous and 'q_deg' in p and 'q_deg' in previous and 'dq_deg_s' not in p:
            dt=p['t']-previous['t']
            if 0<dt<=1:
                p['dq_deg_s']=[(x-y)/dt for x,y in zip(p['q_deg'],previous['q_deg'])]
                p['velocity_source']='각도 기록의 차이로 계산'
        points.append(p);last[stream]=p
    return points

def parse_console(content):
    results=[]; perfs=[];steps=[]
    for line in content.splitlines():
        if line.startswith('RESULT '):
            try:results.append(strict_json(line[7:]))
            except json.JSONDecodeError:continue
        perf=re.match(r'^PERF sim ([\d.]+)s wall ([\d.]+)s RTF ([\d.]+)',line)
        if perf:perfs.append(tuple(map(float,perf.groups())))
        step=re.match(r'^full\s+([\d.]+)s\s+(\S+)',line)
        if step:steps.append({'t':float(step[1]),'event':step[2]})
    if len(results)>1 or len(perfs)>1:raise ValueError("실행 결과가 여러 개입니다. 실행 하나의 로그로 나누어 가져오세요.")
    if not results and not perfs:raise ValueError("PERF 또는 RESULT JSON이 있는 체결 콘솔 로그가 필요합니다.")
    result=results[0] if results else {}
    if not isinstance(result,dict):raise ValueError("RESULT는 JSON 객체여야 합니다.")
    if perfs:result.update(sim_time_s=perfs[0][0],wall_time_s=perfs[0][1],rtf=perfs[0][2])
    result['events']=steps
    return result

def phase_durations(points):
    """Use observed phase intervals per stream. Never add parallel sides to a cell duration."""
    streams={}
    for p in points:streams.setdefault((p.get('side',''),p.get('wheel','')),[]).append(p)
    result=[]
    for stream,rows in streams.items():
        if len(rows)<2:continue
        phase=rows[0]['phase'];start=rows[0]['t'];end=start
        for p in rows[1:]:
            if p['phase']!=phase:
                result.append(dict(name=phase,start=start,end=p['t'],duration=p['t']-start,side=stream[0],wheel=stream[1]))
                phase,start=p['phase'],p['t']
            end=p['t']
        if end>start:result.append(dict(name=phase,start=start,end=end,duration=end-start,side=stream[0],wheel=stream[1]))
    return result

def import_record(payload):
    robot=payload.get('robot')
    if robot not in ROBOT_IDS:raise ValueError("로봇 종류를 선택하세요.")
    content=payload.get('content')
    if not isinstance(content,str) or not content.strip():raise ValueError("내용이 비어 있습니다.")
    name=str(payload.get('filename','record.json')).replace('\\','/').rsplit('/',1)[-1][:200]
    ext=Path(name).suffix.lower()
    if ext=='.csv':raw=list(csv.DictReader(io.StringIO(content)))
    elif ext=='.jsonl':raw=[strict_json(x) for x in content.splitlines() if x.strip()]
    else:
        try:raw=strict_json(content)
        except json.JSONDecodeError:raw=parse_console(content)
    summary=raw if isinstance(raw,dict) else {}
    if not isinstance(raw,(dict,list)):raise ValueError("JSON 객체 또는 시계열 배열이 필요합니다.")
    if summary.get('robot') not in (None,robot):raise ValueError("파일의 로봇 종류와 선택이 다릅니다. 올바른 로봇을 선택하세요.")
    records=summary.get('telemetry',summary.get('samples',[])) if isinstance(raw,dict) else raw
    if isinstance(records,list) and not records and isinstance(summary.get('events'),list):records=summary['events']
    points=telemetry(records)
    if not summary and not points:raise ValueError("가져올 측정 결과가 없습니다.")
    metrics={}
    for key in ('sim_time_s','wall_time_s','rtf'):
        value=summary.get(key,summary.get('sim_s') if key=='sim_time_s' else None)
        if value is not None:
            value=finite(value,key)
            if value<0:raise ValueError(f"{key}: 음수일 수 없습니다.")
            metrics[key]=value
    if points and 'sim_time_s' not in metrics:
        metrics['observed_span_s']=max(p['t'] for p in points)-min(p['t'] for p in points)
    if metrics.get('wall_time_s',0)>0 and 'sim_time_s' in metrics:metrics['rtf']=metrics['sim_time_s']/metrics['wall_time_s']
    # Corner duplicates in front/rear/robots are one wheel, never separate trials.
    wheels={}
    for key in ('front','rear','robots'):
        for wheel in summary.get(key,[]) if isinstance(summary.get(key),list) else []:
            if isinstance(wheel,dict) and wheel.get('corner'):
                wheels[wheel['corner']]=wheel
    for key in ('seat_error_mm','axis_error_deg','pattern_error_deg','nut_drift_mm'):
        values=[finite(w[key],key) for w in wheels.values() if w.get(key) is not None]
        if summary.get(key) is not None:values.append(finite(summary[key],key))
        if values:metrics[key]=max(values)
    if wheels:metrics['attached_nuts']=sum(int(finite(w.get('attached_nuts',0))) for w in wheels.values())
    elif summary.get('attached_nuts') is not None:metrics['attached_nuts']=int(finite(summary['attached_nuts']))
    for key in ('gap_mm','radial_mm','tilt_deg','force_n'):
        values=[abs(p[key]) for p in points if key in p]
        if values:metrics['max_'+key]=max(values)
    state=summary.get('state',summary.get('result'))
    if state is None and isinstance(summary.get('results'),dict):
        values=list(summary['results'].values())
        state='mounted' if values and all(v=='mounted' for v in values) else 'not_mounted'
    if isinstance(state,(dict,list)):state=None
    if not points and not metrics and state is None:raise ValueError("측정값이나 실행 결과가 없습니다. 빈 양식은 값을 채운 뒤 가져오세요.")
    warnings=[]
    if not any('q_target_deg' in p or 'spindle_target_rpm' in p for p in points):warnings.append('no_targets')
    if not points:warnings.append('summary_only')
    if any(p.get('velocity_source') for p in points):warnings.append('derived_velocity')
    parameters=summary.get('parameters',{})
    if not isinstance(parameters,dict):raise ValueError("parameters는 객체 형식이어야 합니다.")
    return dict(schema_version=1,name=name,robot=robot,kind='imported',source_format=ext or 'log',
                commit=payload.get('commit') or summary.get('commit'),scope=payload.get('scope') or summary.get('scope'),
                condition=payload.get('condition') or summary.get('condition'),tool=payload.get('tool') or summary.get('tool'),
                seed=payload.get('seed') if payload.get('seed') not in ('',None) else summary.get('seed'),
                parameters=parameters,metrics=metrics,outcome=str(state)[:100] if state is not None else '미기록',
                telemetry=points,phases=phase_durations(points),warnings=warnings,
                raw_result=summary if not points else {k:v for k,v in summary.items() if k not in ('events','telemetry','samples')})
