"""Timing from recorded intervals. No invented idle states or summed parallel wall time."""
import math,uuid,json
from copy import deepcopy
from collections import defaultdict
from contextlib import contextmanager

ACTORS=('mount_left','mount_right','fasten_left','fasten_right')
ACTOR_NAMES={'mount_left':'좌측 장착','mount_right':'우측 장착','fasten_left':'좌측 체결','fasten_right':'우측 체결','rail_left':'좌측 레일','rail_right':'우측 레일'}
STEP_NAMES={'prepare':'파지 준비','wait_tire':'타이어 대기','pick':'파지·들기','stage':'허브 바깥 대기','transfer':'허브 이동','align':'정렬','insert':'삽입','release':'해제·후퇴','home':'대기 자세 복귀','judge':'장착 확인','tighten':'체결','reload':'너트 재장전'}

def finite(value):
    if isinstance(value,bool):raise ValueError('number')
    value=float(value)
    if not math.isfinite(value):raise ValueError('finite')
    return value

def merged(intervals):
    result=[]
    for start,end in sorted(intervals):
        if end<start:continue
        if result and start<=result[-1][1]:result[-1][1]=max(result[-1][1],end)
        else:result.append([start,end])
    return result

def duration(intervals):return sum(b-a for a,b in merged(intervals))

def category(actor,wheel,step):
    if actor.startswith('rail'):return '레일 이동'
    axle='전륜' if str(wheel).startswith('F') else '후륜' if str(wheel).startswith('R') else '바퀴 미확인'
    if actor.startswith('fasten'):return axle+(' 체결 후 너트 재장전' if step=='reload' else ' 체결')
    if actor.startswith('mount'):return axle+(' 타이어 파지·준비' if step in ('prepare','wait_tire','pick','stage') else ' 장착')
    return str(step)

def report(phases,*,name='',run_total=None,cell_work=None,partial=True,basis='명령·응답',warnings=None,dependency_waits=None,wait_coverage=False):
    rows=[];bad=0
    for p in phases:
        try:
            start=finite(p['start']);end=finite(p['end'])
            if end<start:raise ValueError('reverse')
            actor=str(p.get('actor',p.get('side','')));step=str(p.get('name',p.get('step','기록')))
            if not actor.startswith(('mount_','fasten_','rail_')):continue
            rows.append(dict(actor=actor,wheel=str(p.get('wheel','?')),step=step,start=start,end=end,
                             result=p.get('result'),category=category(actor,p.get('wheel','?'),step)))
        except (ValueError,TypeError,KeyError):bad+=1
    warnings=list(warnings or [])
    if bad:warnings.append(f'유효한 시작·종료 시각이 없는 {bad}개 구간은 계산에서 제외했습니다.')
    if partial:warnings.append('관측된 구간만 계산했습니다. 전체 사이클의 모든 단계가 기록됐다는 뜻은 아닙니다.')
    warnings.append('명령 공백은 병목 시간이 아닙니다. 병목은 선행 작업 때문에 다음 작업이 시작하지 못한 의존 대기로 별도 구분합니다.')
    if basis!='명령·응답':warnings.append('이 파일은 상태 변화 시각으로 나눈 구간입니다. 정확한 명령 시작·완료 시간이 아닐 수 있습니다.')
    robot_rows=[r for r in rows if r['actor'] in ACTORS]
    bounds=robot_rows or rows
    start=min((r['start'] for r in bounds),default=None);end=max((r['end'] for r in bounds),default=None)
    total=None if start is None else end-start
    active=[]
    if start is not None:
        active=[(max(start,r['start']),min(end,r['end'])) for r in rows if r['end']>=start and r['start']<=end]
    occupied=duration(active) if total is not None else None
    actor_rows=[]
    for actor in ACTORS:
        parts=[r for r in rows if r['actor']==actor]
        busy=duration([(max(start,r['start']),min(end,r['end'])) for r in parts]) if parts and start is not None else None
        actor_rows.append(dict(actor=actor,name=ACTOR_NAMES[actor],command_s=busy,gap_s=None if busy is None else max(0,total-busy),
                               count=len(parts),intervals=merged([(r['start'],r['end']) for r in parts])))
    grouped=defaultdict(list)
    for r in rows:grouped[r['category']].append(r)
    processes=[]
    for label,parts in grouped.items():
        a=min(r['start'] for r in parts);b=max(r['end'] for r in parts)
        active_s=duration([(r['start'],r['end']) for r in parts])
        sides={s:[r for r in parts if r['actor'].endswith(s)] for s in ('left','right')}
        processes.append(dict(name=label,start=a,end=b,elapsed_s=b-a,command_s=active_s,gap_s=max(0,b-a-active_s),count=len(parts),
                              left_s=duration([(r['start'],r['end']) for r in sides['left']]) if sides['left'] else None,
                              right_s=duration([(r['start'],r['end']) for r in sides['right']]) if sides['right'] else None))
    processes.sort(key=lambda r:r['start'])
    expected=['전륜 타이어 파지·준비','전륜 장착','후륜 타이어 파지·준비','후륜 장착','전륜 체결','전륜 체결 후 너트 재장전','후륜 체결','후륜 체결 후 너트 재장전']
    missing=[name for name in expected if name not in grouped]
    for label in missing:
        processes.append(dict(name=label,start=None,end=None,elapsed_s=None,command_s=None,gap_s=None,left_s=None,right_s=None,count=0))
    if missing:warnings.append('미기록 공정: '+', '.join(missing)+'. 실행 완료 표시만으로 이 단계들의 시간을 채우지 않습니다.')
    if not rows:warnings.append('시간을 나눠 계산할 단계 기록이 없습니다. 시작과 종료가 있는 기록이 필요합니다.')
    waits=[]
    for w in dependency_waits or []:
        try:
            a=finite(w['start']);b=finite(w['end'])
            if b<a or w.get('actor') not in ACTORS or not w.get('blocked_by'):raise ValueError('wait')
            waits.append({**w,'start':a,'end':b,'duration_s':b-a,'category':category(w['actor'],w.get('wheel','?'),w['step'])})
        except (ValueError,KeyError,TypeError):
            wait_coverage=False
            warnings.append('원인·시작·해제가 불완전한 의존 대기 기록을 제외했습니다.')
    for p in processes:
        related=[w for w in waits if w['category']==p['name']]
        p['dependency_wait_s']=duration([(w['start'],w['end']) for w in related]) if related or wait_coverage else None
    dependency=dict(total_s=duration([(w['start'],w['end']) for w in waits]) if waits or wait_coverage else None,
                    complete=bool(wait_coverage),intervals=waits,recorded=bool(waits or wait_coverage))
    if not dependency['recorded']:warnings.append('선행 작업 대기의 시작·해제·차단 작업이 기록되지 않아 병목 시간은 미측정입니다.')
    return dict(name=name,summary=dict(observed_total_s=total,command_union_s=occupied,gap_s=None if total is None else max(0,total-occupied),
                                      recorded_run_total_s=run_total,cell_work_s=cell_work,start_s=start,end_s=end),
                processes=processes,actors=actor_rows,basis=basis,partial=partial,warnings=warnings,
                interval_count=len(rows),scope='첫 로봇 명령 시작부터 마지막 로봇 응답까지의 관측 구간',missing_processes=missing,
                work_intervals=rows,dependency=dependency)

def local_choices(store):
    items=[i for i in store.list() if i['kind']=='imported'];groups={};choices=[]
    central_runs={i['central_run_id'] for i in items if i.get('central_run_id')}
    seen_runs=set()
    for item in items:
        if item.get('source_recording_id') and item.get('source_run_id') in central_runs:continue
        if item.get('central_run_id'):
            if item['central_run_id'] in seen_runs:continue
            seen_runs.add(item['central_run_id'])
        o=item.get('observation',{});identity=o.get('identity')
        if o.get('command_seen') and o.get('epoch') and identity:
            key=(o['epoch'],tuple(identity));groups.setdefault(key,[]).append(item)
        else:choices.append(dict(id=item['id'],name=item['name'],kind='파일/단계 기록',has_timing=bool(item.get('phases')) or item.get('timing_report',{}).get('summary',{}).get('observed_total_s') is not None))
    for (epoch,identity),members in groups.items():
        choices.append(dict(id='session:'+members[0]['id'],name=f'ROS2 관측 · {" / ".join(map(str,identity))} · {len(members)}단계',kind='같은 관측 세션',has_timing=any(m.get('phases') for m in members)))
    return choices

def local_report(store,item_id):
    group=item_id.startswith('session:');item=store.get(item_id.split(':',1)[1] if group else item_id)
    if item.get('kind')!='imported':raise ValueError('실제 기록을 선택하세요.')
    if isinstance(item.get('timing_report'),dict):
        result=deepcopy(item['timing_report']);result['name']=item['name']
        result['warnings'].append('오프라인 DB 보관본 · '+str(item.get('captured_at') or item.get('recordings_checked_at') or item.get('created') or '시각 미기록')+' 기준. 서버의 이후 변경은 자동 반영되지 않습니다.')
        return result
    selected=[item]
    if group:
        o=item.get('observation',{})
        selected=[r for r in store.list() if r['kind']=='imported' and r.get('observation',{}).get('command_seen') and
                  r.get('observation',{}).get('epoch')==o.get('epoch') and r.get('observation',{}).get('identity')==o.get('identity')]
    phases=[]
    for r in selected:
        for p in r.get('phases',[]):
            p=dict(p);actor=p.get('side','')
            if actor in ('left','right'):p['side']=r['robot']+'_'+actor
            elif not actor:p['actor']=r['robot']+'_unknown'
            phases.append(p)
    exact=all(r.get('source_format')=='.mcap' or r.get('observation',{}).get('command_seen') for r in selected)
    total=item.get('metrics',{}).get('sim_time_s') if not group else None
    raw=item.get('raw_result',{})
    return report(phases,name='같은 ROS2 관측 세션' if group else item['name'],run_total=total,partial=True,basis='명령·응답' if exact else '상태 변화 구간',
                  dependency_waits=raw.get('dependency_waits') if isinstance(raw,dict) else None,wait_coverage=raw.get('dependency_wait_coverage') is True if isinstance(raw,dict) else False)

def decode_dependency_events(events):
    pending={};waits=[];coverage=False;invalid=False
    for stamp,code,detail in events:
        try:
            data=json.loads(detail) if isinstance(detail,str) else detail
            if not isinstance(data,dict):invalid=True;continue
            if code=='dependency_wait_coverage':coverage=data.get('complete') is True;continue
            key=str(data['wait_id'])
            if code=='dependency_wait_start':
                if key in pending or data.get('actor') not in ACTORS or not data.get('blocked_by') or not data.get('step'):
                    invalid=True;continue
                pending[key]={**data,'start':finite(stamp)}
            elif code=='dependency_wait_end':
                if key not in pending:invalid=True;continue
                part=pending.pop(key);end=finite(stamp)
                if end<part['start']:invalid=True;continue
                waits.append({**part,'end':end})
        except (ValueError,KeyError,TypeError):invalid=True
    return waits,coverage and not pending and not invalid

@contextmanager
def database(url):
    if not url:raise ValueError('중앙 모니터의 DB 조회 탭에서 접속 주소를 입력하세요.')
    try:
        import psycopg
    except ImportError as exc:raise ValueError('중앙 DB 조회에는 psycopg 설치가 필요합니다.') from exc
    try:
        with psycopg.connect(url,connect_timeout=3,options='-c statement_timeout=5000') as conn:
            conn.read_only=True
            yield conn
    except ValueError:raise
    except Exception as exc:raise ValueError('중앙 DB를 조회하지 못했습니다. DB 조회 탭의 접속 정보와 네트워크를 확인하세요.') from exc

def database_choices(url):
    with database(url) as conn:
        rows=conn.execute('SELECT run_id,run_no,started_at,result,complete FROM runs ORDER BY started_at DESC NULLS LAST LIMIT 100').fetchall()
    return [dict(id=str(r[0]),name=f'실행 {r[1]} · {r[2].isoformat(timespec="seconds") if r[2] else "시각 미기록"} · {r[3] or "진행 중"}'+(' · 일부 관측' if not r[4] else ''),kind='중앙 DB') for r in rows]

def database_report(url,run_id):
    run_id=str(uuid.UUID(run_id))
    with database(url) as conn:
        run=conn.execute('SELECT run_no,total_s,complete,result FROM runs WHERE run_id=%s',(run_id,)).fetchone()
        if not run:raise ValueError('해당 실행 기록이 없습니다.')
        rows=conn.execute('SELECT actor,wheel,step,start_s,duration_s,result FROM step_results WHERE run_id=%s ORDER BY start_s NULLS LAST LIMIT 10001',(run_id,)).fetchall()
        events=conn.execute("SELECT sim_s,code,detail FROM events WHERE run_id=%s AND code IN ('dependency_wait_start','dependency_wait_end','dependency_wait_coverage') ORDER BY seq LIMIT 20001",(run_id,)).fetchall()
    if len(rows)>10000:raise ValueError('단계가 너무 많습니다. 실행을 나눠 조회하세요.')
    phases=[];cell_work=None;missing=0
    for actor,wheel,step,start,length,result in rows:
        if actor=='amr':
            if step=='cell_work' and length is not None:cell_work=float(length)
            continue  # AMR cell_work is a waiting envelope, never robot active time.
        try:
            start=finite(start);length=finite(length)
            if length<0:raise ValueError('duration')
            phases.append(dict(actor=actor,wheel=wheel,name=step,start=start,end=start+length,result=result))
        except (ValueError,TypeError):missing+=1
    warnings=[f'시작·종료가 불완전한 {missing}개 단계는 제외했습니다.'] if missing else []
    if cell_work is not None:warnings.append('도킹~언도크 시간은 DB의 cell_work 구간입니다. 실제 전방 출발 시점과는 차이가 있을 수 있습니다.')
    warnings.append('기록 전체 시간은 수집기의 실행 범위이며, 정상 완료 실행은 빈 AMR 충전 복귀까지 포함합니다.')
    waits,coverage=decode_dependency_events(events)
    result=report(phases,name=f'중앙 DB · 실행 {run[0]}',run_total=float(run[1]) if run[1] is not None else None,cell_work=cell_work,partial=not bool(run[2]),warnings=warnings,dependency_waits=waits,wait_coverage=coverage)
    result['run_no']=run[0]
    return result
