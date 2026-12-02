"""Execution selection, truthful data coverage, and bounded comparison cache."""
import math
import threading
import uuid
from .joint_analysis import analyze,prepare,numeric
from .timing import database_choices

number=numeric


def records(store,selection,listed=None):
    if not isinstance(selection,str) or not selection:raise ValueError('시뮬레이션을 선택하세요.')
    listed=store.list() if listed is None else listed
    if selection.startswith('run:'):
        run=str(uuid.UUID(selection[4:]))
        return [store.get(r['id']) for r in listed if r.get('kind')=='imported' and r.get('source_run_id')==run]
    if selection.startswith('session:'):
        head=store.get(selection.split(':',1)[1]);obs=head.get('observation',{})
        if not obs.get('epoch'):raise ValueError('실행 식별이 없는 관측 세션입니다.')
        found=[r for r in listed if r.get('kind')=='imported' and r.get('observation',{}).get('epoch')==obs['epoch'] and r.get('observation',{}).get('identity')==obs.get('identity')]
        # Raw checkpoints also cover uncompleted/aborted steps. Do not duplicate
        # these samples with the old command-completion snapshots.
        chunks=[r for r in found if r.get('observation',{}).get('joint_chunk')]
        return [store.get(r['id']) for r in (chunks or found)]
    return [store.get(selection)]


def choices(store):
    result=[];seen=set();listed=store.list()
    summaries={}
    for r in listed:
        if r.get('central_run_id'):summaries.setdefault(r['central_run_id'],r)
    states={}
    for r in listed:
        if r.get('kind')=='joint_source_state':states.setdefault(r.get('run_id'),r)
    for r in listed:
        if r.get('kind')!='imported':continue
        run=r.get('central_run_id') or r.get('source_run_id');obs=r.get('observation',{})
        if run:key='run:'+run
        elif obs.get('epoch'):key='session:'+r['id']
        else:key=r['id']
        logical=('run',run) if run else ('session',obs.get('epoch'),obs.get('identity')) if obs.get('epoch') else ('item',r['id'])
        if logical in seen:continue
        seen.add(logical);items=records(store,key,listed);data=prepare(items);count=data['diagnostics'].get('raw_joint_samples',0);mapped=data['diagnostics'].get('mapped_joint_samples',0)
        status=states.get(run,{})
        coverage='실제 관절 기록 있음 · 부분 관측 여부 확인' if mapped else '관절 이름 식별 불가' if count else '요약만 저장됨 · MCAP 원본 미조회' if run else '이 파일에 관절 시계열 없음'
        if not count and status:
            if status['state']=='loaded':coverage='MCAP 등록 없음 · 공정 요약만 있음' if status.get('total')==0 else '원본 조회 완료 · 해당 범위의 관절 표본 없음'
            elif status['state'] in ('unavailable','partial'):coverage='원본 조회 실패/일부 조회 · 데이터 없음으로 단정할 수 없음'
        summary=summaries.get(run,r)
        result.append(dict(id=key,name=summary.get('name','실행 기록'),joint_samples=count,mapped_samples=mapped,coverage=coverage,run_id=run,partial=data['partial'],source_state=status,recording_count=summary.get('recording_count')))
    return result[:200]


def db_choices(store,url):
    local={c.get('run_id'):c for c in choices(store) if c.get('run_id')}
    result=[]
    for c in database_choices(url):
        run=c['id'];saved=local.get(run)
        result.append(saved or dict(id='run:'+run,run_id=run,name=c.get('name',run),joint_samples=0,mapped_samples=0,coverage='DB 실행 요약 · MCAP 원본 미조회'))
    return result


def compare(store,payload,config=None):
    a,b=payload.get('before'),payload.get('after')
    if a==b:raise ValueError('서로 다른 두 시뮬레이션을 선택하세요.')
    if 'start_deg' in payload and 'end_deg' in payload and number(payload['start_deg'])==number(payload['end_deg']):raise ValueError('시작·종료 각도는 서로 달라야 합니다.')
    left,right=records(store,a),records(store,b)
    result=analyze(left,right,payload,config)
    result.update(before_name=left[0].get('name','기준 실행 · 원본 미조회') if left else '기준 실행 · 원본 미조회',after_name=right[0].get('name','비교 실행 · 원본 미조회') if right else '비교 실행 · 원본 미조회')
    return result


class JointComparisons:
    def __init__(self,store,config=None):self.store=store;self.config=config;self.lock=threading.RLock();self.cache={}
    def compare(self,payload):
        result=compare(self.store,payload,self.config);traces=result.pop('_traces');key=uuid.uuid4().hex
        with self.lock:
            self.cache[key]=traces
            while len(self.cache)>2:self.cache.pop(next(iter(self.cache)))
        return dict(result,analysis_id=key)
    def trace(self,payload):
        with self.lock:
            try:return self.cache[payload['analysis_id']][payload['row_id']]
            except KeyError:raise ValueError('분석 결과가 만료되었습니다. 다시 비교하세요.')


def crossings(samples, start, end, max_gap):
    """Durations of complete monotonic crossings, interpolated within measured samples.

    Pauses count as elapsed time; reversals, gaps, reset clocks and >180 degree jumps
    break a crossing. Never extrapolate an unobserved boundary.
    """
    direction=1 if end>start else -1
    low,high=start*direction,end*direction;previous=None;began=None;found=[]
    for t,q in samples:
        try:t=number(t);q=number(q)*direction
        except (ValueError,TypeError):previous=None;began=None;continue
        if previous is None:previous=(t,q);continue
        t0,q0=previous;dt=t-t0;dq=q-q0
        if dt<=0 or dt>max_gap or abs(dq)>180 or dq<0:
            previous=(t,q);began=None;continue
        if dq>0:
            if began is None and q0<=low<q:began=t0+(low-q0)/dq*dt
            if began is not None and q0<high<=q:
                finish=t0+(high-q0)/dq*dt
                if finish>began:found.append(finish-began)
                began=None
        previous=(t,q)
    return found
