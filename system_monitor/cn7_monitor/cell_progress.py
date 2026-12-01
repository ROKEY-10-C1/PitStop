"""One-cell read-only projection. Coarse stages retain independent left/right evidence."""
from copy import deepcopy
import json
import math
from .model import field_at
from .rail_positions import RailPositions

SIDES=('left','right')
MOUNT_FLOW=('front_pick','dock','front_mount','rear_pick','rear_mount','exit')
FASTEN_FLOW=('dock','front_tighten','front_reload','rear_tighten','rear_reload','exit')
TITLES={'front_pick':'전륜 타이어 파지','dock':'차량 도킹','front_mount':'전륜 장착',
        'rear_pick':'후륜 타이어 파지','rear_mount':'후륜 장착','exit':'차량 출고',
        'front_tighten':'전륜 체결','front_reload':'너트 재장전','rear_tighten':'후륜 체결','rear_reload':'너트 재장전'}
DETAILS={'prepare':'파지 준비','wait_tire':'타이어 공급 대기','pick':'파지·들어 올리기',
         'stage':'타이어 세우기·허브 바깥 대기','transfer':'허브로 이동','align':'중심 정렬',
         'insert':'허브에 삽입','release':'파지 해제·후퇴','home':'대기 자세 복귀',
         'judge':'장착 확인','tighten':'체결·소켓 분리·후퇴','reload':'너트 재장전'}
ACTORS=tuple(f'{kind}_{side}' for kind in ('mount','fasten') for side in SIDES)

def stage_for(kind,wheel,step):
    prefix='front' if wheel.startswith('F') else 'rear'
    if kind=='fasten':return prefix+('_tighten' if step=='tighten' else '_reload')
    return prefix+('_pick' if step in ('prepare','wait_tire','pick','stage') else '_mount')

def combined(values):
    if all(v=='COMPLETE' for v in values):return 'COMPLETE'
    if 'ERROR' in values:return 'ERROR'
    if 'BLOCKED' in values:return 'BLOCKED'
    return 'RUNNING' if any(v!='WAITING' for v in values) else 'WAITING'

class CellProgress:
    def __init__(self,bindings,map_config=None,feedback_config=None,position_error=None):
        self.bindings=[b for b in bindings if b.id.startswith('wire.') and b.configured]
        self.position_tracker=RailPositions(map_config,feedback_config,position_error)
        self.connected=True
        self.sim_time=None;self.clock_received=None;self.epoch=0;self.rejected=0
        self.reset()

    def reset(self):
        self.identity=None;self.docked=False;self.undocked=False;self.departed=False;self.conflict=False
        self.note='단일 차량 · 도킹 전 전륜 파지 신호부터 관측합니다.';self.last=None
        self.devices={a:dict(stage=None,detail='신호 수신 대기',status='WAITING',last=None,wheel=None,pending=None) for a in ACTORS}
        stages=set(MOUNT_FLOW+FASTEN_FLOW)-{'dock','exit'}
        self.stages={s:{side:'WAITING' for side in SIDES} for s in stages}
        self.rails={s:dict(position=None,target=None,status='WAITING') for s in SIDES}

    def apply(self,topic,typ,payload,now):
        if self.position_tracker.apply(topic,typ,payload,now,self.sim_time):return
        for b in self.bindings:
            if (b.topic,b.message_type)!=(topic,typ):continue
            try:
                name=b.id[5:];value=field_at(payload,b.field)
                if name=='clock':
                    t=float(value['sec'])+float(value['nanosec'])*1e-9
                    if not math.isfinite(t):raise ValueError('clock')
                    if self.sim_time is not None and t<self.sim_time-1e-6:
                        self.reset();self.position_tracker.reset();self.epoch+=1
                    self.sim_time=t;self.clock_received=now
                elif name=='station':self.station(json.loads(value),now)
                elif name=='amr':self.amr(str(value),now)
                elif name=='amr_fb':self.feedback(json.loads(value),now)
                elif name=='release':pass  # permission is not an observed departure
                elif not self.conflict:self.device(name,str(value),now)
            except (ValueError,TypeError,KeyError,IndexError,OverflowError):
                self.rejected+=1;self.note='해석할 수 없는 신호가 있습니다. 토픽 탐색에서 원본을 확인하세요.'

    def station(self,data,now):
        if data.get('station')!='B':return
        key=tuple(str(data[k]) for k in ('amr','order','cycle'))
        if any(not v or v=='None' for v in key):raise ValueError('identity')
        if self.identity and self.identity!=key:
            if not self.departed:
                self.conflict=True;self.note='작업 중 다른 차량 식별 수신 · 장치 응답 연결을 중지했습니다.';return
            self.reset()
        self.identity=key;self.docked=True;self.last=now
        self.note='장착 구역 도착·도킹 확인 · 장치별 명령과 완료 응답을 관측합니다.'

    def amr(self,text,now):
        if self.conflict or not self.identity:return
        if text=='docked':self.docked=True;self.last=now
        elif text=='undocked':
            self.undocked=True;self.last=now;self.note='출발 준비 완료 · 실제 전방 이동 피드백 대기'
        # placed/charging are deliberately not the exit event for this screen.

    def feedback(self,data,now):
        if not self.identity or self.conflict or not self.docked or not self.undocked:return
        for a in data.get('amrs',[]):
            if str(a.get('amr'))!=self.identity[0] or str(a.get('order'))!=self.identity[1]:continue
            if a.get('cycle') is not None and str(a['cycle'])!=self.identity[2]:continue
            speed=float(a.get('speed',0))
            if not math.isfinite(speed):raise ValueError('speed')
            if a.get('step')=='전방 출차' and speed>0:
                self.departed=True;self.last=now
                self.note='차량 출고 시작 · 장착 구역에서 전방 이동을 실제 주행 피드백으로 확인'

    def device(self,name,text,now):
        actor,direction=name.split('.')
        parts=text.split(':');wheel,step=parts[:2]
        if direction not in ('cmd','state'):return
        if actor.startswith('rail_'):
            if wheel not in ('P+','P0','P-','F','R') or step!='move':return
            rail=self.rails[actor.split('_')[1]]
            if direction=='cmd':rail.update(target=wheel,status='RUNNING')
            elif len(parts)>2 and rail['target']==wheel and parts[2]=='done':rail.update(position=wheel,target=None,status='COMPLETE')
            return
        if actor not in self.devices:return
        kind,side=actor.split('_')
        if wheel not in (('FL','RL') if side=='left' else ('FR','RR')):raise ValueError('wheel side')
        if step not in (('prepare','wait_tire','pick','stage','transfer','align','insert','release','home','judge') if kind=='mount' else ('tighten','reload')):raise ValueError('step')
        # A new front prepare command after departure starts the next unbound cycle.
        if self.departed:
            if direction=='cmd' and kind=='mount' and wheel.startswith('F') and step=='prepare':self.reset()
            else:return
        d=self.devices[actor];job=wheel+':'+step;stage=stage_for(kind,wheel,step)
        if direction=='cmd':
            if len(parts)!=2:raise ValueError('command')
            if d['pending'] and d['pending']!=job:
                self.rejected+=1;self.note=f'{actor}: 대응 응답 대기 중 다른 명령 수신';return
            d.update(stage=stage,detail=DETAILS[step],status='RUNNING',last=now,wheel=wheel,pending=job)
            # stage after pick is a pre-positioning motion, not another tire grasp.
            if not (step=='stage' and self.stages[stage][side]=='COMPLETE'):
                self.stages[stage][side]='RUNNING'
        else:
            if len(parts)<3 or d['pending']!=job:
                self.rejected+=1;return
            result=parts[2]
            if result not in ('done','busy','fail'):raise ValueError('result')
            d.update(last=now,status={'done':'COMPLETE','busy':'BLOCKED','fail':'ERROR'}[result])
            if result=='busy':self.stages[stage][side]='BLOCKED';return
            d['pending']=None
            if result=='fail':
                self.stages[stage][side]='ERROR';d['detail']=DETAILS[step]+' · '+':'.join(parts[3:])
            else:
                terminal=step in ('pick','judge','tighten','reload')
                if terminal:self.stages[stage][side]='COMPLETE'
                elif self.stages[stage][side]!='COMPLETE':self.stages[stage][side]='RUNNING'
        self.last=now

    def snapshot(self,now):
        stages={k:dict(status=combined(list(v.values())),sides=dict(v),done=sum(s=='COMPLETE' for s in v.values())) for k,v in self.stages.items()}
        for k,value in (('dock',self.docked),('exit',self.departed)):
            stages[k]=dict(status='COMPLETE' if value else 'WAITING',sides={s:'COMPLETE' if value else 'WAITING' for s in SIDES},done=2 if value else 0)
        return dict(identity=self.identity,docked=self.docked,departed=self.departed,undocked=self.undocked,
                    conflict=self.conflict,stages=stages,devices=deepcopy(self.devices),rails=deepcopy(self.rails),
                    stale=not self.connected or self.clock_received is None or now-self.clock_received>5,note=self.note,
                    positions=self.position_tracker.snapshot(now),map_config=self.position_tracker.config,position_error=self.position_tracker.error,
                    rejected=self.rejected+self.position_tracker.rejected,epoch=self.epoch)

    def mark_connection(self,connected):
        self.connected=connected;self.position_tracker.connected=connected
