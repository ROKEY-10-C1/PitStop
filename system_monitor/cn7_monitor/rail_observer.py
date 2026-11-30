"""Read-only projection of cn7-map 192a865 rail contract, one active cycle.

No ROS imports or publishers. Unidentified replies require an observed matching
command in an unambiguous B context; they never select the last clicked vehicle.
"""
import json
import math
from .model import Binding, field_at

SIDES = ('left', 'right')
MOUNT = ('prepare','wait_tire','pick','transfer','align','insert','release','home','judge')
LABELS = {'prepare':'준비','wait_tire':'타이어 대기','pick':'파지·들기','transfer':'허브 이동',
          'align':'정렬','insert':'삽입','release':'해제·후퇴','home':'홈 복귀','judge':'장착 판정',
          'tighten':'체결·분리·후퇴','reload':'너트 재장전','move':'이동'}
KEYS = {'mount_left':'ml','mount_right':'mr','fasten_left':'fl','fasten_right':'fr'}

def wire_bindings():
    endpoints = [('station','/amr/work_station','std_msgs/msg/String',True),
                 ('amr','/amr/state','std_msgs/msg/String',True),
                 ('release','/wheel_cell/amr_release','std_msgs/msg/String',True),
                 ('amr_fb','/amr/feedback','std_msgs/msg/String',False),
                 ('clock','/clock','rosgraph_msgs/msg/Clock',False)]
    for kind in ('mount','fasten','rail'):
        for side in SIDES:
            base = f'/rail/{side}' if kind == 'rail' else f'/{kind}_robot/{side}'
            for direction in ('cmd','state'):
                endpoints.append((f'{kind}_{side}.{direction}',base+'/'+direction,'std_msgs/msg/String',False))
    return [Binding(id='wire.'+name,label=name,group='실제 레일 계약',topic=topic,message_type=typ,
                    field='clock' if name=='clock' else 'data',mode='text',reliability='reliable' if name!='clock' else 'best_effort',
                    durability='transient_local' if latched else 'volatile',depth=10)
            for name,topic,typ,latched in endpoints]

class RailObserver:
    def __init__(self, bindings):
        self.bindings=[b for b in bindings if b.id.startswith('wire.') and b.configured]
        self.records={};self.active=None;self.retired=set();self.sim_time=None;self.clock_received=None
        self.reason='B 정차 식별 신호 대기 · 실제 셀은 한 차량·한 사이클';self.ambiguous=False
        self.ignored=0;self.epoch=0;self.global_amr='미수신'
        self.amrs={}                                 # /amr/feedback: AMR 이름 → 마지막 진행(경로 단계·위치·속도)

    def handles(self, topic, typ):
        return any((b.topic,b.message_type)==(topic,typ) for b in self.bindings)

    def apply(self, topic, typ, payload, now):
        for b in self.bindings:
            if (b.topic,b.message_type)!=(topic,typ):continue
            try:
                value=field_at(payload,b.field)
                name=b.id[5:]
                if name=='clock':self.clock(value,now)
                elif name=='station':self.station(json.loads(value),now)
                elif name=='amr':self.amr(str(value),now)
                elif name=='amr_fb':self.amr_feedback(json.loads(value),now)
                elif name=='release':self.release(json.loads(value),now)
                else:self.device(name,str(value),now)
            except (ValueError,KeyError,TypeError,IndexError,OverflowError) as exc:
                self.ignored+=1;self.reason=f'{b.topic}: 해석 불가 ({type(exc).__name__})'

    def clock(self, value, now):
        t=float(value['sec'])+float(value['nanosec'])*1e-9
        if not math.isfinite(t):raise ValueError('clock')
        if self.sim_time is not None and t < self.sim_time-1e-6:
            self.records.clear();self.active=None;self.retired.clear();self.ambiguous=False;self.epoch+=1
            self.global_amr='미수신';self.reason='시뮬레이션 시간 초기화 · 이전 결과 삭제, B 신호 대기'
            self.amrs.clear()
        self.sim_time=t;self.clock_received=now

    @staticmethod
    def identity(data):
        values=tuple(data[k] for k in ('amr','order','cycle'))
        if any(isinstance(v,(dict,list,bool)) or v is None or str(v)=='' for v in values):raise ValueError('identity')
        return tuple(str(v) for v in values)

    def station(self, data, now):
        if data.get('station')!='B':return
        key=self.identity(data)
        if key in self.retired:self.ignored+=1;return
        if self.active is not None and self.active!=key:
            if not self.records[self.active]['ended']:
                self.ambiguous=True;self.reason='서로 다른 B 작업 식별자 수신 · 차량 없는 응답 배분 중지'
                return
            self.retired.add(self.active)
        if key not in self.records:
            from .fleet import vehicle_color
            self.records[key]={'id':key[1], 'cycle':key[2], 'amr':key[0], 'color':vehicle_color(len(self.records)),
                'phase':'WAITING','last':now,'state':'BLOCKED','detail':'B 도킹 신호 확인 · 다음 명령 대기',
                'devices':{k:{'task':'미수신','state':'미수신'} for k in KEYS.values()},
                'rails':{s:{'position':'미확인','target':'—','state':'미수신'} for s in SIDES},
                'pending':{},'results':{},'release':False,'ended':False,'verified':False}
        self.active=key
        if not self.ambiguous:self.reason='수신 명령·응답 기준 관측 · 한 차량·한 사이클'

    def current(self):
        return self.records.get(self.active) if not self.ambiguous else None

    def release(self, data, now):
        r=self.current()
        if not r or self.identity(data)!=self.active or data.get('station')!='B':self.ignored+=1;return
        if all(data.get(k) is True for k in ('work_complete','robots_clear','load_retained','route_clear')):
            r.update(release=True,phase='EXIT',last=now,state='RUNNING',detail='B 출발 허가 수신 · 실제 출차 완료와 별개')

    def amr(self, text, now):
        self.global_amr=text
        r=self.current()
        if not r:return
        if text=='fault':r.update(state='ERROR',detail='AMR fault',last=now)
        elif text in ('undocked','placed','charging'):
            if not r['release']:
                self.reason=f'AMR {text} 수신 · 이 연결에서 출차 허가를 보지 못해 차량 결과 연결 불가'
                self.ignored+=1;return
            phase={'undocked':'EXIT','placed':'PLACED','charging':'COMPLETE'}[text]
            r.update(phase=phase,last=now,state='COMPLETE' if text=='charging' else 'RUNNING',
                     detail={'undocked':'언도크 관측 · 차량 출차 중','placed':'차량 출고 완료 · 빈 AMR 충전 복귀 중',
                             'charging':'빈 AMR 충전 칸 주차 · 전체 사이클 종료'}[text],ended=text=='charging')
            if text=='charging':
                r['verified']=all(r['results'].get((f'fasten_{s}',w+':tighten'))=='done'
                                  for s,ws in (('left',('FL','RL')),('right',('FR','RR'))) for w in ws)
                if not r['verified']:r['detail']+=' · 체결 응답 일부 미관측, 전체 품질 확인 불가'

    def device(self, name, text, now):
        r=self.current()
        if not r or r['ended']:self.ignored+=1;return
        actor,direction=name.split('.')
        parts=text.split(':')
        if len(parts)<2:raise ValueError('format')
        wheel,step=parts[:2];kind,side=actor.split('_');cmd=wheel+':'+step
        if kind=='rail':valid=wheel in ('P+','P0','P-') and step=='move'
        else:valid=wheel in (('FL','RL') if side=='left' else ('FR','RR')) and step in (MOUNT if kind=='mount' else ('tighten','reload'))
        if not valid:raise ValueError('contract')
        state=r['rails'][side] if kind=='rail' else r['devices'][KEYS[actor]]
        if direction=='cmd':
            if len(parts)!=2:raise ValueError('cmd')
            if actor in r['pending'] and r['pending'][actor]!=cmd:
                self.ignored+=1;self.reason=f'{actor}: 진행 명령과 다른 명령 수신 · 기존 응답 연결 유지';return
            r['pending'][actor]=cmd
            state['state']='RUNNING'
            if kind=='rail':state['target']=wheel
            else:state['task']=wheel+' · '+LABELS[step]
            phase=self.command_phase(kind,wheel,step,r)
            if phase is not None:r['phase']=phase
            r.update(last=now,state='RUNNING',detail=f'{actor} · {cmd} 명령 관측 · 완료 응답 대기')
        elif direction=='state':
            if r['pending'].get(actor)!=cmd:self.ignored+=1;return
            result=parts[2] if len(parts)>2 else ''
            if result not in ('done','fail','busy'):raise ValueError('result')
            if result=='fail' and len(parts)<4:raise ValueError('reason')
            state['state']={'done':'COMPLETE','fail':'ERROR','busy':'BLOCKED'}[result]
            if result=='busy':
                r.update(last=now,detail=f'{actor} · busy 응답 · 재전송 대기');return
            del r['pending'][actor]
            r['results'][(actor,cmd)]=result
            if kind=='rail' and result=='done':state['position']=wheel;state['target']='—'
            r.update(last=now,detail=f'{actor} · {text}',state='ERROR' if result=='fail' else ('RUNNING' if r['pending'] else 'BLOCKED'))

    @staticmethod
    def command_phase(kind,wheel,step,r):
        if r['release']:return None
        # A judge observation may overlap the next carriage movement; do not
        # move the display backwards just because its delayed cmd was seen.
        if step=='judge':return None
        if kind=='rail':return {'P+':'RAIL_PLUS','P0':'RAIL_ZERO','P-':'RAIL_MINUS'}[wheel]
        if kind=='fasten':return 'RELOAD' if step=='reload' else ('PARALLEL' if wheel.startswith('F') else 'REAR_FASTEN')
        return 'PARALLEL' if wheel.startswith('R') else ('FRONT_PICK' if step in MOUNT[:3] else 'FRONT_MOUNT')

    def amr_feedback(self, data, now):
        for a in data['amrs']:
            self.amrs[str(a['amr'])]={**a,'seen':now}

    def amr_rows(self, now):
        """AMR마다 한 줄: 이름, 차(order), 과정(경로 단계 n/N), 위치, 속도, 리프트, 안전, 몇 초 전."""
        rows=[]
        for name in sorted(self.amrs):
            a=self.amrs[name]
            rows.append({'amr':name,'order':a.get('order') or '—','step':a.get('step','?'),
                         'progress':f"{min(a.get('index',0)+1,a.get('total',0))}/{a.get('total',0)}",
                         'where':'B 작업 구역' if a.get('in_cell') else f"x {a.get('x',0):+.2f} · y {a.get('y',0):+.2f}",
                         'speed':a.get('speed',0.),'lift':a.get('lift',0.),'safety':a.get('safety') or '—',
                         'done':bool(a.get('done')),'age':now-a['seen'],'stale':now-a['seen']>3})
        return rows

    def snapshot(self, now):
        rows=[]
        for r in self.records.values():
            from .fleet import phase_region
            stale=self.clock_received is None or now-self.clock_received>5
            has_error=any(d['state']=='ERROR' for d in (*r['devices'].values(),*r['rails'].values()))
            rows.append({**{k:r[k] for k in ('id','color','phase','state','devices','rails')},
                'state':'ERROR' if has_error else r['state'],
                'phase_status':'OBSERVED','region':'CELL' if r['phase']=='WAITING' else phase_region(r['phase']), 'age':now-r['last'],
                'detail':r['detail']+(' · /clock 미수신·중단: 마지막 관측 유지' if stale else ''),
                'stale':stale,'cycle':r['cycle'], 'ambiguous':self.ambiguous})
        return rows
