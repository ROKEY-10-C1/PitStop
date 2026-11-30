"""Per-vehicle observations. Unidentified messages cannot select a vehicle."""
from dataclasses import dataclass
import json
from .model import Store, field_at

PALETTE=['#f87171','#3b82f6','#facc15','#4ade80','#fb923c','#38bdf8']
def vehicle_color(index):
    return PALETTE[index % len(PALETTE)]

def phase_region(phase):
    if phase in ('FRONT_PICK','RAIL_PLUS','FRONT_MOUNT','RAIL_ZERO','PARALLEL','RELOAD','RAIL_MINUS','REAR_FASTEN'):
        return 'CELL'
    if phase == 'PLACED': return 'DONE'
    if phase == 'COMPLETE': return 'CHARGE'
    return {'WAITING':'WAIT','MOVE_ZONE1':'ZONE1','FRONT_MOUNT':'ZONE1','ZONE1':'ZONE1',
            'MOVE_ZONE2':'ZONE2','FRONT_FASTEN':'ZONE2','REAR_MOUNT':'ZONE2','ZONE2':'ZONE2',
            'MOVE_ZONE3':'ZONE3','REAR_FASTEN':'ZONE3','ZONE3':'ZONE3',
            'EXIT':'DONE','COMPLETE':'DONE'}.get(phase)

@dataclass
class Vehicle:
    id:str
    color:str
    store:Store
    last:float=0
    cycle:object=None
    retired:object=None

class Fleet:
    def __init__(self,bindings):
        self.bindings=list(bindings);self.vehicles={};self.unrouted=0;self.reason=''

    def identity(self,topic,typ,payload):
        found={}
        for b in self.bindings:
            if not b.configured or (b.topic,b.message_type)!=(topic,typ):continue
            try:
                data=json.loads(payload['data']) if b.json_payload else payload
                if b.id in ('vehicle_id','cycle_id'):
                    value=field_at(data,b.field);value=b.value_map.get(str(value),value)
                    if value not in (None,'') and not isinstance(value,(dict,list,bool)):found[b.id]=value
                for path,value in b.filters.items():
                    if value in ('$vehicle_id','$cycle_id'):
                        read=field_at(data,path)
                        if read not in (None,'') and not isinstance(read,(dict,list,bool)):found[value[1:]]=read
            except (ValueError,TypeError,KeyError,IndexError):continue
        return found

    def apply(self,topic,typ,payload,now):
        ids=self.identity(topic,typ,payload);vehicle=ids.get('vehicle_id');cycle=ids.get('cycle_id')
        if vehicle is None or cycle is None:
            self.unrouted+=1;self.reason='차체 ID와 공정 ID가 없는 메시지는 여러 차량에 배분할 수 없습니다.';return None
        key=str(vehicle)
        if key not in self.vehicles:
            if len(self.vehicles)>=64:
                self.unrouted+=1;self.reason='동시 표시 한도 64대 · 연결을 초기화해 주세요.';return None
            self.vehicles[key]=Vehicle(key,vehicle_color(len(self.vehicles)),Store(self.bindings),retired=set())
        record=self.vehicles[key]
        # A late packet from an already retired cycle must not revive old work.
        cycle_key=str(cycle)
        if cycle_key in record.retired:
            self.unrouted+=1;self.reason='종료된 이전 공정 ID의 지연 메시지를 무시했습니다.';return None
        if record.cycle is not None and cycle_key!=str(record.cycle):
            record.retired.add(str(record.cycle))
        record.cycle=cycle
        # Identity fields may arrive via filters rather than dedicated bindings.
        from .model import Observation
        for name in ('cycle_id','vehicle_id'):
            binding=record.store.by_id[name]
            if not (binding.topic==topic and binding.message_type==typ and binding.configured):
                old=record.store.states[name]
                if old.value!=ids[name]:record.store.invalidate('차체/공정 ID 변경')
                record.store.states[name]=Observation(value=ids[name],received=now,count=old.count+1)
        record.store.apply(topic,typ,payload,now);record.last=now
        return record

    def expire(self,now):
        for record in self.vehicles.values():record.store.expire_context(now)

    def snapshot(self,now):
        rows=[]
        for record in self.vehicles.values():
            store=record.store;state,phase=store.status('phase',now)
            ws,work=store.status('central.work_state',now)
            ds,detail=store.status('central.detail',now)
            rows.append({'id':record.id,'color':record.color,'phase':phase if state=='VALUE' else None,
                         'phase_status':state,'state':work if ws=='VALUE' else '상태 미수신',
                         'detail':detail if ds=='VALUE' else '상태 설명 미수신',
                         'age':now-record.last,'region':phase_region(phase) if state=='VALUE' else None,
                         'devices':{key:{'task':store.status(key+'.task',now)[1], 'state':store.status(key+'.state',now)[1]} for key in ('ml','mr','fl','fr')},
                         'rails':{side:{k:store.status('rail.'+side+'.'+k,now)[1] for k in ('position','target','state')} for side in ('left','right')}})
        return rows
