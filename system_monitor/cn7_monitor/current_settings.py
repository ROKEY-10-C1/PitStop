"""Current-only persisted signals and an inventory shared by settings UI and ROS worker."""
from dataclasses import asdict,replace
from pathlib import Path
import json,hashlib
from .model import load_config,Binding

def save_current_config(path,bindings):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    if path.exists() and json.loads(path.read_text(encoding='utf-8-sig')).get('version')==1:
        data=path.read_bytes();backup=path.with_name(path.name+'.legacy-'+hashlib.sha256(data).hexdigest()[:8]+'.bak')
        if not backup.exists():backup.write_bytes(data)
    current=[b for b in bindings if b.id.startswith('wire.')]
    for b in current:b.validate()
    temp=path.with_suffix(path.suffix+'.tmp')
    temp.write_text(json.dumps({'version':2,'bindings':[asdict(b) for b in current]},ensure_ascii=False,indent=2),encoding='utf-8')
    load_config(temp);temp.replace(path)

def load_current_config(path,migrate=False):
    path=Path(path);bindings=load_config(path)
    bindings=[b if b.id.startswith('wire.') else replace(b,topic='',message_type='',enabled=False) for b in bindings]
    if migrate and json.loads(path.read_text(encoding='utf-8-sig')).get('version')==1:
        save_current_config(path,bindings)
    return bindings

def subscription_inventory(bindings,position_bindings,analysis_bindings):
    """Deduplicate in exactly the same priority order as ROS worker subscriptions."""
    result={}
    for items,source in ((bindings,'공정 설정'),(position_bindings,'지도 위치'),(analysis_bindings,'액추에이터 수집')):
        for b in items:
            if not b.configured:continue
            key=(b.topic,b.message_type)
            if key not in result:result[key]={'binding':b,'sources':[]}
            if source not in result[key]['sources']:result[key]['sources'].append(source)
    return list(result.values())

def telemetry_binding(subscription,index):
    suffix=subscription.topic.rsplit('/',1)[-1]
    group={'joint_states':'로봇 관절','feedback':'로봇 위치·피드백','events':'공정 이벤트'}.get(suffix,'수집 신호')
    return Binding(id='derived.'+str(index),label=group,group=group,topic=subscription.topic,message_type=subscription.message_type,
                   mode='text',field='원본 메시지',reliability=subscription.reliability,durability=subscription.durability,depth=subscription.depth)

def settings_inventory(bindings,position_bindings,analysis_bindings):
    effective=subscription_inventory(bindings,position_bindings,analysis_bindings)
    rows=[];shown=set()
    for b in bindings:
        if not b.id.startswith('wire.'):continue
        item=next((i for i in effective if (i['binding'].topic,i['binding'].message_type)==(b.topic,b.message_type)),None) if b.configured else None
        rows.append({'binding':b,'edit_id':b.id,'sources':item['sources'] if item else ['공정 설정'],'active':b.configured})
        if item:shown.add((b.topic,b.message_type))
    for i,item in enumerate(effective):
        b=item['binding'];key=(b.topic,b.message_type)
        if key in shown:continue
        shown.add(key)
        binding=b if isinstance(b,Binding) else telemetry_binding(b,i)
        rows.append({'binding':binding,'edit_id':None,'sources':item['sources'],'active':True})
    return rows

def signal_title(binding):
    labels={'wire.station':'차량 도킹·작업 식별','wire.amr':'차량 도킹·언도크 상태','wire.release':'차량 출발 허가',
            'wire.amr_fb':'차량 주행·실제 출발 확인','wire.clock':'시뮬레이션 시각'}
    if binding.id in labels:return labels[binding.id]
    if binding.id.startswith('wire.'):
        name,direction=binding.id[5:].split('.')
        kind,side=name.split('_')
        return ('좌측' if side=='left' else '우측')+' '+{'mount':'장착 로봇','fasten':'체결 로봇','rail':'장착 레일'}[kind]+' '+('명령' if direction=='cmd' else '응답')
    return binding.label
