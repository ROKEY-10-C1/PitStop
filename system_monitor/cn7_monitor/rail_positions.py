"""Measured carriage offsets → robot world X. Map calibration is approximate, explicit and editable."""
from copy import deepcopy
import json,math
from .model import Binding,field_at

ACTORS=tuple(f'{kind}_{side}' for kind in ('mount','fasten') for side in ('left','right'))

def number(value):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):raise ValueError('finite number required')
    return float(value)

def default_map_config():
    return {'schema_version':1,'source_commit':'70d5ed3','stale_after_s':3.,'clock_tolerance_s':2.,
            'dock_world_x_m':2.27,'dock_image_x_px':1001.,'dock_image_y_px':540.,'pixels_per_meter':46.7,
            'side_image_y_px':{'left':442.,'right':638.},
            'actors':{a:{'base_x_m':-.33 if a.startswith('mount') else 2.27,
                         'offset_field':'rail_x' if a.startswith('mount') else 'rail.x'} for a in ACTORS}}

def validate_map_config(raw):
    cfg=deepcopy(raw)
    if cfg.get('schema_version')!=1:raise ValueError('지도 설정 버전은 1이어야 합니다.')
    for k in ('stale_after_s','clock_tolerance_s','pixels_per_meter'):
        if number(cfg[k])<=0:raise ValueError(k+' must be positive')
    for k in ('dock_world_x_m','dock_image_x_px','dock_image_y_px'):number(cfg[k])
    for side in ('left','right'):number(cfg['side_image_y_px'][side])
    for a in ACTORS:
        number(cfg['actors'][a]['base_x_m']);path=cfg['actors'][a]['offset_field']
        if not isinstance(path,str) or not path or len(path)>128:raise ValueError('위치 필드 경로 오류')
    return cfg

class RailPositions:
    def __init__(self,config=None,feedback_config=None,error=None):
        self.config=validate_map_config(config or default_map_config());self.error=error;self.rejected=0
        self.connected=True;self.reset()
        slots=(feedback_config or {}).get('slots',{})
        self.bindings=[];self.topics={}
        for actor in ACTORS:
            base=slots.get(actor,{}).get('base_topic','/'+actor.replace('_','_robot/',1))
            topic=base+'/feedback';self.topics[topic]=actor
            self.bindings.append(Binding(id='map.'+actor,label=actor+' 레일 위치',group='지도 위치',topic=topic,
                message_type='std_msgs/msg/String',field='data',mode='text',reliability='best_effort',durability='volatile',depth=20))
        if len(self.topics)!=4:raise ValueError('위치 피드백 토픽은 장치마다 구분되어야 합니다.')
    def reset(self):self.values={a:None for a in ACTORS}
    def handles(self,topic,typ):return topic in self.topics and typ=='std_msgs/msg/String'
    def apply(self,topic,typ,payload,now,clock=None):
        if not self.handles(topic,typ):return False
        if self.error:return True
        try:
            actor=self.topics[topic];data=json.loads(payload['data'])
            if not isinstance(data,dict) or data.get('slot') not in (None,actor):raise ValueError('slot mismatch')
            try:offset=field_at(data,self.config['actors'][actor]['offset_field'])
            except (KeyError,IndexError,TypeError):return True  # not bound/ready: no position was published
            if offset is None:return True
            offset=number(offset);stamp=number(data['t']) if data.get('t') is not None else None
            if stamp is not None and clock is not None and abs(stamp-clock)>self.config['clock_tolerance_s']:raise ValueError('clock mismatch')
            old=self.values[actor]
            if old and stamp is not None and old['t'] is not None and stamp<old['t']-1e-6:raise ValueError('late position')
            base=number(self.config['actors'][actor]['base_x_m'])
            self.values[actor]={'offset_m':offset,'world_x_m':base+offset,'t':stamp,'received':now,'topic':topic}
        except (KeyError,IndexError,TypeError,ValueError,OverflowError):self.rejected+=1
        return True
    def snapshot(self,now):
        return {a:(None if v is None else {k:x for k,x in v.items() if k!='received'}|
                  {'age_s':max(0,now-v['received']),'stale':not self.connected or now-v['received']>self.config['stale_after_s']})
                for a,v in self.values.items()}
