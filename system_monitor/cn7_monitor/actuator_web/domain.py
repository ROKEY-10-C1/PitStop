"""Validation and portable experiment export. No motor commands are executed."""
import json
import math
import re
import shlex
from .catalogue import PARAMETERS, COMMIT

MAX_POINTS=50000
ROBOT_IDS=("mount","fasten")

def finite(value, name="값"):
    if isinstance(value, bool): raise ValueError(f"{name}: 숫자를 입력하세요.")
    try: value=float(value)
    except (TypeError,ValueError): raise ValueError(f"{name}: 숫자를 입력하세요.")
    if not math.isfinite(value): raise ValueError(f"{name}: 유한한 숫자여야 합니다.")
    return value

def validate_parameters(robot, values):
    if robot not in ROBOT_IDS: raise ValueError("장착 또는 체결 로봇을 선택하세요.")
    if not isinstance(values,dict): raise ValueError("파라미터는 객체 형식이어야 합니다.")
    allowed={p['key']:p for p in PARAMETERS[robot]}
    unknown=set(values)-set(allowed)
    if unknown: raise ValueError("알 수 없는 파라미터: "+", ".join(sorted(unknown)))
    result={}
    for key,p in allowed.items():
        v=finite(values.get(key,p['default']),p['name'])
        if not p['min']<=v<=p['max']: raise ValueError(f"{p['name']}: {p['min']}~{p['max']} 범위로 입력하세요.")
        if p['unit']=='회' and not v.is_integer():raise ValueError(f"{p['name']}: 정수를 입력하세요.")
        if p['mode']=='fixed' and v!=p['default']:raise ValueError(f"{p['name']}: 규격 기준값은 변경할 수 없습니다.")
        result[key]=v
    return result

def experiment(payload):
    if not isinstance(payload,dict):raise ValueError("실험 설정 형식을 확인하세요.")
    name=str(payload.get('name','')).strip()
    if not name or len(name)>100:raise ValueError("실험 이름을 1~100자로 입력하세요.")
    robot=payload.get('robot')
    return dict(schema_version=1,name=name,robot=robot,parameters=validate_parameters(robot,payload.get('parameters',{})),
                baseline_parameters=validate_parameters(robot,payload.get('baseline_parameters',{})),
                reason=str(payload.get('reason',''))[:4000], hypothesis=str(payload.get('hypothesis',''))[:4000],
                commit=str(payload.get('commit',COMMIT))[:80], condition=str(payload.get('condition',''))[:1000],
                applied=False, execution_mode="export_only")

def export_config(exp):
    exp=experiment(exp)
    native={}; pending=[]; env={}
    for p in PARAMETERS[exp['robot']]:
        value=exp['parameters'][p['key']]
        if p['key']=='control_hz': converted=1/value
        else:converted=value*p['native_scale']
        item=dict(ui_value=value,ui_unit=p['unit'],native_value=converted,source=p['source'],variable=p['variable'])
        native[p['key']]=item
        # Only changed, already-supported environment variables are advertised as applied.
        if value!=p['default']:
            if p['mode']=='env':env[p['env']]=format(converted,'.12g')
            else:pending.append(p['key'])
    exp.update(native_mapping=native, supported_environment=env, needs_adapter=pending,
               note="파일을 저장해도 로봇에는 적용되지 않습니다. native_mapping은 개발 연결용이며 기존 제어기가 이 JSON을 자동으로 읽지 않습니다.")
    return exp

def launch_guide(payload):
    exported=export_config(payload)
    robot=exported['robot']
    command='"$ISAAC_PYTHON" '
    if robot=='mount':
        command+='wheel_mount_sim/mount_control.py --seed 1 --no-video --out wheel_mount_sim/output/lab_run'
        env={'MOUNT_FIXED':'1',**exported['supported_environment']}
        command=' '.join(f'{k}={shlex.quote(v)}' for k,v in env.items())+' '+command
    else:command+='wheel_fasten_sim/main.py --headless'
    return dict(command=command,needs_adapter=exported['needs_adapter'],
                complete=not exported['needs_adapter'],
                note="저장소 루트의 Ubuntu Bash에서 ISAAC_PYTHON을 설치된 Isaac Sim 실행 파일로 지정한 뒤 사용하세요. 이 화면은 명령을 실행하지 않습니다.")

def validate_pose(payload):
    frame=str(payload.get('frame_id','')).strip()
    if not frame or len(frame)>160:raise ValueError("기준 좌표계 이름을 입력하세요.")
    if payload.get('position_unit','mm') not in ('mm','m'):raise ValueError("위치 단위는 mm 또는 m입니다.")
    if payload.get('rotation_unit','deg') not in ('deg','rad'):raise ValueError("회전 단위는 deg 또는 rad입니다.")
    position=[finite(payload.get(k),k) for k in ('x','y','z')]
    if payload.get('position_unit','mm')=='mm':position=[v/1000 for v in position]
    rotation=[finite(payload.get(k),k) for k in ('roll','pitch','yaw')]
    if payload.get('rotation_unit','deg')=='deg':rotation=[math.radians(v) for v in rotation]
    cr,cp,cy=[math.cos(v/2) for v in rotation];sr,sp,sy=[math.sin(v/2) for v in rotation]
    q=[sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy]
    return dict(frame_id=frame,stamp=str(payload.get('stamp','')).strip(),position_m=position,quaternion_xyzw=q,
                rotation_convention="고정 축 roll(X), pitch(Y), yaw(Z); R = Rz(yaw) Ry(pitch) Rx(roll)",
                world_transform_applied=False, robot_command_sent=False,
                note="좌표 형식만 검사했습니다. 촬영 시각의 좌표 변환과 공구 끝 보정, 로봇 연결은 아직 수행하지 않았습니다.")

def same_conditions(a,b):
    """Unknown is never treated as matched, and imported results are not credited to a slider."""
    fields=('robot','scope','commit','condition','seed','tool')
    differences=[];unknown=[]
    for key in fields:
        x,y=a.get(key),b.get(key)
        if x is None or y is None or x=='' or y=='':unknown.append(key)
        elif x!=y:differences.append(key)
    return dict(differences=differences,unknown=unknown,
                comparable=not differences and not unknown,
                message="조건을 확인한 비교" if not differences and not unknown else "조건이 다르거나 미기록입니다. 단일 파라미터의 효과로 단정하지 마세요.")
