"""JointState normalization shared by live ROS and MCAP; names precede indices."""
import math
import re
from collections import Counter

def stamp_seconds(stamp):
    if not isinstance(stamp,dict):raise ValueError('JointState header.stamp가 없습니다.')
    sec,nsec=stamp.get('sec'),stamp.get('nanosec')
    if isinstance(sec,bool) or isinstance(nsec,bool) or not isinstance(sec,int) or not isinstance(nsec,int) or sec<0 or not 0<=nsec<1000000000:
        raise ValueError('JointState Timestamp 형식·단위가 잘못되었습니다.')
    return sec+nsec*1e-9

def joint_fields(names,arrays,expected):
    names=list(names)
    if any(not isinstance(n,str) or not n for n in names):raise ValueError('잘못된 관절 이름입니다.')
    expected=list(expected);out={'joint_names':expected,'raw_joint_names':names,
                               'effort_status':'missing' if 'effort' not in arrays else 'empty',
                               'effort_source':'sensor_msgs/msg/JointState.effort',
                               'effort_quantity':'unverified_joint_effort','effort_unit':'unverified'}
    counts=Counter(names);resolved={}
    for name in expected:
        actual=name
        if name not in counts:
            # Both spellings were verified in the actual CN7 MCAPs. Resolve by
            # explicit name, never by array order or the first six DOFs.
            match=re.fullmatch(r'joint_?([1-6])',name)
            alternate=('joint'+match[1] if '_' in name else 'joint_'+match[1]) if match else None
            if alternate in counts:actual=alternate
        if counts[actual]>1:raise ValueError('분석 대상 팔 관절 이름이 중복되어 식별할 수 없습니다: '+actual)
        if counts[actual]==1:resolved[name]=actual
    missing=[name for name in expected if name not in resolved]
    out['joint_name_map']=resolved
    out['ignored_duplicate_joint_names']=[name for name,count in counts.items() if count>1 and name not in resolved.values()]
    for field,vector,mapping,scale in [('position','q_deg','joint_positions_deg',180/math.pi),('velocity','dq_deg_s','joint_velocities_deg_s',180/math.pi),('effort','joint_torque_nm','joint_efforts',1.)]:
        values=list(arrays.get(field,[]))
        if not values:continue
        if len(values)!=len(names):
            if field=='effort':out['effort_status']='invalid_length';continue
            raise ValueError(field+' 배열 길이가 관절 이름 수와 다릅니다.')
        found={}
        for name in expected:
            if name not in resolved:continue
            try:value=float(values[names.index(resolved[name])])*scale
            except (ValueError,TypeError):continue
            if math.isfinite(value):found[name]=value
        if found:out[mapping]=found
        if field=='effort':
            out['effort_status']=('all_zero' if all(v==0 for v in found.values()) else 'valid') if found else 'unidentified'
        if len(expected)==6 and all(name in found for name in expected):out[vector]=[found[name] for name in expected]
    return out,missing
