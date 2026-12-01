"""Offline, read-only import of CN7 ROS2 CDR MCAP; no ROS runtime required."""
import math
from pathlib import Path
from .domain import MAX_POINTS
from .importers import import_record, strict_json
from .live import default_config, validate_config, SCALARS, ARRAYS, CMD, STATE

MAX_MCAP_BYTES = 128 * 1024 * 1024


def import_mcap(stream, payload, config=None):
    try:
        from mcap.reader import NonSeekingReader
        from rosbags.typesys import Stores, get_typestore
    except ImportError as exc:
        raise ValueError('MCAP 라이브러리가 없습니다. 이 모니터의 requirements.txt를 설치하세요.') from exc
    robot = payload.get('robot')
    if robot not in ('mount', 'fasten'):
        raise ValueError('장착 또는 체결 로봇을 선택하세요.')
    cfg = validate_config(config or default_config())
    topics = {}
    for slot, spec in cfg['slots'].items():
        if slot.startswith(robot + '_'):
            for suffix in ('cmd', 'state', 'joint_states', 'feedback'):
                topics[spec['base_topic'] + '/' + suffix] = (slot, suffix)
    streams = {s: {'wheel': '?', 'phase': '기록', 'pending': {}} for s in cfg['slots'] if s.startswith(robot + '_')}
    points, phases, ends, warnings = [], [], [], set()
    counts, skipped, first, last, previous, total, decoded_bytes = {}, 0, None, None, None, 0, 0
    types = get_typestore(Stores.ROS2_JAZZY)
    try:
        reader = NonSeekingReader(stream, validate_crcs=True, record_size_limit=64 * 1024 * 1024)
        for schema, channel, message in reader.iter_messages(log_time_order=False):
            total += 1
            decoded_bytes += len(message.data)
            if total > 500000 or decoded_bytes > 256 * 1024 * 1024:
                raise ValueError('기록이 너무 큽니다. 로봇 단계별로 나누어 가져오세요.')
            topic = channel.topic
            if topic not in topics and topic != cfg['events_topic']:
                skipped += 1
                continue
            typ = schema.name if schema else channel.metadata.get('type', '')
            if '/msg/' not in typ and typ.count('/') == 1:
                typ = typ.replace('/', '/msg/')
            if channel.message_encoding != 'cdr' or typ not in ('std_msgs/msg/String', 'sensor_msgs/msg/JointState'):
                skipped += 1
                continue
            t = message.log_time / 1e9
            if previous is not None and t < previous - 2:
                raise ValueError('기록 시각이 되감겼습니다. 실행 하나씩 분리해서 가져오세요.')
            previous = t
            counts[topic] = counts.get(topic, 0) + 1
            first = t if first is None else min(first, t)
            last = t if last is None else max(last, t)
            msg = types.deserialize_cdr(message.data, typ)
            if topic == cfg['events_topic']:
                if typ != 'std_msgs/msg/String':
                    continue
                try:
                    raw = strict_json(msg.data)
                except (ValueError, TypeError):
                    warnings.add('JSON 형식이 아닌 셀 이벤트는 분석에서 제외했습니다.')
                    continue
                if not isinstance(raw, dict):
                    continue
                side = {'left': 'left', 'right': 'right', 'L': 'left', 'R': 'right'}.get(raw.get('side'))
                kind = raw.get('kind', raw.get('robot'))
                if kind is None and raw.get('event') and side:
                    kind = 'mount'
                slot = f'{kind}_{side}'
                if kind != robot or slot not in streams:
                    continue
                p = {'t': t, 'phase': str(raw.get('event', '이벤트')), 'side': slot,
                     'wheel': str(raw.get('wheel', '?'))}
                add_metrics(p, raw)
            else:
                slot, suffix = topics[topic]
                s = streams[slot]
                p = {'t': t, 'phase': s['phase'], 'side': slot, 'wheel': s['wheel']}
                if suffix in ('cmd', 'state'):
                    if typ != 'std_msgs/msg/String':
                        raise ValueError(f'{topic}: String 형식이 필요합니다.')
                    match = (CMD if suffix == 'cmd' else STATE).fullmatch(msg.data)
                    if not match:
                        continue
                    wheel, step = match.group(1, 2)
                    if (wheel in ('FL', 'RL')) != slot.endswith('left'):
                        raise ValueError('바퀴 식별과 로봇 좌우가 다릅니다.')
                    s.update(wheel=wheel, phase=step)
                    p.update(wheel=wheel, phase=step)
                    key = wheel + ':' + step
                    if suffix == 'cmd':
                        s['pending'][key] = t
                    elif match.group(3) in ('done', 'fail'):
                        outcome = msg.data.split(':', 2)[2]
                        ends.append({'slot': slot, 'wheel': wheel, 'step': step, 'result': outcome, 't': t})
                        start = s['pending'].pop(key, None)
                        if start is not None and t >= start:
                            phases.append(dict(name=step, side=slot, wheel=wheel, start=start, end=t, duration=t-start))
                        else:
                            warnings.add('시작 신호가 없는 종료 신호는 단계 시간으로 계산하지 않았습니다.')
                elif suffix == 'joint_states':
                    if typ != 'sensor_msgs/msg/JointState':
                        raise ValueError(f'{topic}: JointState 형식이 필요합니다.')
                    names = list(msg.name)
                    if len(set(names)) != len(names):
                        raise ValueError('중복된 관절 이름이 있습니다.')
                    spec = cfg['slots'][slot]
                    arm = spec['arm_joint_names']
                    if not arm or any(n not in names for n in arm):
                        warnings.add(f'{slot}: 관절 이름이 수집 설정과 달라 각도·속도를 제외했습니다.')
                    else:
                        for source, dest, scale in (('position', 'q_deg', 180/math.pi), ('velocity', 'dq_deg_s', 180/math.pi), ('effort', 'joint_torque_nm', 1)):
                            values = getattr(msg, source)
                            if len(values):
                                if len(values) != len(names):
                                    raise ValueError(f'{source} 배열 길이가 관절 이름 수와 다릅니다.')
                                p[dest] = [float(values[names.index(n)]) * scale for n in arm]
                    spindle = spec['spindle_joint_names']
                    if spindle and all(n in names for n in spindle) and len(msg.velocity) == len(names):
                        p['spindle_rpm'] = [float(msg.velocity[names.index(n)]) * 60/(2*math.pi) for n in spindle]
                else:
                    if typ != 'std_msgs/msg/String':
                        raise ValueError(f'{topic}: String 형식이 필요합니다.')
                    try:
                        raw = strict_json(msg.data)
                    except (ValueError, TypeError):
                        warnings.add('JSON 형식이 아닌 로봇 피드백은 제외했습니다.')
                        continue
                    if not isinstance(raw, dict):
                        continue
                    if raw.get('slot') not in (None, slot):
                        raise ValueError('피드백 slot과 수신 토픽이 다릅니다.')
                    job = raw.get('job')
                    if isinstance(job, str) and CMD.fullmatch(job):
                        p['wheel'], p['phase'] = job.split(':')
                    add_metrics(p, raw)
                    if isinstance(raw.get('ctrl'), dict):
                        add_metrics(p, raw['ctrl'])
            points.append(p)
            if len(points) > MAX_POINTS:
                raise ValueError(f'분석 시점이 {MAX_POINTS:,}개를 넘습니다. 단계별 MCAP으로 나누어 가져오세요.')
    except ValueError:
        raise
    except Exception as exc:
        raise ValueError('MCAP을 읽지 못했습니다. 완전히 저장된 ROS2 CDR MCAP인지 확인하세요.') from exc
    if not points:
        raise ValueError('선택한 로봇의 지원 토픽이 없습니다. 로봇 선택과 수집 설정의 토픽명을 확인하세요.')
    points.sort(key=lambda p: p['t'])
    result = import_record({**payload, 'filename': 'mcap-decoded.json', 'content': __import__('json').dumps({'telemetry': points}, allow_nan=False)})
    result.update(name=Path(str(payload.get('filename', 'record.mcap')).replace('\\', '/')).name[:200], source_format='.mcap',
                  phases=phases, outcome='단계 종료 ' + str(len(ends)) + '건 · 전체 공정 미판정',
                  mcap={'topics': counts, 'skipped_messages': skipped, 'step_results': ends,
                        'time_basis': 'MCAP log_time (기록 시각)', 'start_s': first, 'end_s': last},
                  observation={'partial': True, 'source': 'mcap'})
    result['warnings'] += sorted(warnings) + ['MCAP의 일부 관측 구간입니다. 전체 공정 성공률이나 적용 파라미터는 추정하지 않습니다.']
    if skipped:
        result['warnings'].append(f'선택하지 않은 로봇·지원하지 않는 토픽/형식 {skipped:,}건은 제외했습니다.')
    return result


def add_metrics(point, raw):
    for source, dest in SCALARS.items():
        if raw.get(source) is not None:
            point[dest] = raw[source]
    for key in ARRAYS:
        if raw.get(key) is not None:
            point[key] = raw[key]
