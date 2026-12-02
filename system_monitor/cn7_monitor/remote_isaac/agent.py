"""Trusted helper sent over SSH stdin. Linux only; no network listener.

Only probe, inspect, run, cancel and artifact are accepted. The monitor supplies
JSON data, never a user-written shell command. REQUEST and ADAPTER_SOURCE are
injected by the fixed SSH bootstrap.
"""
import base64
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import signal
import socket
import subprocess
import sys
import time
import uuid

ROOT=Path.home()/'.local/state/cn7_remote_experiments'
ROBOTS=('mount_left','mount_right','fasten_left','fasten_right')


def emit(**value):print(json.dumps(value,ensure_ascii=False,allow_nan=False),flush=True)
def load(path):return json.loads(path.read_text(encoding='utf-8'))
def save(path,value):
    tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False),encoding='utf-8');tmp.replace(path)
def command(args,**kw):return subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=kw.pop('timeout',15),**kw)
def finite(value):
    if isinstance(value,bool):raise ValueError('숫자가 필요합니다.')
    value=float(value)
    if not math.isfinite(value):raise ValueError('유한한 숫자가 필요합니다.')
    return value
def job_path(key):
    if not isinstance(key,str) or not re.fullmatch('[a-f0-9]{32}',key):raise ValueError('실험 식별자가 잘못되었습니다.')
    return ROOT/key


def environment(request):
    if sys.platform!='linux':raise RuntimeError('실행기는 Linux Isaac PC용입니다.')
    cfg=request.get('config',{})
    candidates=[Path(cfg['repo']).expanduser()] if cfg.get('repo') else [Path.home()/'project/cn7-map',Path.home()/'cn7-map']
    repo=next((p.resolve() for p in candidates if (p/'omnigraph/run_headless.py').is_file()),None)
    if repo is None:raise RuntimeError('Isaac PC의 cn7-map 저장소 경로를 확인하지 못했습니다. 원격 설정에 경로를 입력하세요.')
    isaac=Path(cfg.get('isaac_dir') or os.environ.get('ISAAC_SIM') or str(Path.home()/'isaacsim')).expanduser().resolve()
    required=[isaac/'python.sh',isaac/'exts/isaacsim.ros2.bridge/jazzy/lib',repo/'scene/wheel_cell.usda',repo/'wheel_fasten_sim/wheel_fasten_compact.usda',repo/'wheel_mount_sim/config/fixed.json',repo/'omnigraph/tools/cell_sequencer.sh',Path('/opt/ros/jazzy/setup.bash')]
    missing=[str(p) for p in required if not p.exists()]
    if missing:raise RuntimeError('실행 환경 파일이 없습니다: '+', '.join(missing))
    version=(isaac/'VERSION').read_text().strip()[:120] if (isaac/'VERSION').is_file() else None
    commit=command(['git','-C',str(repo),'rev-parse','HEAD']).stdout.strip()
    if not re.fullmatch('[a-f0-9]{40,64}',commit):raise RuntimeError('원격 프로젝트 버전을 확인하지 못했습니다.')
    return repo,isaac,dict(hostname=socket.gethostname(),repo=str(repo),isaac_dir=str(isaac),isaac_version=version,
                          project_commit=commit,environment_files_ok=True,isaac_execution_verified=False,domain_id=101)


def ros_command(code,args=(),**kw):
    fixed='source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=101; exec '+code
    return command(['bash','-c',fixed,'cn7-remote',*map(str,args)],**kw)


def assert_exclusive():
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name)==os.getpid():continue
        try:
            if proc.stat().st_uid!=os.getuid():continue
            cmd=(proc/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')
            if any(s in cmd for s in ('run_headless.py','isaac-sim','isaacsim.simulation_app','remote_isaac_adapter.py')):
                raise RuntimeError('같은 계정의 Isaac 실행이 감지되었습니다. 기존 공정을 종료한 뒤 실험하세요.')
        except (FileNotFoundError,PermissionError,ProcessLookupError):continue
    script="import rclpy,time; rclpy.init(); n=rclpy.create_node('cn7_experiment_preflight'); end=time.monotonic()+2;\nwhile time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)\nprint(len(n.get_publishers_info_by_topic('/clock')));n.destroy_node();rclpy.shutdown()"
    result=ros_command('python3 -c '+shlex.quote(script),timeout=12)
    if result.returncode or not result.stdout.strip().splitlines() or not result.stdout.strip().splitlines()[-1].isdigit():
        raise RuntimeError('ROS2 도메인 101의 기존 /clock 발행자를 확인하지 못해 실행하지 않습니다.')
    if int(result.stdout.strip().splitlines()[-1]):raise RuntimeError('도메인 101에 /clock 발행자가 있어 실험 데이터가 섞일 수 있습니다. 기존 시뮬레이션을 종료하세요.')


def stop(proc):
    if proc is None or proc.poll() is not None:return
    try:os.killpg(proc.pid,signal.SIGINT);proc.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=5)
    except ProcessLookupError:pass


def run(request,source):
    import fcntl
    ROOT.mkdir(parents=True,exist_ok=True)
    with (ROOT/'exclusive.lock').open('w') as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise RuntimeError('다른 원격 실험이 실행 중입니다.')
        repo,isaac,info=environment(request)
        if os.environ.get('CN7_AMR_DRIVE','plan').strip().lower()!='plan':
            raise RuntimeError('초기 구현은 기존 AMR plan 모드와 셀 시퀀서만 지원합니다. ROS 주행용 외부 mission 실행은 확인되지 않았습니다.')
        if request.get('idle_confirmed') is not True:raise ValueError('기존 공정 종료를 확인해야 합니다.')
        assert_exclusive()
        robot=request.get('robot')
        if robot not in ROBOTS:raise ValueError('확인된 로봇 식별자를 선택하세요.')
        seed=request.get('seed')
        if isinstance(seed,bool) or not isinstance(seed,int) or not 0<=seed<2**31:raise ValueError('시드는 0~2^31−1 정수입니다.')
        maximum=finite(request.get('t_max',400))
        if not 0<maximum<=400:raise ValueError('초기 실험의 실행 상한은 400 sim초입니다.')
        job=job_path(request['job_id']);job.mkdir(exist_ok=False)
        adapter=job/'remote_isaac_adapter.py';adapter.write_text(source,encoding='utf-8')
        # Rebuild only the disposable graph layers to compile domain 101. Sources
        # and USD models are referenced; original generated layers are not saved.
        workspace=job/'workspace';workspace.mkdir();scene=workspace/'scene';scene.mkdir()
        for p in repo.iterdir():
            if p.name not in ('scene','.git'): (workspace/p.name).symlink_to(p,target_is_directory=p.is_dir())
        for p in (repo/'scene').iterdir():
            if p.name not in ('cell_scene.usda','cell_overlay.usda','cell_runtime.json'):
                (scene/p.name).symlink_to(p,target_is_directory=p.is_dir())
        original_layers={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (repo/'scene').glob('cell_*') if p.is_file()}
        for p in (repo/'scene/wheel_cell.usda',repo/'wheel_fasten_sim/wheel_fasten_compact.usda'):
            original_layers[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
        signature_env={k:v for k,v in os.environ.items() if k.startswith(('CN7_','MOUNT_')) or k in ('RMW_IMPLEMENTATION','FASTDDS_DEFAULT_PROFILES_FILE','FASTRTPS_DEFAULT_PROFILES_FILE')}
        config_hash=hashlib.sha256((repo/'wheel_mount_sim/config/fixed.json').read_bytes()+
                                  command(['git','-C',str(repo),'diff','--binary','HEAD']).stdout.encode()+
                                  json.dumps({'layers':original_layers,'environment':signature_env,'isaac_version':info['isaac_version']},sort_keys=True).encode()).hexdigest()
        req={**request,'repo':str(repo),'project_commit':info['project_commit'],'configuration_hash':config_hash,
             'manifest_path':str(job/'manifest.json'),'t_max':maximum}
        save(job/'request.json',req)
        env=dict(os.environ)
        for key in ('AMENT_PREFIX_PATH','COLCON_PREFIX_PATH','PYTHONPATH','CMAKE_PREFIX_PATH'):env.pop(key,None)
        env.update(ROS_DISTRO='jazzy',ROS_DOMAIN_ID='101',CN7_ROS_DOMAIN='101',PYTHONUNBUFFERED='1',
                   RMW_IMPLEMENTATION=env.get('RMW_IMPLEMENTATION','rmw_fastrtps_cpp'),
                   CN7_SCENE_DIR=str(scene),CN7_OUT_DIR=str(job/'simulation_output'),MOUNT_FIXED='1',
                   CELL_CONFIG=str(repo/'wheel_mount_sim/config/fixed.json'),CN7_FAKE_ROBOTS='0',
                   CN7_AUTO_RELEASE='none',CN7_OUTLET_DEFECT_SEED=str(seed))
        env['LD_LIBRARY_PATH']=str(isaac/'exts/isaacsim.ros2.bridge/jazzy/lib')+(':'+env['LD_LIBRARY_PATH'] if env.get('LD_LIBRARY_PATH') else '')
        sim=rec=sequencer=None;started=time.monotonic();last=0;manifest_sent=False
        try:
            if request['mode']=='run':
                base='/'+robot.replace('_','_robot/',1)
                topics=[base+'/'+suffix for suffix in ('cmd','state','joint_states','feedback')]+['/clock','/wheel_cell/events']
                recorder_script='source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=101; exec ros2 bag record --storage mcap --use-sim-time --output "$1" '+ ' '.join(map(shlex.quote,topics))
                rec_log=(job/'recorder.log').open('w')
                rec=subprocess.Popen(['bash','-c',recorder_script,'cn7-recorder',str(job/'bag')],stdout=rec_log,stderr=subprocess.STDOUT,start_new_session=True)
                time.sleep(2)
                if rec.poll() is not None:raise RuntimeError('rosbag2 MCAP 기록기를 시작하지 못했습니다. 원격 recorder.log를 확인하세요.')
                seq_env=dict(os.environ,ROS_DOMAIN_ID='101',CN7_ROS_DOMAIN='101')
                seq_log=(job/'sequencer.log').open('w')
                sequencer=subprocess.Popen(['bash',str(repo/'omnigraph/tools/cell_sequencer.sh')],cwd=repo,env=seq_env,
                                           stdout=seq_log,stderr=subprocess.STDOUT,start_new_session=True)
                time.sleep(1)
                if sequencer.poll() is not None:raise RuntimeError('기존 셀 시퀀서를 시작하지 못했습니다. sequencer.log를 확인하세요.')
            with (job/'isaac.log').open('w') as log:
                sim=subprocess.Popen([str(isaac/'python.sh'),str(adapter),str(job/'request.json')],cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                save(job/'process.json',{'pid':sim.pid,'start':Path(f'/proc/{sim.pid}/stat').read_text().split()[21],'adapter':str(adapter)})
                emit(state='initializing',job_id=request['job_id'],detail='기존 Isaac Sim Headless 초기화 중')
                while sim.poll() is None:
                    if sequencer is not None and sequencer.poll() not in (None,0):raise RuntimeError('기존 셀 시퀀서가 실패했습니다. sequencer.log를 확인하세요.')
                    if time.monotonic()-started>2400:raise RuntimeError('실행 시간이 40분을 초과해 종료했습니다.')
                    if (job/'manifest.json').exists() and not manifest_sent:
                        manifest=load(job/'manifest.json')
                        if manifest.get('error'):raise RuntimeError(manifest['error'])
                        emit(state='running' if request['mode']=='run' else 'inspecting',manifest=manifest);manifest_sent=True
                    if time.monotonic()-last>2:
                        emit(state='running' if manifest_sent else 'initializing',job_id=request['job_id'],wall_elapsed_s=round(time.monotonic()-started,1));last=time.monotonic()
                    if (job/'cancel').exists():raise RuntimeError('사용자가 실험을 중단했습니다.')
                    time.sleep(.25)
            stop(rec)
            if not (job/'manifest.json').exists():raise RuntimeError('Isaac 초기화·관절 조회를 완료하지 못했습니다. 원격 isaac.log를 확인하세요.')
            manifest=load(job/'manifest.json')
            if manifest.get('error'):raise RuntimeError(manifest['error'])
            result=None
            for line in (job/'isaac.log').read_text(errors='replace').splitlines():
                if line.startswith('RESULT '):
                    try:result=json.loads(line[7:])
                    except ValueError:pass
            artifacts=[]
            for p in (job/'bag').glob('*.mcap'):
                artifacts.append({'name':p.name,'size':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
            unchanged=all(p and Path(p).exists() and hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in original_layers.items())
            outcome={'manifest':manifest,'result':result,'artifacts':artifacts,'original_layers_unchanged':unchanged,
                     'restoration':'실험 프로세스 종료·PhysX 런타임 소멸, 원본 USD 저장 안 함',
                     'isaac_exit_code':sim.returncode,'environment':{**info,'isaac_execution_verified':sim.returncode==0}}
            save(job/'outcome.json',outcome)
            if sim.returncode or not unchanged:raise RuntimeError('시뮬레이션 실패 또는 원본 레이어 변경 감지. 원격 실험 기록을 확인하세요.')
            if request['mode']=='run' and (not result or result.get('end')!='route_done' or not artifacts):
                raise RuntimeError('정상 공정 완료 또는 MCAP 기록을 확인하지 못했습니다. 실행 로그를 확인하세요.')
            emit(state='completed',job_id=request['job_id'],outcome=outcome)
        finally:stop(sim);stop(rec);stop(sequencer)


def main(request,source):
    action=request.get('action')
    if action=='probe':
        _,_,info=environment(request);emit(state='environment_checked',environment=info);return
    if action in ('inspect','run'):
        request={**request,'mode':action};run(request,source);return
    if action=='cancel':
        job=job_path(request.get('job_id'))
        if not job.is_dir():raise ValueError('실험 기록이 없습니다.')
        (job/'cancel').write_text('cancel');emit(state='cancel_requested');return
    if action=='artifact':
        job=job_path(request.get('job_id'));name=request.get('name')
        if not isinstance(name,str) or Path(name).name!=name:raise ValueError('파일 이름이 잘못되었습니다.')
        path=(job/'bag'/name).resolve()
        if not path.is_relative_to(job.resolve()) or path.suffix!='.mcap' or not path.is_file() or path.stat().st_size>128*1024*1024:
            raise ValueError('가져올 수 있는 128MB 이하 실험 MCAP이 아닙니다.')
        content=path.read_bytes();emit(state='artifact',sha256=hashlib.sha256(content).hexdigest(),content_b64=base64.b64encode(content).decode());return
    raise ValueError('허용하지 않은 원격 동작입니다.')


if __name__=='__main__':
    try:main(REQUEST,ADAPTER_SOURCE)
    except Exception as error:
        try:emit(state='failed',error=str(error))
        except BrokenPipeError:pass
        raise SystemExit(1)
