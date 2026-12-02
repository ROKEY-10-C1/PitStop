"""Executed only by the remote Isaac Python in a fresh, disposable experiment.

    adapter.py REQUEST.json

The import hook survives ScriptNode's module reload. It wraps CellPlant.bind,
and replaces only its build method's verified random-seed expression in memory.
The existing scene, planner, IK and motion controllers are otherwise reused.
"""
import ast
import hashlib
import importlib.abc
import importlib.machinery
import inspect
import json
import math
import os
from pathlib import Path
import runpy
import sys
import textwrap

PARAMETERS={'stiffness':('stiffnesses','PhysX API 원시값'),
            'damping':('dampings','PhysX API 원시값'),
            'max_effort':('max_forces','N·m (회전 관절, force drive)'),
            'max_velocity':('max_velocities','rad/s')}


def atomic(path,value):
    path=Path(path);tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False),encoding='utf-8');tmp.replace(path)


def fixed_seed(build,seed):
    tree=ast.parse(textwrap.dedent(inspect.getsource(build)))
    hits=0
    class Seed(ast.NodeTransformer):
        def visit_Assign(self,node):
            nonlocal hits
            if (len(node.targets)==1 and isinstance(node.targets[0],ast.Name) and node.targets[0].id=='seed' and
                isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Attribute) and
                isinstance(node.value.func.value,ast.Name) and node.value.func.value.id=='secrets' and node.value.func.attr=='randbits' and
                len(node.value.args)==1 and isinstance(node.value.args[0],ast.Constant) and node.value.args[0].value==31):
                node.value=ast.Constant(seed);hits+=1
            return node
    tree=Seed().visit(tree)
    if hits!=1:raise RuntimeError('CellPlant.build 시드 설정 코드가 변경되어 실험 어댑터를 적용할 수 없습니다.')
    ns=dict(build.__globals__);exec(compile(ast.fix_missing_locations(tree),'<cn7 experiment fixed seed>','exec'),ns)
    return ns[build.__name__]


def snapshot(plant,request):
    from pxr import UsdPhysics
    import numpy as np
    robot=request['robot'];side='L' if robot.endswith('left') else 'R'
    if robot.startswith('mount'):
        unit=plant.units[side];view=unit.av;root=plant.env.cell.mount_arms[unit.label]['root']
    else:
        root=plant.fasten[side].task.robot;view=plant.env.sim_view.create_articulation_view(root)
    names=list(view.shared_metatype.dof_names)
    arm=[n for n in names if n in ('joint_1','joint_2','joint_3','joint_4','joint_5','joint_6')]
    if len(arm)!=6:raise RuntimeError('실제 관절 이름에서 RS080N의 6개 팔 관절을 확인하지 못했습니다.')
    # Every other robot's initial commanded posture is captured too. These are
    # initial-condition metadata, not measured goal-vs-actual tracking samples.
    initial={f'mount_{s}':list(map(float,plant.units[c].av.get_dof_positions()[0][:6])) for c,s in (('L','left'),('R','right'))}
    for c,s in (('L','left'),('R','right')):
        fview=plant.env.sim_view.create_articulation_view(plant.fasten[c].task.robot)
        initial[f'fasten_{s}']=list(map(float,fview.get_dof_positions()[0][:6]))
    joints=[]
    for name in arm:
        i=names.index(name);prim=None
        for candidate in plant.stage.Traverse():
            if str(candidate.GetPath()).startswith(root+'/') and candidate.GetName()==name:
                prim=candidate;break
        drive=UsdPhysics.DriveAPI.Get(prim,'angular') if prim else None
        mode=str(drive.GetTypeAttr().Get()) if drive else None
        params=[]
        for key,(suffix,unit) in PARAMETERS.items():
            getter=getattr(view,'get_dof_'+suffix,None);setter=getattr(view,'set_dof_'+suffix,None)
            if getter is None:continue
            try:value=float(getter()[0,i])
            except Exception:continue
            if not math.isfinite(value):continue
            params.append(dict(name=key,value=value,unit=unit,writable=bool(setter and drive and mode=='force'),source='PhysX articulation tensor',drive_type=mode))
        joints.append(dict(name=name,index=i,parameters=params))
    return view,dict(robot=robot,prim_path=root,joints=joints,initial_positions_rad=initial,
                     seed=plant.env.seed,drive_units='stiffness/damping은 API 원시값 그대로 읽고 적용하며 USD 단위와 혼용하지 않음')


def apply(view,manifest,change):
    import numpy as np
    joint=next((j for j in manifest['joints'] if j['name']==change['joint']),None)
    if joint is None:raise RuntimeError('조회하지 않은 관절입니다.')
    param=next((p for p in joint['parameters'] if p['name']==change['parameter'] and p['writable']),None)
    if param is None:raise RuntimeError('실제 모델에서 변경 가능하다고 확인된 파라미터가 아닙니다.')
    value=float(change['value'])
    if not math.isfinite(value) or value<0:raise RuntimeError('파라미터 값은 유한한 0 이상의 수여야 합니다.')
    suffix=PARAMETERS[param['name']][0];getter=getattr(view,'get_dof_'+suffix);setter=getattr(view,'set_dof_'+suffix)
    before=getter().copy();values=before.copy();values[0,joint['index']]=value
    if not np.isfinite(np.float32(value)):raise RuntimeError('변경값이 PhysX float32 표현 범위를 벗어납니다.')
    setter(values.astype(np.float32),np.array([0],dtype=np.int32))
    read=getter().copy()
    if not np.allclose(read,values,rtol=1e-5,atol=1e-6):
        setter(before.astype(np.float32),np.array([0],dtype=np.int32))
        raise RuntimeError('적용값을 다시 읽었으나 요청값과 일치하지 않습니다.')
    return dict(joint=joint['name'],parameter=param['name'],before=param['value'],requested=value,readback=float(read[0,joint['index']]),unit=param['unit'])


def install(request):
    class Loader:
        def __init__(self,base):self.base=base
        def create_module(self,spec):return self.base.create_module(spec)
        def exec_module(self,module):
            self.base.exec_module(module)
            cls=module.CellPlant;cls.build=fixed_seed(cls.build,request['seed']);original=cls.bind
            def bind(plant,*args,**kwargs):
                result=original(plant,*args,**kwargs)
                if getattr(plant,'_remote_experiment_bound',False):return result
                try:
                    view,manifest=snapshot(plant,request)
                    manifest['project_commit']=request['project_commit'];manifest['scenario']='existing_cell'
                    manifest['configuration_hash']=request['configuration_hash']
                    signature={k:manifest[k] for k in ('robot','joints','initial_positions_rad','seed','project_commit','configuration_hash')}
                    manifest['fingerprint']=hashlib.sha256(json.dumps(signature,sort_keys=True).encode()).hexdigest()
                    if request.get('expected_fingerprint') and manifest['fingerprint']!=request['expected_fingerprint']:
                        raise RuntimeError('기준 조회와 초기 조건·설정이 달라 실행하지 않습니다. 설정을 다시 조회하세요.')
                    manifest['applied']=apply(view,manifest,request['change']) if request.get('change') else None
                    manifest['parameters_after']=[]
                    for j in manifest['joints']:
                        values=[]
                        for p in j['parameters']:
                            value=float(getattr(view,'get_dof_'+PARAMETERS[p['name']][0])()[0,j['index']])
                            values.append({'name':p['name'],'value':value if math.isfinite(value) else None,'unit':p['unit']})
                        manifest['parameters_after'].append({'name':j['name'],'parameters':values})
                    atomic(request['manifest_path'],manifest)
                    plant._remote_experiment_bound=True
                    if request['mode']=='inspect':sys.stdout.flush();os._exit(0)
                except Exception as error:
                    atomic(request['manifest_path'],{'error':str(error)});sys.stdout.flush();os._exit(2)
                return result
            cls.bind=bind
    class Finder(importlib.abc.MetaPathFinder):
        def find_spec(self,fullname,path=None,target=None):
            if fullname!='cell_runtime.plant':return None
            spec=importlib.machinery.PathFinder.find_spec(fullname,path)
            if spec and spec.loader:spec.loader=Loader(spec.loader)
            return spec
    sys.meta_path.insert(0,Finder())


def main():
    request=json.loads(Path(sys.argv[1]).read_text(encoding='utf-8'))
    sys.path.insert(0,str(Path(request['repo'])/'omnigraph'))
    sys.path.insert(0,request['repo']);install(request)
    sys.argv=[str(Path(request['repo'])/'omnigraph/run_headless.py'),'--build','--t-max',str(request['t_max'])]
    runpy.run_path(sys.argv[0],run_name='__main__')


if __name__=='__main__':main()
