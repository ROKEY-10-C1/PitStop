import io
import base64
import hashlib
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from cn7_monitor.remote_isaac.client import RemoteExperiments,config,analysis,Transport
from cn7_monitor.remote_isaac.adapter import apply,fixed_seed
from cn7_monitor.remote_isaac import agent
from cn7_monitor.actuator_web.server import Store


class SeedFixture:
    def build(self):
        import secrets
        seed=secrets.randbits(31)
        return seed


class RemoteExperimentTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.store=Store(Path(self.tmp.name)/'db.sqlite3')
    def test_config_cannot_supply_ssh_options_or_commands(self):
        for host in ('-oProxyCommand=evil','host; touch file','user@host','x\nwhoami'):
            with self.assertRaises(ValueError):config({'host':host})
        self.assertNotIn('command',config({'host':'isaac-pc','command':'evil'}))
        self.assertEqual(config({'host':'10.10.0.2','user':'rokey'})['port'],22)
        with self.assertRaises(ValueError):config({'port':70000})
    def test_seed_override_is_local_and_guarded(self):
        replacement=fixed_seed(SeedFixture.build,42)
        self.assertEqual(replacement(SeedFixture()),42)
        self.assertIsNot(replacement.__code__,SeedFixture.build.__code__)
        with self.assertRaises(RuntimeError):fixed_seed(lambda _:0,42)
    def test_parameter_readback_and_other_joints_unchanged(self):
        class View:
            def __init__(self):self.values=np.array([[10.,20.,30.,40.,50.,60.]],np.float32)
            def get_dof_stiffnesses(self):return self.values.copy()
            def set_dof_stiffnesses(self,values,indices):self.values=values.copy()
        view=View();manifest={'joints':[dict(name='joint_2',index=1,parameters=[dict(name='stiffness',value=20.,writable=True,unit='API')])]}
        result=apply(view,manifest,dict(joint='joint_2',parameter='stiffness',value=25))
        self.assertEqual(result['readback'],25)
        np.testing.assert_array_equal(view.values,[[10,25,30,40,50,60]])
        with self.assertRaises(RuntimeError):apply(view,manifest,dict(joint='joint_2',parameter='new_control',value=1))
    def test_no_ssh_job_without_configuration_or_profile(self):
        remote=RemoteExperiments(self.store,Path(self.tmp.name)/'config.json')
        with self.assertRaises(ValueError):remote.start({'action':'probe'})
        remote.configure({'host':'test-fixture'})
        with self.assertRaises(ValueError):remote.start({'action':'run','robot':'fasten_left','seed':42,'idle_confirmed':True})
        with self.assertRaises(ValueError):remote.start({'action':'shell','command':'evil'})
    def test_actual_probe_state_does_not_claim_isaac_executed(self):
        class Wire:
            def call(self,cfg,req,receive):receive({'state':'environment_checked','environment':{'hostname':'fixture','isaac_execution_verified':False}})
            def close(self):pass
        remote=RemoteExperiments(self.store,Path(self.tmp.name)/'config.json',transport=Wire())
        remote.configure({'host':'fixture'});remote.start({'action':'probe'})
        until=time.monotonic()+2
        while remote.active and time.monotonic()<until:time.sleep(.01)
        self.assertIsNone(remote.active)
        self.assertFalse(remote.snapshot()['environment']['isaac_execution_verified'])
        self.assertIsNone(remote.profile)
    def test_connection_failure_is_explicit(self):
        class Wire:
            def call(self,*args):raise RuntimeError('fixture SSH unavailable')
            def close(self):pass
        remote=RemoteExperiments(self.store,Path(self.tmp.name)/'config.json',transport=Wire())
        remote.configure({'host':'fixture'});remote.start({'action':'probe'})
        until=time.monotonic()+2
        while remote.active and time.monotonic()<until:time.sleep(.01)
        status=remote.snapshot();self.assertEqual(status['tasks'][0]['state'],'failed')
        self.assertIn('SSH unavailable',status['tasks'][0]['error'])
        self.assertIsNone(status['profile'])
    def test_only_real_observed_metrics_and_zero_baseline_percentage(self):
        def record(speed):return self.store.put('imported',dict(name='isolated measurement fixture',robot='fasten',telemetry=[dict(t=i*.1,side='fasten_left',q_deg=[i]*6,dq_deg_s=[speed]*6) for i in range(5)]))['id']
        a,b=record(0),record(2)
        result=analysis(self.store,dict(before=a,after=b,robot='fasten_left',joint='joint_1'))
        velocity=result['metrics'][1]
        self.assertEqual(velocity['before'],0);self.assertEqual(velocity['after'],2);self.assertIsNone(velocity['percent'])
        self.assertFalse(result['same_initial_fingerprint'])
        self.assertTrue(all('q_target_deg' not in p for s in result['series'] for p in s['points']))
        self.assertEqual(result['series'][0]['points'][0]['t'],0)
        self.assertEqual(result['series'][1]['points'][1]['accel_deg_s2'],0)
    def test_summary_records_never_create_joint_data(self):
        ids=[self.store.put('imported',{'name':'summary','robot':'all','telemetry':[]})['id'] for _ in range(2)]
        r=analysis(self.store,dict(before=ids[0],after=ids[1],robot='mount_left',joint='joint_1'))
        self.assertTrue(all(not s['points'] for s in r['series']))
        self.assertTrue(all(m['before'] is None and m['after'] is None for m in r['metrics']))
    def test_agent_rejects_commands_and_path_traversal(self):
        with self.assertRaises(ValueError):agent.main({'action':'shell','command':'evil'},'')
        with self.assertRaises(ValueError):agent.job_path('../../etc')

    def test_invalid_remote_settings_do_not_break_existing_analysis(self):
        path=Path(self.tmp.name)/'broken.json';path.write_text('not json')
        remote=RemoteExperiments(self.store,path)
        self.assertIsNotNone(remote.snapshot()['config_error'])
        self.assertEqual(remote.snapshot()['config']['host'],'')

    def test_real_mcap_codec_roundtrip_after_mock_remote_run(self):
        from test_mcap_import import McapTests
        bag=McapTests().bag(McapTests().records()).getvalue();sha=hashlib.sha256(bag).hexdigest()
        profile={'robot':'mount_left','seed':42,'fingerprint':'isolated-fixture','joints':[{'name':f'joint_{i}','index':i-1,'parameters':[]} for i in range(1,7)]}
        class Wire:
            def call(self,cfg,req,receive):
                if req['action']=='artifact':return receive(dict(content_b64=base64.b64encode(bag).decode(),sha256=sha))
                manifest={**profile,'applied':None}
                receive(dict(state='completed',outcome={'manifest':manifest,'result':{'end':'route_done'},
                             'artifacts':[] if req['action']=='inspect' else [dict(name='fixture.mcap',sha256=sha)],
                             'original_layers_unchanged':True,'environment':{'project_commit':'fixture'}}))
            def close(self):pass
        remote=RemoteExperiments(self.store,Path(self.tmp.name)/'settings.json',transport=Wire());remote.configure({'host':'fixture'})
        def wait():
            until=time.monotonic()+3
            while remote.active and time.monotonic()<until:time.sleep(.01)
            self.assertIsNone(remote.active)
        remote.start(dict(action='inspect',robot='mount_left',seed=42,idle_confirmed=True));wait()
        remote.start(dict(action='run',robot='mount_left',seed=42,idle_confirmed=True));wait()
        task=remote.snapshot()['tasks'][-1];self.assertEqual(task['state'],'completed',task)
        record=self.store.get(task['record_ids'][0])
        self.assertEqual(record['remote_experiment']['source_sha256'],sha)
        saved=Path(self.tmp.name)/'remote_experiment_data'/record['remote_experiment']['local_mcap']
        self.assertEqual(hashlib.sha256(saved.read_bytes()).hexdigest(),sha)
        self.assertAlmostEqual(next(p for p in record['telemetry'] if 'q_deg' in p)['q_deg'][0],180.)


if __name__=='__main__':unittest.main()
