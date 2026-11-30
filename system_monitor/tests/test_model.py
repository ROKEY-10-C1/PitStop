import json
from dataclasses import replace
from pathlib import Path
import tempfile
import unittest
from cn7_monitor.model import Binding, Store, defaults, field_at, save_config, load_config

def bound(key='done', **kwargs):
    return Binding(key, key, 'test', topic='/test', message_type='std_msgs/msg/Bool', **kwargs)

class ModelTests(unittest.TestCase):
    def test_nested_fields(self):
        self.assertTrue(field_at({'wheels':[{'done':True}]}, 'wheels[0].done'))
        with self.assertRaises(ValueError): field_at({}, '__import__(x)')

    def test_unknown_and_expiry(self):
        s=Store([bound()]);self.assertEqual(s.status('done',0)[0],'UNKNOWN')
        s.apply('/test','std_msgs/msg/Bool',{'data':True},0)
        self.assertEqual(s.status('done',1)[0],'TRUE')
        self.assertEqual(s.status('done',6)[0],'STALE')

    def test_bool_not_integer(self):
        s=Store([bound()]);s.apply('/test','std_msgs/msg/Bool',{'data':1},0)
        self.assertEqual(s.status('done',0)[0],'FALSE')

    def test_invalid_field_clears_success(self):
        s=Store([bound()]);s.apply('/test','std_msgs/msg/Bool',{'data':True},0)
        s.apply('/test','std_msgs/msg/Bool',{},1)
        self.assertEqual(s.status('done',1)[0],'ERROR')

    def test_json_and_filter(self):
        s=Store([bound(json_payload=True,field='done',filters={'zone':2})])
        s.apply('/test','std_msgs/msg/Bool',{'data':json.dumps({'done':True,'zone':1})},0)
        self.assertEqual(s.status('done',0)[0],'UNKNOWN')
        s.apply('/test','std_msgs/msg/Bool',{'data':json.dumps({'done':True,'zone':2})},1)
        self.assertEqual(s.status('done',1)[0],'TRUE')

    def context_store(self):
        bindings=[bound('cycle_id',mode='text',field='cycle'),bound('vehicle_id',mode='text',field='car'),
                  bound(latch=True,filters={'cycle':'$cycle_id','car':'$vehicle_id'})]
        return Store(bindings)

    def test_cycle_change_invalidates(self):
        s=self.context_store();s.apply('/test','std_msgs/msg/Bool',{'cycle':'1','car':'A','data':True},0)
        self.assertEqual(s.status('done',0)[0],'TRUE')
        s.apply('/test','std_msgs/msg/Bool',{'cycle':'2','car':'A','data':False},1)
        self.assertEqual(s.status('done',1)[0],'FALSE')

    def test_context_expiry_clears_latch(self):
        s=self.context_store();s.apply('/test','std_msgs/msg/Bool',{'cycle':'1','car':'A','data':True},0)
        s.expire_context(6)
        self.assertEqual(s.status('done',6)[0],'UNKNOWN')

    def test_latch_requires_both_identities(self):
        with self.assertRaises(ValueError): bound(latch=True).validate()

    def test_invalid_identity_clears_latch(self):
        s=self.context_store();s.apply('/test','std_msgs/msg/Bool',{'cycle':'1','car':'A','data':True},0)
        s.apply('/test','std_msgs/msg/Bool',{'data':True},1)
        self.assertEqual(s.status('done',1)[0],'UNKNOWN')

    def test_config_roundtrip(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'a.json';save_config(p,defaults())
            self.assertEqual(len(load_config(p)),len(defaults()))

    def test_previous_config_gains_optional_fields(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'a.json';save_config(p,defaults())
            raw=json.loads(p.read_text(encoding='utf-8'))
            raw['bindings']=[b for b in raw['bindings'] if b['id'] not in ('central.work_state','central.detail')]
            p.write_text(json.dumps(raw),encoding='utf-8')
            loaded=load_config(p)
            self.assertEqual(len(loaded),len(defaults()))
            self.assertFalse(next(b for b in loaded if b.id=='central.detail').configured)

    def test_shared_topic_qos_conflict_rejected(self):
        bindings=defaults()
        bindings[0]=replace(bindings[0],topic='/state',message_type='std_msgs/msg/String')
        bindings[1]=replace(bindings[1],topic='/state',message_type='std_msgs/msg/String',depth=2)
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):save_config(Path(d)/'a.json',bindings)

if __name__=='__main__':unittest.main()
