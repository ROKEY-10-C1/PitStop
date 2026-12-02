import json,tempfile,unittest
from pathlib import Path
from dataclasses import replace
from cn7_monitor.model import defaults,save_config,load_config
from cn7_monitor.current_settings import load_current_config,save_current_config,settings_inventory,subscription_inventory
from cn7_monitor.rail_positions import RailPositions
from cn7_monitor.actuator_web.live import default_config,subscriptions

class CurrentSettingsTests(unittest.TestCase):
    def test_migration_backs_up_old_file_and_removes_55_legacy_entries(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'bindings.json';old=defaults()
            old[0]=replace(old[0],topic='/old/unused',message_type='std_msgs/msg/String')
            index=next(i for i,b in enumerate(old) if b.id=='wire.station')
            old[index]=replace(old[index],topic='/custom/dock')
            save_config(p,old);original=p.read_bytes()
            loaded=load_current_config(p,migrate=True);raw=json.loads(p.read_text(encoding='utf-8'))
            self.assertEqual(raw['version'],2);self.assertEqual(len(raw['bindings']),17)
            self.assertTrue(all(b['id'].startswith('wire.') for b in raw['bindings']))
            self.assertEqual(next(b for b in loaded if b.id=='wire.station').topic,'/custom/dock')
            self.assertFalse(next(b for b in loaded if b.id=='cycle_id').configured)
            backups=list(Path(d).glob('*.bak'));self.assertEqual(len(backups),1);self.assertEqual(backups[0].read_bytes(),original)
            load_current_config(p,migrate=True);self.assertEqual(len(list(Path(d).glob('*.bak'))),1)
    def test_new_file_round_trip(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'current.json';save_current_config(p,defaults())
            loaded=load_current_config(p)
            self.assertEqual(sum(b.configured for b in loaded),17)
            self.assertTrue(all(not b.enabled for b in loaded if not b.id.startswith('wire.')))
    def test_invalid_current_file_rejects_old_ids(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'current.json';save_config(p,defaults())
            raw=json.loads(p.read_text(encoding='utf-8'));raw['version']=2;p.write_text(json.dumps(raw),encoding='utf-8')
            with self.assertRaises(ValueError):load_config(p)
    def test_inventory_matches_runtime_and_effective_qos(self):
        bs=[b for b in defaults() if b.id.startswith('wire.')]
        pos=RailPositions().bindings;analysis=subscriptions(default_config())
        runtime=subscription_inventory(bs,pos,analysis);rows=settings_inventory(bs,pos,analysis)
        self.assertEqual(len(runtime),26);self.assertEqual(len(rows),26)
        self.assertEqual({(i['binding'].topic,i['binding'].message_type) for i in runtime},
                         {(i['binding'].topic,i['binding'].message_type) for i in rows if i['active']})
        self.assertEqual(sum(r['edit_id'] is not None for r in rows),17)
        feedback=next(i for i in runtime if i['binding'].topic=='/mount_robot/left/feedback')
        self.assertEqual(feedback['binding'].depth,20)
        self.assertEqual(feedback['sources'],['지도 위치','액추에이터 수집'])
    def test_disabled_native_topic_does_not_hide_an_active_analysis_subscription(self):
        bs=[replace(b,enabled=False) if b.id=='wire.clock' else b for b in defaults() if b.id.startswith('wire.')]
        runtime=subscription_inventory(bs,RailPositions().bindings,subscriptions(default_config()))
        clock=next(i for i in runtime if i['binding'].topic=='/clock')
        self.assertEqual(clock['sources'],['액추에이터 수집'])
        rows=settings_inventory(bs,RailPositions().bindings,subscriptions(default_config()))
        self.assertFalse(next(r for r in rows if r['edit_id']=='wire.clock')['active'])
        self.assertTrue(any(r['binding'].topic=='/clock' and r['active'] for r in rows))

if __name__=='__main__':unittest.main()
