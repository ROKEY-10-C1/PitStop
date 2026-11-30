import json, math, tempfile, time, unittest
from pathlib import Path
from cn7_monitor.actuator_web.live import LiveHub,default_config,subscriptions,validate_config
from cn7_monitor.actuator_web.server import Store

STRING='std_msgs/msg/String';JOINT='sensor_msgs/msg/JointState';CLOCK='rosgraph_msgs/msg/Clock'
class LiveTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.store=Store(Path(self.tmp.name)/'lab.db');self.h=LiveHub(self.store)
        self.h.health('CONNECTED','test');self.clock(1)
    def tearDown(self):self.h.close();self.tmp.cleanup()
    def clock(self,t):self.h.ingest('/clock',CLOCK,{'clock':{'sec':int(t),'nanosec':int((t-int(t))*1e9)}})
    def string(self,topic,text):self.h.ingest(topic,STRING,{'data':text if isinstance(text,str) else json.dumps(text)})
    def joint(self,t=1.,slot='mount_left',reverse=False):
        names=[f'joint_{i}' for i in range(1,7)];values=list(range(1,7))
        if reverse:names.reverse();values.reverse()
        base=self.h.config['slots'][slot]['base_topic']
        self.h.ingest(base+'/joint_states',JOINT,{'name':names,'position':values,'velocity':[v*.1 for v in values],
                        'effort':[v*2 for v in values],'header':{'stamp':{'sec':int(t),'nanosec':int((t-int(t))*1e9)}}})
    def test_native_joint_names_and_units(self):
        self.joint(reverse=True);f=self.h.snapshot('mount_left')['selected']['fields']
        self.assertAlmostEqual(f['q_deg']['value'][0],180/math.pi)
        self.assertAlmostEqual(f['dq_deg_s']['value'][5],.6*180/math.pi)
        self.assertEqual(f['joint_torque_nm']['value'][0],2)
        self.assertNotIn('force_n',f);self.assertNotIn('q_target_deg',f)
    def test_unknown_joint_names_are_not_guessed(self):
        self.h.config['slots']['mount_left']['arm_joint_names']=[f'other_{i}' for i in range(6)]
        self.joint();s=self.h.snapshot('mount_left')['selected']
        self.assertEqual(s['fields'],{});self.assertIn('관절 이름',s['warning'])
    def test_feedback_and_target_only_when_published(self):
        self.string('/fasten_robot/right/feedback',{'t':1,'job':'FR:tighten','ctrl':{'state':'SEAT','seat_error_mm':.2}})
        s=self.h.snapshot('fasten_right');self.assertEqual(s['selected']['fields']['seat_error_mm']['value'],.2)
        self.assertNotIn('spindle_rpm',s['selected']['fields']);self.assertEqual(s['selected']['wheel'],'FR')
    def test_matched_command_response_autosaves_once(self):
        self.string('/mount_robot/left/cmd','FL:pick');self.joint(1.1);self.clock(2)
        self.string('/mount_robot/left/state','FL:pick:done');self.string('/mount_robot/left/state','FL:pick:done')
        rows=self.store.list();self.assertEqual(len(rows),1)
        record=self.store.get(rows[0]['id']);self.assertEqual(record['outcome'],'done')
        self.assertEqual(record['parameters'],{});self.assertIsNone(record['commit']);self.assertTrue(record['observation']['partial'])
        self.assertEqual(record['phases'][0]['duration'],1.)
    def test_ack_without_command_and_wrong_response_never_save(self):
        self.string('/mount_robot/left/state','FL:pick:done');self.string('/mount_robot/left/cmd','FL:pick')
        self.string('/mount_robot/left/state','RL:pick:done');self.assertEqual(self.store.list(),[])
    def test_busy_not_completion(self):
        self.string('/mount_robot/left/cmd','FL:pick');self.string('/mount_robot/left/state','FL:pick:busy')
        self.assertEqual(self.store.list(),[]);self.assertIsNotNone(self.h.streams['mount_left']['pending'])
    def test_clock_rewind_separates_session(self):
        self.joint();epoch=self.h.epoch;self.clock(.1)
        self.assertNotEqual(self.h.epoch,epoch);self.assertEqual(self.h.snapshot('mount_left')['points'],[])
    def test_new_vehicle_separates_session(self):
        self.string('/amr/work_station',{'amr':'a','order':'car1','cycle':1});self.joint();epoch=self.h.epoch
        self.string('/amr/work_station',{'amr':'a','order':'car2','cycle':2})
        self.assertNotEqual(self.h.epoch,epoch);self.assertEqual(self.h.snapshot('mount_left')['points'],[])
    def test_other_side_not_mixed(self):
        self.joint(slot='mount_left');self.assertEqual(self.h.snapshot('mount_right')['points'],[])
    def test_each_metric_has_independent_age(self):
        self.string('/mount_robot/left/cmd','FL:insert')
        self.string('/wheel_cell/events',{'t':1,'side':'left','wheel':'FL','event':'force_insert_end','f_axial_N':145})
        self.h.streams['mount_left']['fields']['force_n']['received']-=10
        self.joint(2);f=self.h.snapshot('mount_left')['selected']['fields']
        self.assertTrue(f['force_n']['stale']);self.assertFalse(f['q_deg']['stale'])
    def test_wheel_change_does_not_carry_old_force(self):
        self.string('/mount_robot/left/cmd','FL:insert')
        self.string('/wheel_cell/events',{'t':1,'side':'left','wheel':'FL','event':'force_insert_end','f_axial_N':145})
        self.string('/mount_robot/left/cmd','RL:pick');self.joint(2)
        self.assertNotIn('force_n',self.h.snapshot('mount_left')['selected']['fields'])
        self.assertTrue(all(x['wheel']=='RL' for x in self.h.snapshot('mount_left')['points']))
    def test_malformed_nan_and_missing_stamp_rejected(self):
        self.string('/fasten_robot/left/feedback','{"t":NaN}')
        self.h.ingest('/mount_robot/left/joint_states',JOINT,{'name':[]})
        self.assertEqual(self.h.rejected,2);self.assertEqual(self.store.list(),[])
    def test_config_and_topics(self):
        cfg=default_config();self.assertEqual(len(subscriptions(cfg)),19)
        cfg['slots']['mount_left']['arm_joint_names']=['x']*6
        with self.assertRaises(ValueError):validate_config(cfg)
    def test_feedback_for_previous_job_not_assigned_to_current(self):
        self.string('/fasten_robot/left/cmd','RL:tighten')
        self.string('/fasten_robot/left/feedback',{'t':1,'job':'FL:tighten','ctrl':{'seat_error_mm':.1}})
        self.assertNotIn('seat_error_mm',self.h.snapshot('fasten_left')['selected']['fields'])
    def test_connection_loss_retains_labelled_observation(self):
        self.joint();self.h.health('DISCONNECTED');s=self.h.snapshot('mount_left')
        self.assertTrue(s['selected']['fields']['q_deg']['stale']);self.assertTrue(s['points'])
    def test_bounded_queue_reset_is_ordered(self):
        self.h.start();self.h.submit('/mount_robot/left/cmd',STRING,{'data':'FL:pick'},time.monotonic())
        self.h.reset_ordered('new connection')
        self.assertIsNone(self.h.streams['mount_left']['pending']);self.assertIsNone(self.h.clock)
    def test_different_clock_bases_never_merge(self):
        self.joint(1700000000.)
        self.assertEqual(self.h.snapshot('mount_left')['points'],[])
        self.assertEqual(self.h.rejected,1)
    def test_feedback_wrong_side_is_rejected(self):
        self.string('/fasten_robot/left/feedback',{'t':1,'job':'FR:tighten','ctrl':{'seat_error_mm':.2}})
        self.assertEqual(self.h.rejected,1)
        self.assertEqual(self.h.snapshot('fasten_left')['selected']['fields'],{})
    def test_new_step_does_not_present_previous_result_as_current(self):
        self.string('/fasten_robot/left/feedback',{'t':1,'job':'FL:tighten','ctrl':{'seat_error_mm':.2}})
        self.string('/fasten_robot/left/cmd','FL:reload')
        self.assertNotIn('seat_error_mm',self.h.snapshot('fasten_left')['selected']['fields'])

if __name__=='__main__':unittest.main()
