import json,unittest
from cn7_monitor.rail_positions import RailPositions,default_map_config,validate_map_config
from cn7_monitor.cell_progress import CellProgress
from cn7_monitor.model import defaults

class PositionTests(unittest.TestCase):
    def setUp(self):self.o=RailPositions()
    def send(self,actor,offset=2.72,now=1,t=1,**extra):
        raw={'slot':actor,'t':t,**({'rail_x':offset} if actor.startswith('mount') else {'rail':{'x':offset}}),**extra}
        self.o.apply('/'+actor.replace('_','_robot/',1)+'/feedback','std_msgs/msg/String',{'data':json.dumps(raw)},now)
    def test_robot_specific_bases_are_added_to_offsets(self):
        self.send('mount_left');self.send('fasten_left')
        p=self.o.snapshot(1)
        self.assertAlmostEqual(p['mount_left']['world_x_m'],2.39)
        self.assertAlmostEqual(p['fasten_left']['world_x_m'],4.99)
        self.send('mount_right',0);self.send('fasten_right',0)
        p=self.o.snapshot(1);self.assertAlmostEqual(p['mount_right']['world_x_m'],-.33)
        self.assertAlmostEqual(p['fasten_right']['world_x_m'],2.27)
    def test_left_and_right_are_independent(self):
        self.send('mount_left',1);self.assertIsNone(self.o.snapshot(1)['mount_right'])
        self.assertIsNone(self.o.snapshot(1)['fasten_left'])
    def test_missing_field_is_not_a_zero_position(self):
        self.send('mount_left',plant='not ready',rail_x=None)
        self.assertIsNone(self.o.snapshot(1)['mount_left'])
        self.o.apply('/mount_robot/left/feedback','std_msgs/msg/String',{'data':'{"slot":"mount_left"}'},1)
        self.assertIsNone(self.o.snapshot(1)['mount_left']);self.assertEqual(self.o.rejected,0)
    def test_stale_and_disconnect_keep_last_position(self):
        self.send('fasten_right',1.2)
        before=self.o.snapshot(1)['fasten_right']
        after=self.o.snapshot(5)['fasten_right'];self.assertTrue(after['stale'])
        self.assertEqual(before['world_x_m'],after['world_x_m'])
        self.o.connected=False;self.assertTrue(self.o.snapshot(1)['fasten_right']['stale'])
    def test_mismatched_slot_nonfinite_bool_and_late_data_rejected(self):
        self.send('mount_left',1,t=2)
        self.send('mount_left',2,t=1)
        self.send('mount_left',2,t=3,slot='mount_right')
        self.send('mount_left',True,t=3);self.send('mount_left',float('nan'),t=3)
        self.assertEqual(self.o.rejected,4)
        self.assertEqual(self.o.snapshot(1)['mount_left']['offset_m'],1)
    def test_clock_disagreement_rejected(self):
        raw={'data':'{"slot":"mount_left","t":10,"rail_x":2.72}'}
        self.o.apply('/mount_robot/left/feedback','std_msgs/msg/String',raw,1,clock=1)
        self.assertEqual(self.o.rejected,1);self.assertIsNone(self.o.snapshot(1)['mount_left'])
    def test_custom_topics_fields_and_base(self):
        cfg=default_map_config();cfg['actors']['mount_left']={'base_x_m':10,'offset_field':'position.dx'}
        self.o=RailPositions(cfg,{'slots':{'mount_left':{'base_topic':'/custom/mount'}}})
        self.o.apply('/custom/mount/feedback','std_msgs/msg/String',{'data':'{"slot":"mount_left","position":{"dx":2}}'},1)
        self.assertEqual(self.o.snapshot(1)['mount_left']['world_x_m'],12)
    def test_bad_calibration_is_rejected_and_error_is_fail_closed(self):
        cfg=default_map_config();cfg['pixels_per_meter']=0
        with self.assertRaises(ValueError):validate_map_config(cfg)
        self.o=RailPositions(error='invalid config');self.send('mount_left')
        self.assertIsNone(self.o.snapshot(1)['mount_left'])
    def test_model_receives_feedback_and_rewind_clears_positions(self):
        c=CellProgress(defaults())
        c.apply('/clock','rosgraph_msgs/msg/Clock',{'clock':{'sec':1,'nanosec':0}},1)
        c.apply('/mount_robot/left/feedback','std_msgs/msg/String',{'data':'{"slot":"mount_left","t":1,"rail_x":2.72}'},1)
        self.assertAlmostEqual(c.snapshot(1)['positions']['mount_left']['world_x_m'],2.39)
        c.reset();self.assertIsNotNone(c.snapshot(1)['positions']['mount_left'])  # device position outlives vehicle identity
        c.mark_connection(False);self.assertTrue(c.snapshot(1)['positions']['mount_left']['stale'])
        c.apply('/clock','rosgraph_msgs/msg/Clock',{'clock':{'sec':0,'nanosec':0}},2)
        self.assertIsNone(c.snapshot(2)['positions']['mount_left'])

if __name__=='__main__':unittest.main()
