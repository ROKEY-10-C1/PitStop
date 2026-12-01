import json,unittest
from dataclasses import replace
from cn7_monitor.cell_progress import CellProgress
from cn7_monitor.model import defaults

class CellProgressTests(unittest.TestCase):
    def setUp(self):self.o=CellProgress(defaults());self.t=1
    def send(self,name,value):
        b=next(b for b in self.o.bindings if b.id=='wire.'+name)
        if isinstance(value,dict) and name!='clock':value=json.dumps(value)
        self.o.apply(b.topic,b.message_type,{b.field:value},self.t)
    def dock(self,order='v1',cycle=1):self.send('station',dict(amr='amr_1',order=order,cycle=cycle,station='B'))
    def job(self,actor,text):self.send(actor+'.cmd',text);self.send(actor+'.state',text+':done')
    def stage(self,name):return self.o.snapshot(self.t)['stages'][name]
    def feedback(self,**overrides):
        self.send('amr_fb',{'amrs':[{**dict(amr='amr_1',order='v1',cycle=1,step='전방 출차',speed=.2),**overrides}]})
    def test_pre_dock_front_pick_is_observed_and_survives_identity(self):
        for side,wheel in (('left','FL'),('right','FR')):self.job('mount_'+side,wheel+':pick')
        self.assertIsNone(self.o.identity);self.assertEqual(self.stage('front_pick')['status'],'COMPLETE')
        self.dock();self.assertEqual(self.stage('front_pick')['done'],2);self.assertTrue(self.o.docked)
    def test_any_start_both_done(self):
        self.send('mount_left.cmd','FL:pick');self.assertEqual(self.stage('front_pick')['status'],'RUNNING')
        self.send('mount_left.state','FL:pick:done');self.assertEqual(self.stage('front_pick')['done'],1)
        self.assertEqual(self.stage('front_pick')['status'],'RUNNING')
        self.job('mount_right','FR:pick');self.assertEqual(self.stage('front_pick')['status'],'COMPLETE')
    def test_independent_robot_flows(self):
        self.dock();self.send('mount_left.cmd','RL:pick');self.send('fasten_right.cmd','FR:tighten')
        self.assertEqual(self.stage('rear_pick')['status'],'RUNNING')
        self.assertEqual(self.stage('front_tighten')['status'],'RUNNING')
        self.assertEqual(self.o.devices['mount_right']['status'],'WAITING')
    def test_mount_waits_for_judge(self):
        self.dock()
        for side,wheel in (('left','FL'),('right','FR')):self.job('mount_'+side,wheel+':release')
        self.assertEqual(self.stage('front_mount')['status'],'RUNNING')
        self.job('mount_left','FL:judge');self.assertEqual(self.stage('front_mount')['done'],1)
        self.job('mount_right','FR:judge');self.assertEqual(self.stage('front_mount')['status'],'COMPLETE')
    def test_front_and_rear_reload_are_distinct(self):
        self.dock()
        for side,wheel in (('left','FL'),('right','FR')):self.job('fasten_'+side,wheel+':reload')
        self.assertEqual(self.stage('front_reload')['status'],'COMPLETE')
        self.assertEqual(self.stage('rear_reload')['status'],'WAITING')
        for side,wheel in (('left','RL'),('right','RR')):self.job('fasten_'+side,wheel+':reload')
        self.assertEqual(self.stage('rear_reload')['status'],'COMPLETE')
    def test_unmatched_reply_and_wrong_side_do_not_complete(self):
        self.send('fasten_left.state','FL:tighten:done');self.send('mount_left.cmd','FR:pick')
        self.assertEqual(self.stage('front_tighten')['done'],0)
        self.assertEqual(self.stage('front_pick')['status'],'WAITING')
    def test_departure_requires_undock_matching_identity_motion(self):
        self.dock();self.feedback();self.assertFalse(self.o.departed)
        self.send('amr','undocked');self.assertFalse(self.o.departed)
        self.feedback(speed=0);self.feedback(order='other');self.feedback(cycle=2);self.feedback(step='B 작업 대기')
        self.assertFalse(self.o.departed)
        self.feedback();self.assertEqual(self.stage('exit')['status'],'COMPLETE')
        self.assertEqual(self.stage('rear_reload')['status'],'WAITING')
    def test_permission_placed_and_charging_are_not_departure(self):
        self.dock();self.send('release',dict(work_complete=True,route_clear=True))
        self.send('amr','placed');self.send('amr','charging');self.assertFalse(self.o.departed)
    def test_conflicting_identity_freezes_robot_association(self):
        self.dock();self.send('mount_left.cmd','FL:pick');self.dock('other')
        self.send('mount_left.state','FL:pick:done');self.assertTrue(self.o.conflict)
        self.assertEqual(self.stage('front_pick')['done'],0)
    def test_new_cycle_clears_previous_progress(self):
        self.dock();self.job('mount_left','FL:pick');self.send('amr','undocked');self.feedback()
        self.dock('next',2);self.assertEqual(self.stage('front_pick')['done'],0);self.assertFalse(self.o.departed)
    def test_preparation_after_departure_starts_unbound_next_cycle(self):
        self.dock();self.send('amr','undocked');self.feedback();self.send('mount_left.cmd','FL:prepare')
        self.assertIsNone(self.o.identity);self.assertFalse(self.o.docked)
        self.assertEqual(self.stage('front_pick')['status'],'RUNNING')
    def test_clock_reset_clears_and_stale_is_explicit(self):
        self.send('clock',dict(sec=10,nanosec=0));self.dock();self.job('mount_left','FL:pick')
        self.assertTrue(self.o.snapshot(9)['stale'])
        self.send('clock',dict(sec=0,nanosec=0));self.assertIsNone(self.o.identity)
        self.assertEqual(self.stage('front_pick')['status'],'WAITING')
    def test_stage_is_supported_without_reopening_completed_pick(self):
        self.job('mount_left','FL:pick');self.send('mount_left.cmd','FL:stage')
        self.assertEqual(self.stage('front_pick')['sides']['left'],'COMPLETE')
        self.send('mount_left.state','FL:stage:done');self.assertEqual(self.o.rejected,0)
    def test_busy_and_failure_do_not_count_as_complete(self):
        self.send('fasten_left.cmd','RL:reload');self.send('fasten_left.state','RL:reload:busy')
        self.assertEqual(self.stage('rear_reload')['status'],'BLOCKED')
        self.send('fasten_left.state','RL:reload:fail:missing');self.assertEqual(self.stage('rear_reload')['done'],0)
    def test_configured_topic_and_field_are_respected(self):
        b=next(b for b in defaults() if b.id=='wire.mount_left.cmd')
        o=CellProgress([replace(b,topic='/custom',field='value')])
        o.apply('/custom',b.message_type,{'value':'FL:pick'},1)
        self.assertEqual(o.snapshot(1)['stages']['front_pick']['status'],'RUNNING')

if __name__=='__main__':unittest.main()
