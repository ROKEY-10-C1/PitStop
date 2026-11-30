import json
import unittest
from cn7_monitor.model import defaults
from cn7_monitor.rail_observer import RailObserver

class RailTests(unittest.TestCase):
    def setUp(self):
        self.o=RailObserver(defaults());self.t=0
    def send(self,name,value):
        b=next(b for b in self.o.bindings if b.id=='wire.'+name)
        self.o.apply(b.topic,b.message_type,{b.field:json.dumps(value) if isinstance(value,dict) and name!='clock' else value},self.t)
    def station(self,order='CN7_001',cycle=1):
        self.send('station',dict(amr='amr_1',order=order,cycle=cycle,station='B'))
    def clock(self,t):self.send('clock',dict(sec=int(t),nanosec=int((t-int(t))*1e9)))
    def release(self):self.send('release',dict(amr='amr_1',order='CN7_001',cycle=1,station='B',work_complete=True,robots_clear=True,load_retained=True,route_clear=True))
    def test_reply_without_context_or_command_cannot_complete(self):
        self.send('fasten_left.state','FL:tighten:done');self.assertFalse(self.o.records)
        self.station();self.send('fasten_left.state','FL:tighten:done')
        self.assertFalse(self.o.current()['results'])
    def test_parallel_independent_and_results_do_not_expire(self):
        self.station();self.clock(10)
        self.send('mount_left.cmd','RL:pick');self.send('fasten_left.cmd','FL:tighten')
        self.send('fasten_left.state','FL:tighten:done');self.t=90;self.clock(100)
        row=self.o.snapshot(90)[0]
        self.assertEqual(row['phase'],'PARALLEL');self.assertEqual(row['devices']['fl']['state'],'COMPLETE')
        self.assertEqual(row['devices']['ml']['state'],'RUNNING');self.assertFalse(row['stale'])
    def test_target_is_not_arrival(self):
        self.station();self.send('rail_left.cmd','P+:move');r=self.o.current()['rails']['left']
        self.assertEqual(r['position'],'미확인');self.assertEqual(r['target'],'P+')
        self.send('rail_left.state','P-:move:done');self.assertEqual(r['position'],'미확인')
        self.send('rail_left.state','P+:move:done');self.assertEqual(r['position'],'P+')
    def test_conflicting_identity_stops_unidentified_routing(self):
        self.station();self.send('mount_left.cmd','FL:pick');self.station('CN7_002')
        self.send('mount_left.state','FL:pick:done')
        self.assertTrue(self.o.ambiguous);self.assertFalse(next(iter(self.o.records.values()))['results'])
    def test_amr_feedback_shows_which_amr_is_in_which_step(self):
        self.send('amr_fb',dict(t=1.0,amrs=[dict(amr='amr_1',order='CN7_001',step='B 작업 대기',index=10,total=22,
                                               x=0.,y=0.,in_cell=True,speed=0.,lift=.3,safety='clear',done=False),
                                          dict(amr='amr_2',step='게이트',index=4,total=9,x=-6.2,y=1.,speed=.5,lift=.2)]))
        rows=self.o.amr_rows(self.t+1)
        self.assertEqual([(r['amr'],r['step'],r['progress'],r['where']) for r in rows],
                         [('amr_1','B 작업 대기','11/22','B 작업 구역'),('amr_2','게이트','5/9','x -6.20 · y +1.00')])
        self.assertFalse(rows[0]['stale']);self.assertTrue(self.o.amr_rows(self.t+5)[0]['stale'])
        self.clock(100);self.clock(0);self.assertEqual(self.o.amr_rows(self.t),[])
    def test_clock_reset_clears_history(self):
        self.clock(100);self.station();self.send('mount_left.cmd','FL:pick');self.clock(0)
        self.assertFalse(self.o.records);self.assertIsNone(self.o.active)
    def test_clock_stale_keeps_last_observation_labelled(self):
        self.clock(1);self.station();self.send('rail_left.cmd','P+:move')
        row=self.o.snapshot(10)[0]
        self.assertEqual(row['phase'],'RAIL_PLUS');self.assertTrue(row['stale'])
        self.assertIn('마지막 관측',row['detail'])
    def test_latched_charging_is_not_new_cycle_success(self):
        self.station();self.send('amr','charging')
        self.assertEqual(self.o.current()['phase'],'WAITING');self.assertFalse(self.o.current()['ended'])
    def test_vehicle_placed_and_amr_charging_are_separate(self):
        self.station();self.release();self.send('amr','placed')
        self.assertEqual(self.o.current()['phase'],'PLACED');self.assertFalse(self.o.current()['ended'])
        self.send('amr','charging');self.assertEqual(self.o.current()['phase'],'COMPLETE')
        self.assertIn('품질 확인 불가',self.o.current()['detail'])
    def test_full_protocol_cycle(self):
        self.clock(1);self.station()
        def job(actor,cmd):
            self.send(actor+'.cmd',cmd);self.send(actor+'.state',cmd+':done')
        for side,wheels in (('left',('FL','RL')),('right',('FR','RR'))):
            front,rear=wheels
            for step in ('prepare','wait_tire','pick'):job('mount_'+side,front+':'+step)
            job('rail_'+side,'P+:move')
            for step in ('transfer','align','insert','release','home','judge'):job('mount_'+side,front+':'+step)
            job('rail_'+side,'P0:move');job('fasten_'+side,front+':tighten')
            for step in ('prepare','wait_tire','pick','transfer','align','insert','release','home','judge'):job('mount_'+side,rear+':'+step)
            job('fasten_'+side,front+':reload');job('rail_'+side,'P-:move');job('fasten_'+side,rear+':tighten')
        self.release();self.send('amr','placed');self.send('amr','charging')
        self.assertTrue(self.o.current()['verified']);self.assertEqual(self.o.snapshot(90)[0]['region'],'CHARGE')
    def test_fail_order_and_busy_are_not_success(self):
        self.station();self.send('mount_left.cmd','FL:insert');self.send('mount_left.state','FL:insert:busy')
        self.assertFalse(self.o.current()['results'])
        self.send('mount_left.state','FL:insert:fail:order')
        self.assertEqual(self.o.current()['state'],'ERROR')
        self.send('fasten_right.cmd','FR:tighten');self.send('fasten_right.state','FR:tighten:done')
        self.assertEqual(self.o.snapshot(0)[0]['state'],'ERROR')
    def test_topic_and_field_can_be_remapped(self):
        from dataclasses import replace
        b=next(b for b in defaults() if b.id=='wire.station')
        self.o=RailObserver([replace(b,topic='/custom/station',field='value')])
        self.o.apply('/custom/station',b.message_type,{'value':json.dumps(dict(amr='a',order='v',cycle=1,station='B'))},0)
        self.assertEqual(self.o.current()['id'],'v')
