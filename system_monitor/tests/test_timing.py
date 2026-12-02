import unittest,tempfile
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
from cn7_monitor.actuator_web.timing import report,merged,database_report,database_choices,local_choices,local_report,decode_dependency_events
from cn7_monitor.actuator_web.server import Store

def phase(a,start,end,step='pick',wheel='FL'):
    return dict(side=a,start=start,end=end,name=step,wheel=wheel)

class TimingTests(unittest.TestCase):
    def test_parallel_time_not_summed(self):
        r=report([phase('mount_left',0,10),phase('mount_right',0,10,wheel='FR')])
        self.assertEqual(r['summary']['observed_total_s'],10)
        self.assertEqual(r['summary']['command_union_s'],10)
        self.assertEqual(r['summary']['gap_s'],0)
        self.assertEqual(r['processes'][0]['elapsed_s'],10)
    def test_wait_gaps_and_actor_comparison(self):
        r=report([phase('mount_left',0,2),phase('mount_left',5,8,step='insert'),phase('fasten_right',1,3,step='tighten',wheel='FR')])
        self.assertEqual(r['summary']['command_union_s'],6)
        self.assertEqual(r['summary']['gap_s'],2)
        self.assertEqual(r['actors'][0]['command_s'],5)
        self.assertEqual(r['actors'][0]['gap_s'],3)
        self.assertIsNone(r['actors'][1]['gap_s'])
    def test_rail_moving_interval_is_not_global_wait(self):
        r=report([phase('mount_left',0,2),phase('mount_left',6,8),phase('rail_left',2,6,step='P0:move',wheel='-')])
        self.assertEqual(r['summary']['gap_s'],0)
        self.assertEqual(r['actors'][0]['gap_s'],4)
    def test_empty_and_partial_records_do_not_create_times(self):
        r=report([],run_total=50)
        self.assertIsNone(r['summary']['observed_total_s']);self.assertIsNone(r['summary']['gap_s'])
        self.assertEqual(r['summary']['recorded_run_total_s'],50)
    def test_invalid_intervals_excluded(self):
        r=report([phase('mount_left',3,2),phase('mount_left',float('nan'),5),phase('mount_left',0,4)])
        self.assertEqual(r['interval_count'],1)
        self.assertTrue(any('2개' in w for w in r['warnings']))
    def test_front_and_rear_reload_are_separate(self):
        r=report([phase('fasten_left',0,2,'reload','FL'),phase('fasten_left',3,5,'reload','RL')])
        self.assertEqual(sum(p['count']>0 for p in r['processes']),2)
        self.assertTrue(r['processes'][0]['name'].startswith('전륜'))
    def test_session_group_only_same_epoch_and_identity(self):
        with tempfile.TemporaryDirectory() as d:
            store=Store(Path(d)/'a.db')
            def put(epoch,identity,start):
                return store.put('imported',dict(name='ROS',robot='mount',phases=[phase('mount_left',start,start+2)],metrics={},observation=dict(command_seen=True,epoch=epoch,identity=identity)))
            one=put('a',['amr','v','1'],0);put('a',['amr','v','1'],4)
            put('b',['amr','v','1'],100);put('a',['amr','other','1'],200)
            choices=local_choices(store);self.assertEqual(len(choices),3)
            r=local_report(store,'session:'+one['id']);self.assertEqual(r['summary']['observed_total_s'],6)
            self.assertEqual(r['summary']['gap_s'],2)
    def test_mcap_roll_padding_not_counted_as_wait(self):
        with tempfile.TemporaryDirectory() as d:
            store=Store(Path(d)/'a.db');item=store.put('imported',dict(name='a.mcap',robot='mount',source_format='.mcap',phases=[phase('mount_left',10,12)],metrics={},mcap={'start_s':8,'end_s':14}))
            r=local_report(store,item['id']);self.assertEqual(r['summary']['observed_total_s'],2);self.assertEqual(r['summary']['gap_s'],0)
    def test_database_amr_envelope_does_not_hide_robot_gaps(self):
        class Cursor:
            def __init__(self,rows):self.rows=rows
            def fetchone(self):return self.rows[0]
            def fetchall(self):return self.rows
        class Conn:
            def __init__(self):self.sql=[]
            def execute(self,sql,params):
                self.sql.append(sql)
                if 'FROM runs' in sql:return Cursor([(1,100,True,'ok')])
                if 'FROM events' in sql:return Cursor([])
                return Cursor([('mount_left','FL','pick',10,2,'done'),('fasten_left','FL','tighten',15,3,'done'),('amr','-','cell_work',9,20,'ok')])
        conn=Conn()
        @contextmanager
        def db(url):yield conn
        with patch('cn7_monitor.actuator_web.timing.database',db):r=database_report('not exposed','11111111-1111-4111-8111-111111111111')
        self.assertEqual(r['summary']['observed_total_s'],8)
        self.assertEqual(r['summary']['gap_s'],3)
        self.assertEqual(r['summary']['recorded_run_total_s'],100)
        self.assertEqual(r['summary']['cell_work_s'],20)
        self.assertTrue(all(sql.startswith('SELECT') for sql in conn.sql))

    def test_gaps_are_not_dependency_wait(self):
        r=report([phase('mount_left',0,2),phase('mount_left',5,8)])
        self.assertEqual(r['summary']['gap_s'],3)
        self.assertIsNone(r['dependency']['total_s'])
        self.assertTrue(all(p['dependency_wait_s'] is None for p in r['processes']))

    def test_dependency_wait_cause_and_parallel_union(self):
        waits=[dict(actor=a,start=2,end=5,blocked_by='mount_left:insert',step='tighten',wheel='FL') for a in ('fasten_left','fasten_right')]
        r=report([phase('fasten_left',0,10,'tighten')],dependency_waits=waits,wait_coverage=True)
        self.assertEqual(r['dependency']['total_s'],3)
        self.assertTrue(r['dependency']['complete'])
        self.assertEqual(r['dependency']['intervals'][0]['blocked_by'],'mount_left:insert')
        self.assertEqual(r['processes'][0]['dependency_wait_s'],3)

    def test_dependency_coverage_fails_closed(self):
        start=dict(wait_id='one',actor='fasten_left',blocked_by='mount_left:insert',step='tighten',wheel='FL')
        events=[(2,'dependency_wait_start',start),(5,'dependency_wait_end',{'wait_id':'one'}),(8,'dependency_wait_coverage',{'complete':True})]
        waits,complete=decode_dependency_events(events)
        self.assertTrue(complete);self.assertEqual(waits[0]['end'],5)
        self.assertFalse(decode_dependency_events(events[:1]+events[2:])[1])
        self.assertFalse(decode_dependency_events(events+[(9,'dependency_wait_end',{'wait_id':'missing'})])[1])
        r=report([],dependency_waits=[{**start,'start':4,'end':2}],wait_coverage=True)
        self.assertIsNone(r['dependency']['total_s'])

if __name__=='__main__':unittest.main()
