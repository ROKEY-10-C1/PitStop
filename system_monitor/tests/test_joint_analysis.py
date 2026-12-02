import io,math,tempfile,unittest,uuid,hashlib
from pathlib import Path
from unittest.mock import patch
from cn7_monitor.actuator_web.joint_analysis import analyze,prepare,clean,passages
from cn7_monitor.actuator_web.joint_data import joint_fields,stamp_seconds
from cn7_monitor.actuator_web.joint_timing import choices,records,JointComparisons
from cn7_monitor.actuator_web.joint_sources import JointSources
from cn7_monitor.actuator_web.server import Store
from cn7_monitor.actuator_web.live import LiveHub
import test_mcap_import


def item(values,dt=.1,**extra):
    return dict(id=str(uuid.uuid4()),robot='mount',telemetry=[dict(t=i*dt,joint_positions_deg={'joint_1':q},side='mount_left',phase='pick',wheel='FL',**extra) for i,q in enumerate(values)])

class JointAnalysisTests(unittest.TestCase):
    def test_auto_shared_directed_path(self):
        d=analyze([item(range(0,81,10))],[item(range(20,101,10))],{})
        r=d['rows'][0];self.assertEqual((r['start_deg'],r['end_deg']),(20,80));self.assertAlmostEqual(r['before_s'],.6);self.assertTrue(r['comparable'])
    def test_minmax_overlap_without_matching_direction_not_compared(self):
        r=analyze([item(range(0,81,10))],[item(range(80,-1,-10))],{})['rows'][0]
        self.assertFalse(r['comparable']);self.assertIsNone(r['start_deg'])
    def test_decreasing_interpolated_and_speed(self):
        r=analyze([item([70,55,40,25,10])],[item([70,55,40,25,10],dt=.2)],dict(mode='manual',ranges={'joint_1':dict(start_deg=60,end_deg=30)}))['rows'][0]
        self.assertAlmostEqual(r['before_s'],.2);self.assertAlmostEqual(r['after_s'],.4);self.assertAlmostEqual(r['reduction_pct'],-100);self.assertEqual(r['direction'],'감소')
    def test_perjoint_distinct_manual_ranges(self):
        a=item(range(0,101,10));b=item(range(0,101,10))
        for x in a['telemetry']+b['telemetry']:x['joint_positions_deg']['joint_2']=-x['joint_positions_deg']['joint_1']
        d=analyze([a],[b],dict(mode='manual',ranges={'joint_1':dict(start_deg=10,end_deg=30),'joint_2':dict(start_deg=-20,end_deg=-80)}))
        self.assertEqual([round(r['before_s'],2) for r in d['rows']],[.2,.6])
    def test_partial_abort_valid_samples_used(self):
        a=item(range(10));a['source_run']={'result':'aborted','complete':False}
        d=analyze([a],[item(range(10))],{})
        self.assertTrue(d['partial'][0]);self.assertTrue(d['rows'][0]['comparable'])
    def test_actual_period_drives_default_and_long_gap_splits(self):
        a=item(range(10),dt=.5);b=item(range(10),dt=1)
        r=analyze([a],[b],{})['rows'][0]
        self.assertAlmostEqual(r['gap_limits_s'][0],1.5);self.assertAlmostEqual(r['gap_limits_s'][1],3)
        a['telemetry'][5]['t']=100
        r=analyze([a],[b],dict(start_deg=0,end_deg=9,max_gap_s=1.5))['rows'][0]
        self.assertIsNone(r['before_s'])
    def test_invalid_timestamp_breaks_trajectory(self):
        a=item([0,10,20,30,40,50]);a['telemetry'][2]['t']=None
        r=analyze([a],[item([0,10,20,30,40,50])],dict(start_deg=10,end_deg=40,max_gap_s=1))['rows'][0]
        self.assertIsNone(r['before_s'])
    def test_conflicting_duplicate_timestamp_breaks(self):
        a=item([0,10,20,30,40,50]);a['telemetry'][3]['t']=a['telemetry'][2]['t']
        r=analyze([a],[item([0,10,20,30,40,50])],dict(start_deg=10,end_deg=40,max_gap_s=1))['rows'][0]
        self.assertIsNone(r['before_s'])
    def test_no_cross_run_stitch(self):
        a,b=item([0,10,20,30]),item([40,50,60,70])
        r=analyze([a,b],[item(range(0,81,10))],dict(start_deg=10,end_deg=60,max_gap_s=1))['rows'][0]
        self.assertIsNone(r['before_s'])
    def test_clock_epoch_not_stitched(self):
        a=item([0,10,20,30,40,50,60,70]);
        for p in a['telemetry'][4:]:p['clock_epoch']='1'
        r=analyze([a],[item(range(0,81,10))],dict(start_deg=10,end_deg=60,max_gap_s=1))['rows'][0]
        self.assertIsNone(r['before_s'])
    def test_repeated_pass_stats_and_reversal_elapsed(self):
        a=item([0,10,20,30,40,0,10,20,30,40])
        r=analyze([a],[item([0,10,20,30,40])],dict(start_deg=10,end_deg=30,max_gap_s=.5))['rows'][0]
        self.assertEqual(r['before_count'],2);self.assertAlmostEqual(r['before']['std_s'],0)
        a=item([0,10,20,15,25,30,40])
        r=analyze([a],[item([0,10,20,30,40])],dict(start_deg=10,end_deg=30,max_gap_s=.5))['rows'][0]
        self.assertAlmostEqual(r['before_s'],.4);self.assertGreater(r['before']['passes'][0]['reversals'],0)
    def test_explicit_wrap_only(self):
        a=item([160,170,179,-170,-160,-150])
        d=analyze([a],[a],dict(start_deg=170,end_deg=200,max_gap_s=.5))
        self.assertFalse(d['rows'][0]['comparable'])
        d=analyze([a],[a],dict(start_deg=170,end_deg=200,max_gap_s=.5,representation='wrapped180'))
        self.assertTrue(d['rows'][0]['comparable'])
    def test_unknown_context_explicit_optin(self):
        a=item(range(10))
        for p in a['telemetry']:p.pop('phase');p.pop('wheel')
        self.assertFalse(analyze([a],[a],{})['rows'][0]['comparable'])
        self.assertTrue(analyze([a],[a],{'allow_unknown_context':True})['rows'][0]['comparable'])
    def test_reordered_partial_names_and_units(self):
        out,missing=joint_fields(['joint_3','joint_1'],{'position':[math.pi,math.pi/2]},['joint_'+str(i) for i in range(1,7)])
        self.assertEqual(out['joint_positions_deg'],{'joint_1':90,'joint_3':180});self.assertNotIn('q_deg',out);self.assertEqual(len(missing),4)
        self.assertEqual(stamp_seconds({'sec':3,'nanosec':500000000}),3.5)
        for invalid in ({'sec':True,'nanosec':0},{'sec':0,'nanosec':1000000000}):
            with self.assertRaises(ValueError):stamp_seconds(invalid)

class JointStorageTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.store=Store(Path(self.tmp.name)/'lab.db')
    def test_raw_before_ack_flush_disconnect_and_selection_dedup(self):
        h=LiveHub(self.store);h.health('CONNECTED');h.ingest('/mount_robot/left/cmd','std_msgs/msg/String',{'data':'FL:pick'})
        for i in range(6):h.ingest('/mount_robot/left/joint_states','sensor_msgs/msg/JointState',{'header':{'stamp':{'sec':0,'nanosec':i*100000000}},'name':['joint_'+str(j) for j in range(1,7)],'position':[i*.1]*6})
        h.health('DISCONNECTED');c=choices(self.store)
        self.assertEqual(len(c),1);self.assertEqual(c[0]['joint_samples'],6)
        h.ingest('/mount_robot/left/state','std_msgs/msg/String',{'data':'FL:pick:done'});h.close()
        c=choices(self.store);self.assertEqual(len(c),1);self.assertEqual(c[0]['joint_samples'],6)
    def test_summary_distinct_from_source_missing_or_unavailable(self):
        run=str(uuid.uuid4());self.store.put('imported',dict(name='summary',central_run_id=run,telemetry=[]))
        self.assertIn('미조회',choices(self.store)[0]['coverage'])
        self.store.put('joint_source_state',dict(run_id=run,state='unavailable'))
        self.assertIn('단정할 수 없음',choices(self.store)[0]['coverage'])
    def test_no_recordings_label_and_raw_files_not_extra_process_runs(self):
        from cn7_monitor.actuator_web.timing import local_choices
        run=str(uuid.uuid4())
        self.store.put('imported',dict(name='execution',central_run_id=run,telemetry=[]))
        self.store.put('joint_source_state',dict(run_id=run,state='loaded',total=0))
        self.assertIn('MCAP 등록 없음',choices(self.store)[0]['coverage'])
        self.store.put('imported',dict(name='one MCAP step',source_run_id=run,source_recording_id='file',telemetry=[]))
        self.assertEqual(len(local_choices(self.store)),1)
        self.assertEqual(choices(self.store)[0]['name'],'execution')

    def test_source_join_clip_aborted_and_idempotence(self):
        run,rid=str(uuid.uuid4()),str(uuid.uuid4());fixture=test_mcap_import.McapTests();content=fixture.bag(fixture.records()).getvalue()
        metadata=dict(run_id=run,run_no=7,result='aborted',complete=False,recordings=[dict(recording_id=rid,actor='mount_left',wheel='FL',step='pick',attempt=1,vehicle='car',bucket='logs',object_key='x.mcap',size_bytes=len(content),sha256=hashlib.sha256(content).hexdigest(),step_start_s=1.5,step_duration_s=1)])
        source=JointSources(self.store,fetch=lambda _:content)
        def job():return dict(id=str(uuid.uuid4()),run_id=run,state='loading',done=0,total=None,joint_samples=0,errors=[])
        with patch('cn7_monitor.actuator_web.joint_sources.run_recordings',return_value=metadata):
            j=job();source._load(j);self.assertEqual(j['state'],'loaded');self.assertEqual(j['joint_samples'],1)
            source._load(job())
        rows=records(self.store,'run:'+run);self.assertEqual(len(rows),1)
        p=next(p for p in rows[0]['telemetry'] if p.get('q_deg'))
        self.assertEqual((p['run_id'],p['recording_id'],p['wheel'],p['phase'],p['vehicle'],p['attempt']),(run,rid,'FL','pick','car','1'))
        self.assertTrue(prepare(rows)['partial'])
    def test_source_failure_not_no_data_and_secrets_private(self):
        source=JointSources(self.store);source.configure(dict(endpoint='http://localhost:9000',access_key='secretaccess',secret_key='secretvalue'))
        self.assertNotIn('secretvalue',str(source.public()));self.assertNotIn('secretaccess',str(source.public()))
        j=dict(id='x',run_id=str(uuid.uuid4()),state='loading',done=0,total=None,joint_samples=0,errors=[])
        with patch('cn7_monitor.actuator_web.joint_sources.run_recordings',side_effect=ValueError('DB unavailable')):source._load(j)
        self.assertEqual(j['state'],'unavailable')
    def test_cached_traces_removed_from_result(self):
        a=self.store.put('imported',item(range(10)))['id'];b=self.store.put('imported',item(range(10)))['id']
        service=JointComparisons(self.store);d=service.compare(dict(before=a,after=b));self.assertNotIn('_traces',d)
        trace=service.trace(dict(analysis_id=d['analysis_id'],row_id=d['rows'][0]['id']));self.assertEqual(len(trace['series']),2)
