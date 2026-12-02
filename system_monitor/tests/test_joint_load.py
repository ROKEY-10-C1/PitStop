import math,tempfile,unittest,uuid
from pathlib import Path
from cn7_monitor.actuator_web.joint_load import analyze_load,statistics,collect,JointLoad,load_choices,live_items
from cn7_monitor.actuator_web.joint_data import joint_fields
from cn7_monitor.actuator_web.live import LiveHub
from cn7_monitor.actuator_web.server import Store

def sample(t,e,**kwargs):
    return dict(t=t,side='mount_left',phase='pick',wheel='FL',joint_names=['joint_'+str(i) for i in range(1,7)],joint_efforts={'joint_1':e},joint_positions_deg={'joint_1':t*10},joint_velocities_deg_s={'joint_1':10},**kwargs)
def record(points,**kwargs):return dict(id=str(uuid.uuid4()),name='isolated fixture',robot='mount',telemetry=points,**kwargs)

class JointLoadTests(unittest.TestCase):
    def test_sample_metrics_signed_and_percentile(self):
        d=analyze_load([record([sample(i,x) for i,x in enumerate([-4,-2,0,2,4])])]);s=d['rows'][0]['before']
        self.assertEqual(s['max_abs'],4);self.assertAlmostEqual(s['mean_abs'],2.4);self.assertAlmostEqual(s['rms'],math.sqrt(8));self.assertEqual(s['p95_abs'],4)
        self.assertEqual(d['summary'][0]['samples'],5);self.assertEqual(d['summary'][0]['joints'],1);self.assertEqual(len(d['rows']),24)
        self.assertEqual(s['peak']['q'],0);self.assertFalse(s['quantity_verified'])
    def test_missing_not_zero_and_real_zero_unverified(self):
        d=analyze_load([record([sample(0,0),sample(.1,0)])]);s=d['rows'][0]['before']
        self.assertEqual(s['mean_abs'],0);self.assertTrue(s['all_zero']);self.assertIsNone(d['rows'][1]['before']['mean_abs'])
        self.assertFalse(d['limit_available']);self.assertIsNone(s['max_utilization_pct'])
    def test_time_weighting_irregular_and_zero_crossing(self):
        d=collect([record([sample(0,-2),sample(1,2),sample(3,2)])]);s,_=statistics(next(iter(d['rows'].values())),gap=3)
        self.assertAlmostEqual(s['observed_s'],3);self.assertAlmostEqual(s['time_mean_abs'],5/3)
        self.assertAlmostEqual(s['time_rms'],math.sqrt((4/3+8)/3))
    def test_long_gap_does_not_imply_continuous_load(self):
        ps=[sample(0,2),sample(.1,2),sample(.2,2),sample(.3,2),sample(100,2),sample(100.1,2)]
        s=analyze_load([record(ps)])['rows'][0]['before']
        self.assertAlmostEqual(s['observed_s'],.4);self.assertGreater(s['sampling']['breaks'],0)
    def test_partial_abort_keeps_real_values(self):
        d=analyze_load([record([sample(1,9)],source_run={'result':'aborted','complete':False})]);self.assertTrue(d['summary'][0]['partial']);self.assertEqual(d['summary'][0]['max_abs'],9)
    def test_mismatched_steps_no_percentage(self):
        a=record([sample(1,2)]);p=sample(1,4);p['phase']='insert'
        d=analyze_load([a],[record([p])]);r=d['rows'][0]
        self.assertFalse(r['comparable']);self.assertIsNone(r['comparison']['max_abs']['change_pct'])
    def test_same_steps_zero_denominator_and_raw_change(self):
        a=record([sample(1,2)]);b=record([sample(1,3)])
        r=analyze_load([a],[b])['rows'][0];self.assertEqual(r['comparison']['max_abs']['change_pct'],50)
        r=analyze_load([record([sample(1,0)])],[b])['rows'][0];self.assertIsNone(r['comparison']['max_abs']['change_pct']);self.assertEqual(r['comparison']['max_abs']['delta'],3)
    def test_phase_filter_and_time_window(self):
        a=record([sample(0,10),sample(1,20),sample(2,30)])
        d=analyze_load([a],payload={'time_start':.5,'time_end':1.5});self.assertEqual(d['summary'][0]['max_abs'],20)
        d=analyze_load([a],payload={'phase':'insert'});self.assertEqual(d['summary'][0]['samples'],0)
        with self.assertRaises(ValueError):analyze_load([a],payload={'time_start':2,'time_end':1})
    def test_duplicate_and_reset_boundaries(self):
        ps=[sample(0,2),sample(.1,3),sample(.2,4),sample(.3,5)]
        same=record(ps+ps,source_session_id='test-epoch')
        d=analyze_load([same],payload={'max_gap_s':.3});self.assertEqual(d['summary'][0]['diagnostics']['time_reset'],1)
        s=d['rows'][0]['before'];self.assertAlmostEqual(s['observed_s'],.6)
        d=analyze_load([record(ps),record(ps)])
        self.assertEqual(d['summary'][0]['samples'],8) # separate unverified file IDs never deduplicated across runs
    def test_duplicate_same_run_recordings_removed(self):
        ps=[sample(0,2),sample(.1,3),sample(.2,4),sample(.3,5)]
        d=analyze_load([record(ps,source_run_id='verified-run'),record(ps,source_run_id='verified-run')]);self.assertEqual(d['summary'][0]['samples'],4)
    def test_invalid_and_missing_effort_break_time(self):
        ps=[sample(0,2),sample(.1,2),sample(.2,2),sample(.3,2),sample(.4,2)]
        ps[2]['joint_efforts']={};ps[2]['effort_status']='empty'
        d=analyze_load([record(ps)],payload={'max_gap_s':1});self.assertEqual(d['summary'][0]['diagnostics']['empty'],1);self.assertAlmostEqual(d['rows'][0]['before']['observed_s'],.2)
    def test_unknown_names_dont_assign_indices(self):
        p=sample(0,2);p['joint_efforts']={'some_joint':99}
        d=analyze_load([record([p])]);self.assertEqual(d['summary'][0]['samples'],0);self.assertEqual(d['summary'][0]['diagnostics']['unknown_joint'],1)
    def test_verified_joint_spelling_alias_uses_names_and_order(self):
        expected=['joint_'+str(i) for i in range(1,7)]
        names=['joint'+str(i) for i in (6,1,5,2,4,3)]
        fields,missing=joint_fields(names,{'effort':[6,1,5,2,4,3]},expected)
        self.assertEqual(missing,[]);self.assertEqual(fields['joint_torque_nm'],[1,2,3,4,5,6])
        self.assertEqual(fields['joint_name_map']['joint_1'],'joint1')
    def test_duplicate_bearing_does_not_drop_unique_arm_joints(self):
        expected=['joint_'+str(i) for i in range(1,7)]
        names=['joint_4','Bearing','joint_2','Bearing','joint_1','joint_6','joint_3','joint_5']
        fields,missing=joint_fields(names,{'effort':[4,99,2,88,1,6,3,5]},expected)
        self.assertEqual(fields['joint_torque_nm'],[1,2,3,4,5,6]);self.assertEqual(fields['ignored_duplicate_joint_names'],['Bearing'])
        with self.assertRaises(ValueError):joint_fields(['joint_1','joint_1'],{'effort':[1,2]},expected)

    def test_no_position_or_velocity_required(self):
        p=sample(0,2);p.pop('joint_positions_deg');p.pop('joint_velocities_deg_s')
        d=analyze_load([record([p])]);s=d['rows'][0]['before'];self.assertEqual(s['max_abs'],2);self.assertIsNone(s['peak']['q']);self.assertIsNone(s['peak']['v'])
    def test_no_nm_from_legacy_field_name(self):
        p=sample(0,2);p.pop('joint_efforts');p['joint_torque_nm']=[2]*6
        d=analyze_load([record([p])]);self.assertEqual(d['summary'][0]['joints'],6);self.assertEqual(d['rows'][0]['before']['unit'],'미확인')
    def test_normalizer_preserves_q_when_effort_bad_and_empty(self):
        names=['joint_'+str(i) for i in range(1,7)]
        for values,status in (([1],'invalid_length'),([],'empty')):
            fields,_=joint_fields(names,{'position':[math.pi]*6,'effort':values},names)
            self.assertEqual(fields['effort_status'],status);self.assertEqual(fields['q_deg'],[180]*6);self.assertNotIn('joint_efforts',fields)
    def test_same_timestamp_position_velocity_only(self):
        # No joining a feedback sample from another topic onto an effort-only sample.
        ps=[sample(0,2)];ps[0].pop('joint_positions_deg');ps[0].pop('joint_velocities_deg_s')
        ps.append(dict(t=0,side='mount_left',phase='pick',wheel='FL',q_deg=[99]*6))
        s=analyze_load([record(ps)])['rows'][0]['before'];self.assertIsNone(s['peak']['q'])
    def test_mixed_clock_bases_not_weighted_together(self):
        p=sample(.1,9,time_basis='recording_clock_unknown')
        s=analyze_load([record([sample(0,1),p])],payload={'max_gap_s':1})['rows'][0]['before'];self.assertIsNone(s['observed_s'])

class JointLoadServiceTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.store=Store(Path(self.tmp.name)/'lab.db')
    def test_effort_only_record_list_and_detail(self):
        p=sample(0,5);p.pop('joint_positions_deg');p.pop('joint_velocities_deg_s')
        a=self.store.put('imported',record([p]))['id'];c=load_choices(self.store)[0];self.assertEqual(c['effort_samples'],1)
        service=JointLoad(self.store);d=service.analyze({'before':a});self.assertNotIn('_traces',d)
        detail=service.trace({'analysis_id':d['analysis_id'],'row_id':'mount_left:joint_1'});self.assertEqual(detail['series'][0]['lines'][0][0]['e'],5)
    def test_shared_angle_range_reuses_traversal_module(self):
        ids=[]
        for factor in (1,2):
            ps=[sample(i/10,2*factor) for i in range(11)]
            for i,p in enumerate(ps):p['joint_positions_deg']['joint_1']=i*10
            ids.append(self.store.put('imported',record(ps))['id'])
        service=JointLoad(self.store);d=service.analyze(dict(before=ids[0],after=ids[1]));detail=service.trace(dict(analysis_id=d['analysis_id'],row_id='mount_left:joint_1',shared=True,mode='manual',start_deg=30,end_deg=60))
        row=detail['shared_ranges'][0];self.assertTrue(row['comparable']);self.assertAlmostEqual(row['before_time_s'],.3);self.assertEqual(row['before']['max_abs'],2);self.assertEqual(row['after']['max_abs'],4)
    def test_shared_angle_range_respects_selected_time_window(self):
        ids=[]
        for _ in range(2):
            ps=[sample(i/10,2) for i in range(11)]
            for i,p in enumerate(ps):p['joint_positions_deg']['joint_1']=i*10
            ids.append(self.store.put('imported',record(ps))['id'])
        service=JointLoad(self.store);d=service.analyze(dict(before=ids[0],after=ids[1],time_start=.5,time_end=1))
        detail=service.trace(dict(analysis_id=d['analysis_id'],row_id='mount_left:joint_1',shared=True,mode='manual',start_deg=30,end_deg=60))
        self.assertFalse(detail['shared_ranges'][0]['comparable'])
        self.assertIsNone(detail['shared_ranges'][0]['before_time_s'])
    def test_effort_only_live_checkpoint_survives_missing_position(self):
        live=LiveHub(self.store);live.health('CONNECTED')
        live.ingest('/mount_robot/left/joint_states','sensor_msgs/msg/JointState',dict(header={'stamp':{'sec':1,'nanosec':0}},name=['joint_'+str(i) for i in range(1,7)],position=[],velocity=[],effort=[3]*6))
        live.close();choices=load_choices(self.store);self.assertEqual(choices[0]['effort_samples'],6)
        d=JointLoad(self.store).analyze({'before':choices[0]['id']});self.assertEqual(d['summary'][0]['max_abs'],3);self.assertIsNone(d['summary'][0]['peak']['q'])

    def test_live_empty_no_fake_data_then_real_effort_and_disconnection(self):
        live=LiveHub(self.store);service=JointLoad(self.store,live)
        self.assertEqual(service.analyze({'source':'live'})['summary'][0]['samples'],0)
        live.health('CONNECTED');live.ingest('/mount_robot/left/joint_states','sensor_msgs/msg/JointState',dict(header={'stamp':{'sec':0,'nanosec':0}},name=['joint_'+str(i) for i in range(1,7)],position=[0]*6,velocity=[0]*6,effort=[2]*6))
        d=service.analyze({'source':'live'});self.assertEqual(d['summary'][0]['samples'],6);self.assertFalse(d['live']['stale'])
        live.health('DISCONNECTED');self.assertTrue(service.analyze({'source':'live'})['live']['stale']);live.close()
        c=load_choices(self.store);self.assertEqual(c[0]['effort_samples'],6)
