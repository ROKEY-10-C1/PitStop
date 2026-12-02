import tempfile
import unittest
from pathlib import Path
from cn7_monitor.actuator_web.server import Store
from cn7_monitor.actuator_web.joint_timing import compare, choices, crossings


class JointTimingTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.store=Store(Path(self.temp.name)/'test.sqlite3')

    def put(self,speed=15,actor='mount_left',phase='transfer',wheel='FL'):
        points=[dict(t=i/10,q_deg=[20+speed*i/10]*6,side=actor,phase=phase,wheel=wheel) for i in range(40)]
        return self.store.put('imported',dict(name='test fixture',robot='mount',telemetry=points,phases=[]))['id']

    def test_same_angle_range_time_and_percentage(self):
        a,b=self.put(15),self.put(20)
        r=compare(self.store,dict(before=a,after=b,start_deg=30,end_deg=60))
        self.assertEqual(len(r['rows']),6)
        for row in r['rows']:
            self.assertAlmostEqual(row['before_s'],2)
            self.assertAlmostEqual(row['after_s'],1.5)
            self.assertAlmostEqual(row['change_pct'],-25)
            self.assertEqual(row['before_count'],1)
        self.assertEqual(choices(self.store)[0]['joint_samples'],40)

    def test_no_series_is_not_zero_time(self):
        a=self.store.put('imported',dict(name='DB summary',robot='all',telemetry=[],phases=[]))['id']
        r=compare(self.store,dict(before=a,after=self.put()))
        self.assertTrue(all(row['before_s'] is None and row['change_pct'] is None for row in r['rows']))

    def test_different_actors_phases_and_wheels_not_paired(self):
        a=self.put()
        for kwargs in (dict(actor='mount_right',wheel='FR'),dict(phase='insert'),dict(wheel='RL')):
            r=compare(self.store,dict(before=a,after=self.put(**kwargs)))
            self.assertTrue(all(row['change_pct'] is None for row in r['rows']))

    def test_gap_reset_reverse_and_incomplete_are_not_interpolated(self):
        for points in ([(0,20),(2,70)],[(1,20),(0,70)],[(0,40),(.1,70)],[(0,20),(.1,40),(.2,35),(.3,70)]):
            self.assertEqual(crossings(points,30,60,.25),[])
        self.assertEqual(crossings([(0,20),(.1,220)],30,60,.25),[])

    def test_descending_and_pause(self):
        self.assertAlmostEqual(crossings([(0,70),(.1,50),(.2,20)],60,30,.25)[0],.1166666666667)
        result=crossings([(0,20),(.1,40),(.2,40),(.3,70)],30,60,.25)
        self.assertAlmostEqual(result[0],.2166666666667)

    def test_repeated_passes_report_mean_for_explicit_range(self):
        a=self.put(15)
        item=self.store.get(a)
        item['telemetry']+= [{**p,'t':p['t']+5} for p in item['telemetry']]
        repeated=self.store.put('imported',item)['id']
        r=compare(self.store,dict(before=repeated,after=self.put(20),start_deg=30,end_deg=60))
        self.assertEqual(r['rows'][0]['before_count'],2)
        self.assertAlmostEqual(r['rows'][0]['before_s'],2)

    def test_identical_selection_and_invalid_range_rejected(self):
        a,b=self.put(),self.put()
        for args in (dict(before=a,after=a),dict(before=a,after=b,start_deg=30,end_deg=30),dict(before=a,after=b,max_gap_s=0)):
            with self.assertRaises(ValueError):compare(self.store,args)


if __name__=='__main__':unittest.main()
