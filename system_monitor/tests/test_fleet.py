from dataclasses import replace
import unittest
from cn7_monitor.model import defaults
from cn7_monitor.fleet import Fleet, PALETTE, vehicle_color, phase_region

def fleet():
    return Fleet([replace(b,topic='/state',message_type='cn7_msgs/msg/State',field=b.id.replace('.','_')) for b in defaults()])

def send(f,vehicle,phase,cycle='1',now=0,**extra):
    return f.apply('/state','cn7_msgs/msg/State',dict(vehicle_id=vehicle,cycle_id=cycle,phase=phase,**extra),now)

class FleetTests(unittest.TestCase):
    def test_requested_six_colors_cycle(self):
        self.assertEqual([vehicle_color(i) for i in range(6)],PALETTE)
        self.assertEqual(vehicle_color(6),PALETTE[0])

    def test_two_vehicles_keep_independent_phase_and_color(self):
        f=fleet();a=send(f,'A','FRONT_MOUNT');b=send(f,'B','REAR_FASTEN')
        color=a.color;send(f,'A','FRONT_FASTEN',now=1)
        self.assertEqual(a.color,color);self.assertNotEqual(a.color,b.color)
        self.assertEqual(a.store.states['phase'].value,'FRONT_FASTEN')
        self.assertEqual(b.store.states['phase'].value,'REAR_FASTEN')

    def test_unidentified_message_cannot_change_any_vehicle(self):
        f=fleet();a=send(f,'A','WAITING')
        f.apply('/state','cn7_msgs/msg/State',{'phase':'COMPLETE'},1)
        self.assertEqual(a.store.states['phase'].value,'WAITING');self.assertEqual(f.unrouted,1)

    def test_expiry_is_per_vehicle(self):
        f=fleet();send(f,'A','WAITING');send(f,'B','FRONT_MOUNT',now=4);f.expire(6)
        rows={r['id']:r for r in f.snapshot(6)}
        self.assertIsNone(rows['A']['region']);self.assertEqual(rows['B']['region'],'CELL')

    def test_new_cycle_keeps_color_and_rejects_old_cycle(self):
        f=fleet();a=send(f,'A','COMPLETE');color=a.color
        send(f,'A','WAITING',cycle='2',now=1)
        send(f,'A','COMPLETE',cycle='1',now=2)
        self.assertEqual(a.store.states['phase'].value,'WAITING');self.assertEqual(a.color,color)

    def test_region_lookup_for_work_and_travel(self):
        self.assertEqual(phase_region('WAITING'),'WAIT')
        self.assertEqual(phase_region('FRONT_FASTEN'),'ZONE2')
        self.assertEqual(phase_region('REAR_MOUNT'),'ZONE2')
        self.assertEqual(phase_region('MOVE_ZONE3'),'ZONE3')
        self.assertEqual(phase_region('PLACED'),'DONE')
        self.assertEqual(phase_region('COMPLETE'),'CHARGE')
        self.assertIsNone(phase_region('INVALID'))
