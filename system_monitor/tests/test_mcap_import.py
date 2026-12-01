"""Real CDR serialization + compressed MCAP, without ROS or production data."""
import io
import math
import json
import unittest
from mcap.writer import Writer, CompressionType
from rosbags.typesys import Stores, get_typestore
from cn7_monitor.actuator_web.mcap_import import import_mcap


class McapTests(unittest.TestCase):
    def bag(self, records, compression=CompressionType.ZSTD, schema=True):
        store = get_typestore(Stores.ROS2_JAZZY)
        source = io.BytesIO()
        writer = Writer(source, compression=compression)
        writer.start(profile='ros2')
        channels = {}
        for t, topic, typ, msg in records:
            if topic not in channels:
                sid = writer.register_schema(typ, 'ros2msg', b'') if schema else 0
                channels[topic] = writer.register_channel(topic, 'cdr', sid, metadata={'type': typ})
            writer.add_message(channels[topic], int(t*1e9), bytes(store.serialize_cdr(msg, typ)), int(t*1e9))
        writer.finish()
        source.seek(0)
        return source

    def records(self):
        import numpy as np
        types = get_typestore(Stores.ROS2_JAZZY).types
        string = types['std_msgs/msg/String']
        stamp = types['builtin_interfaces/msg/Time'](2, 0)
        header = types['std_msgs/msg/Header'](stamp, '')
        joint = types['sensor_msgs/msg/JointState'](header, [f'joint_{i}' for i in range(1,7)],
                    np.array([math.pi]*6), np.array([math.pi/2]*6), np.array([2.]*6))
        base = '/mount_robot/left/'
        return [(1, base+'cmd', 'std_msgs/msg/String', string('FL:pick')),
                (2, base+'joint_states', 'sensor_msgs/msg/JointState', joint),
                (2.5, base+'feedback', 'std_msgs/msg/String', string(json.dumps({'slot':'mount_left','job':'FL:pick','ctrl':{'force_n':12,'gap_mm':3}}))),
                (3, base+'state', 'std_msgs/msg/String', string('FL:pick:done'))]

    def test_compressed_cdr_units_timing_and_partial_result(self):
        record = import_mcap(self.bag(self.records()), {'robot':'mount','filename':'test.mcap'})
        p = next(p for p in record['telemetry'] if 'q_deg' in p)
        self.assertAlmostEqual(p['q_deg'][0], 180)
        self.assertAlmostEqual(p['dq_deg_s'][0], 90)
        self.assertEqual(p['joint_torque_nm'], [2]*6)
        self.assertEqual(record['phases'][0]['duration'], 2)
        self.assertEqual(record['metrics']['max_force_n'], 12)
        self.assertEqual(record['mcap']['step_results'][0]['result'], 'done')
        self.assertTrue(record['observation']['partial'])
        self.assertNotIn('sim_time_s', record['metrics'])

    def test_lz4_and_schema_less_standard_type(self):
        result = import_mcap(self.bag(self.records(), CompressionType.LZ4, schema=False), {'robot':'mount'})
        self.assertEqual(len(result['phases']), 1)

    def test_wrong_robot_and_corrupted_file_are_rejected(self):
        with self.assertRaises(ValueError):
            import_mcap(self.bag(self.records()), {'robot':'fasten'})
        with self.assertRaises(ValueError):
            import_mcap(io.BytesIO(b'broken'), {'robot':'mount'})

    def test_unmatched_end_does_not_create_duration(self):
        result = import_mcap(self.bag(self.records()[1:]), {'robot':'mount'})
        self.assertEqual(result['phases'], [])

    def test_recording_clock_reset_rejected(self):
        records=[(t+10,topic,typ,msg) for t,topic,typ,msg in self.records()]
        with self.assertRaises(ValueError):
            import_mcap(self.bag(records+[self.records()[0]]), {'robot':'mount'})

    def test_parallel_sides_are_kept_separate(self):
        types=get_typestore(Stores.ROS2_JAZZY).types
        records=self.records()
        records += [(1.1, '/mount_robot/right/cmd', 'std_msgs/msg/String', types['std_msgs/msg/String']('FR:pick')),
                    (3.1, '/mount_robot/right/state', 'std_msgs/msg/String', types['std_msgs/msg/String']('FR:pick:fail:slip'))]
        result=import_mcap(self.bag(sorted(records,key=lambda x:x[0])), {'robot':'mount'})
        self.assertEqual({p['side'] for p in result['phases']}, {'mount_left','mount_right'})
        self.assertEqual([p['result'] for p in result['mcap']['step_results']], ['done','fail:slip'])


if __name__=='__main__':
    unittest.main()
