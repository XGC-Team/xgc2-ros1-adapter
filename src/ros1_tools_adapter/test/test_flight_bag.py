"""End-to-end measurement decoding with two native ROS bag volumes and eight MAVROS slots."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

import rosbag
import rospy
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, String

spec = importlib.util.spec_from_file_location('flight_evidence', Path(__file__).resolve().parents[1] / 'scripts/flight_evidence.py')
flight = importlib.util.module_from_spec(spec)
spec.loader.exec_module(flight)


class FlightBagTest(unittest.TestCase):
    def test_verified_and_incomplete_volumes(self):
        roster = ['/robot%d' % i for i in range(1, 9)]
        with tempfile.TemporaryDirectory() as tmp:
            volumes = [str(Path(tmp)/('part-%d.bag' % i)) for i in (0, 1)]
            for volume, ticks in zip(volumes, (range(10, 41), range(41, 71))):
                with rosbag.Bag(volume, 'w', compression='lz4') as bag:
                    for tick in ticks:
                        stamp = rospy.Time.from_sec(tick/10.)
                        bag.write('/clock', Clock(clock=stamp), stamp)
                        if tick in (10, 42):
                            bag.write('/pilot', String(data='takeoff' if tick == 10 else 'land'), stamp)
                        landed = tick >= 43
                        for namespace in roster:
                            odom, state, contact = Odometry(), State(), ExtendedState()
                            for msg in (odom, state, contact):
                                msg.header.stamp = stamp
                            odom.pose.pose.position.z = 0. if landed else 1.
                            state.connected = True
                            state.armed = not landed
                            contact.landed_state = ExtendedState.LANDED_STATE_ON_GROUND if landed else ExtendedState.LANDED_STATE_IN_AIR
                            for suffix, msg in (('/mavros/local_position/odom', odom), ('/mavros/state', state),
                                                ('/mavros/extended_state', contact)):
                                bag.write(namespace + suffix, msg, stamp)
                        if tick == 30:
                            bag.write('/admit', Empty(), stamp)
            receipt = dict(kind='rosbag-set', recordingId='immutable-set', parts=[dict(path=x) for x in volumes])
            args = dict(sessionId='session-A', recordingRunId='root-recording-run', recording=receipt,
                        namespaces=roster, commandTopic='/pilot', moveTopic='/admit')
            actual = flight.inspect_bags(args)
            self.assertEqual(actual['namespaces'], roster)
            self.assertAlmostEqual(actual['missionDurationS'], 1.2)
            with self.assertRaisesRegex(ValueError, 'fresh stable hover'):
                flight.inspect_bags(dict(args, namespaces=roster + ['/missing']))
            with self.assertRaisesRegex(ValueError, 'disarmed'):
                flight.inspect_bags(dict(args, recording=dict(receipt, parts=receipt['parts'][:1])))


if __name__ == '__main__':
    unittest.main()
