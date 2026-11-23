import importlib.util
from pathlib import Path
from types import SimpleNamespace as Obj
import unittest

spec = importlib.util.spec_from_file_location('flight_evidence', Path(__file__).resolve().parents[1] / 'scripts/flight_evidence.py')
flight = importlib.util.module_from_spec(spec)
spec.loader.exec_module(flight)


def stamp(t):
    return Obj(to_sec=lambda: t)


def telemetry(t, moving=False, grounded=False):
    header = Obj(stamp=stamp(t))
    p = Obj(x=0., y=0., z=0. if grounded else 1.)
    return {
        '/mavros/local_position/odom': Obj(_type='nav_msgs/Odometry', header=header,
            pose=Obj(pose=Obj(position=p)), twist=Obj(twist=Obj(linear=Obj(x=0., y=0., z=1. if moving else 0.)))),
        '/mavros/state': Obj(_type='mavros_msgs/State', header=header, connected=True, armed=not grounded),
        '/mavros/extended_state': Obj(_type='mavros_msgs/ExtendedState', header=header,
            LANDED_STATE_ON_GROUND=1, LANDED_STATE_IN_AIR=2, landed_state=1 if grounded else 2)
    }


class FlightTest(unittest.TestCase):
    namespaces = ['/vehicle_a', '/vehicle_b']

    def setUp(self):
        self.flight = flight.Flight(self.namespaces, '/command', '/go')
        self.clock(1)
        self.command('takeoff')

    def clock(self, t):
        self.flight.observe('/clock', Obj(_type='rosgraph_msgs/Clock', clock=stamp(t)))

    def command(self, command):
        self.flight.observe('/command', Obj(_type='std_msgs/String', data=command))

    def move(self):
        self.flight.observe('/go', Obj(_type='std_msgs/Empty'))

    def sample(self, t, places=None, **conditions):
        self.clock(t)
        for ns in self.namespaces if places is None else places:
            for field, msg in telemetry(t, **conditions).items():
                self.flight.observe(ns+field,msg)

    def hover(self, **kwargs):
        for tick in range(10, 23):
            self.sample(tick / 10, **kwargs)

    def test_complete_flight(self):
        self.hover()
        self.move()
        for tick in range(23, 41):
            self.sample(tick / 10, moving=True)
        self.command('land')
        for tick in range(40, 55):
            self.sample(tick / 10, grounded=True)
        receipt = self.flight.result()
        self.assertAlmostEqual(receipt['missionDurationS'], 1.8)
        self.assertEqual(receipt['landed'], 5.4)

    def test_partial_unsettled_duplicate_stale(self):
        for mode in ('partial', 'moving', 'duplicate', 'stale', 'rewind'):
            with self.subTest(mode=mode):
                self.setUp()
                self.hover(places=self.namespaces[:1] if mode=='partial' else None, moving=mode=='moving')
                if mode == 'duplicate':
                    self.move()
                if mode == 'stale':
                    self.clock(9.0)
                with self.assertRaises(ValueError):
                    if mode=='rewind':
                        self.clock(2.0)
                    else:
                        self.move()

    def test_incomplete_landing(self):
        self.hover()
        self.move()
        for tick in range(23, 71):
            self.sample(tick / 10, moving=True)
        self.command('land')
        for tick in range(70, 82):
            self.sample(tick/10, places=self.namespaces[:1], grounded=True)
        with self.assertRaises(ValueError):
            self.flight.result()

    def test_single_cached_sample_cannot_establish_dwell(self):
        for tick in range(10, 23):
            self.clock(tick/10)
            for ns in self.namespaces:
                for field, msg in telemetry(1).items():
                    self.flight.observe(ns+field,msg)
        with self.assertRaises(ValueError):
            self.move()

    def test_position_drift_despite_zero_reported_speed(self):
        for tick in range(10, 24):
            self.clock(tick / 10)
            for ns in self.namespaces:
                samples = telemetry(tick / 10)
                samples['/mavros/local_position/odom'].pose.pose.position.x = tick * .04
                for field, msg in samples.items():
                    self.flight.observe(ns + field, msg)
        with self.assertRaisesRegex(ValueError, 'stable hover'):
            self.move()

    def test_paused_clock_cannot_establish_or_time_mission(self):
        for _ in range(20):
            self.sample(1)
        with self.assertRaisesRegex(ValueError, 'stable hover'):
            self.move()
        self.hover()
        self.move()
        with self.assertRaisesRegex(ValueError, 'positive ROS-time'):
            self.command('land')

    def test_disarm_or_missing_slot_during_mission(self):
        for mode in ('premature-disarm', 'missing'):
            with self.subTest(mode=mode):
                self.setUp()
                self.hover()
                self.move()
                with self.assertRaisesRegex(ValueError, 'mission'):
                    if mode == 'missing':
                        self.clock(4.0)
                        self.command('land')
                    else:
                        self.sample(2.3, grounded=True)

    def test_requires_distinct_full_fleet(self):
        for ns in ([], ['/a','/a'], ['relative']):
            with self.assertRaises(ValueError):
                flight.Phase(ns)


if __name__ == '__main__':
    unittest.main()
