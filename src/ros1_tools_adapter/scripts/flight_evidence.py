#!/usr/bin/python3
"""Measured ROS simulation flight gates, live at Start and from the sealed bags at Collect."""
import json
import math
import re
import sys
import threading
import time
from contextlib import ExitStack
from heapq import merge

NS = re.compile(r'/(?:[A-Za-z][A-Za-z0-9_]*)(?:/[A-Za-z][A-Za-z0-9_]*)*\Z')
SUFFIX = {'odom': '/mavros/local_position/odom', 'state': '/mavros/state',
          'land': '/mavros/extended_state'}
TYPES = {'odom': 'nav_msgs/Odometry', 'state': 'mavros_msgs/State', 'land': 'mavros_msgs/ExtendedState'}
# MAVROS state/extended state are published at 1 Hz by default. Motion is sampled at 100 Hz.
MAX_GAP = {'odom': .25, 'state': 1.5, 'land': 1.5}
DWELL = 1.0
MAX_SPEED = .2


class Phase:
    """Each stream must witness the requested condition over the same advancing ROS-time interval."""
    def __init__(self, namespaces, landed=False, after=0.):
        if not isinstance(namespaces, list) or not namespaces or any(
                not isinstance(n, str) or not NS.fullmatch(n) for n in namespaces):
            raise ValueError('expected nonempty frozen robot namespace list')
        if len(namespaces) != len(set(namespaces)):
            raise ValueError('duplicate robot namespace')
        self.topics = {ns + suffix: kind for ns in namespaces for kind, suffix in SUFFIX.items()}
        self.landed = landed
        self.after = after
        self.samples = {}
        self.anchor = {}
        self.in_mission = False

    def update(self, topic, msg):
        kind = self.topics[topic]
        if msg._type != TYPES[kind]:
            raise ValueError('unexpected message type on ' + topic)
        stamp = msg.header.stamp.to_sec()
        if not math.isfinite(stamp) or stamp <= 0:
            raise ValueError('invalid source stamp on ' + topic)
        if stamp < self.after:
            return
        if kind == 'odom':
            p, v = msg.pose.pose.position, msg.twist.twist.linear
            position = (p.x, p.y, p.z)
            speed = math.hypot(v.x, v.y, v.z)
            good = math.isfinite(speed) and all(math.isfinite(x) for x in position)
            if not self.in_mission:
                good = good and speed <= MAX_SPEED
                anchor = self.anchor.get(topic)
                if anchor and math.dist(position, anchor) > MAX_SPEED * DWELL:
                    good = False
                if good:
                    self.anchor.setdefault(topic, position)
                else:
                    self.anchor.pop(topic, None)
        elif kind == 'state':
            good = msg.connected and msg.armed == (not self.landed)
        else:
            good = msg.landed_state == (msg.LANDED_STATE_ON_GROUND if self.landed else msg.LANDED_STATE_IN_AIR)
        previous = self.samples.get(topic)
        if previous and stamp < previous[1]:
            raise ValueError('source clock went backwards on ' + topic)
        if self.in_mission and (not good or previous is None or stamp - previous[1] > MAX_GAP[kind]):
            raise ValueError('missing or non-airborne fleet evidence during mission on ' + topic)
        if not good:
            since = None
        elif previous and previous[0] is not None and stamp - previous[1] <= MAX_GAP[kind]:
            since = previous[0]
        else:
            since = stamp
        self.samples[topic] = (since, stamp)

    def ready(self, clock):
        if not clock or len(self.samples) != len(self.topics):
            return False
        # Every stream contains at least two distinct, continuously valid source stamps.
        # Their intervals overlap; the freshness allowance never extends the measured dwell.
        latest_start = 0
        earliest_end = math.inf
        for topic, (since, stamp) in self.samples.items():
            if since is None or not 0 <= clock - stamp <= MAX_GAP[self.topics[topic]]:
                return False
            latest_start = max(latest_start, since)
            earliest_end = min(earliest_end, stamp)
        return earliest_end - latest_start >= DWELL - 1e-8


class Flight:
    def __init__(self, namespaces, command, move):
        if not all(isinstance(t, str) and NS.fullmatch(t) for t in (command, move)) or command == move:
            raise ValueError('expected distinct absolute command and Move topics')
        self.namespaces = namespaces
        self.command, self.move = command, move
        self.phase = Phase(namespaces)
        if {command, move, '/clock'} & self.phase.topics.keys() or '/clock' in (command, move):
            raise ValueError('overlapping lifecycle topics')
        self.events = {}
        self.clock = None

    def observe(self, topic, msg):
        if topic == '/clock':
            if msg._type != 'rosgraph_msgs/Clock':
                raise ValueError('expected a ROS simulation clock')
            clock = msg.clock.to_sec()
            if not math.isfinite(clock) or clock < 0 or self.clock is not None and clock < self.clock:
                raise ValueError('simulation clock is invalid or rewound')
            self.clock = clock
        elif topic == self.command:
            if msg._type != 'std_msgs/String':
                raise ValueError('expected a string flight command')
            if msg.data == 'takeoff':
                if self.events or not self.clock:
                    raise ValueError('takeoff needs an initialized simulation clock and a new flight')
                self.events['takeoff'] = self.clock
                self.phase = Phase(self.namespaces, after=self.clock)
            elif msg.data == 'land':
                if 'move' not in self.events or 'land' in self.events or self.clock <= self.events['move']:
                    raise ValueError('expected one Land after a positive ROS-time mission')
                if not self.phase.ready(self.clock):
                    raise ValueError('mission lost fresh full-fleet evidence before Land')
                self.events['land'] = self.clock
                self.phase = Phase(self.namespaces, landed=True, after=self.clock)
        elif topic == self.move:
            if msg._type != 'std_msgs/Empty':
                raise ValueError('expected an Empty Move epoch')
            if tuple(self.events) != ('takeoff',) or not self.phase.ready(self.clock):
                raise ValueError('Move requires one takeoff and a fresh stable hover for every robot')
            self.events['move'] = self.clock
            self.phase.in_mission = True
        elif topic in self.phase.topics and 'takeoff' in self.events:
            self.phase.update(topic, msg)

    def result(self):
        if 'land' not in self.events or not self.phase.ready(self.clock):
            raise ValueError('flight ended without fresh stationary, landed and disarmed evidence for every robot')
        return dict(self.events, landed=self.clock, missionDurationS=self.events['land'] - self.events['move'])


def inspect_bags(request):
    import rosbag
    recording = request['recording']
    if not request['sessionId'] or not request['recordingRunId'] or not recording.get('recordingId') or recording.get('kind') != 'rosbag-set':
        raise ValueError('exact session, recording Run and collected rosbag-set required')
    parts = recording['parts']
    paths = [part['path'] for part in parts]
    if not paths or len(set(paths)) != len(paths):
        raise ValueError('expected distinct sealed bag volumes')
    flight = Flight(request['namespaces'], request['commandTopic'], request['moveTopic'])
    topics = list(flight.phase.topics) + [flight.command, flight.move, '/clock']
    with ExitStack() as stack:
        bags = [stack.enter_context(rosbag.Bag(path, 'r')) for path in paths]
        # Read only lifecycle topics. Merge split volumes by recorded time without buffering telemetry histories.
        for topic, msg, _ in merge(*(bag.read_messages(topics=topics) for bag in bags), key=lambda row: row[2]):
            flight.observe(topic, msg)
    return dict(flight.result(), sessionId=request['sessionId'], recordingRunId=request['recordingRunId'],
                recordingId=recording['recordingId'], namespaces=request['namespaces'])


def wait_phase(request, landed=False):
    import rospy
    from mavros_msgs.msg import ExtendedState, State
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    phase = Phase(request['namespaces'], landed=landed)
    gate = threading.Condition()
    clock_first = None
    clock_last = None
    clock_advanced_at = None
    failure = None

    def receive(msg, topic):
        nonlocal clock_first, clock_last, clock_advanced_at, failure
        with gate:
            try:
                if topic == '/clock':
                    value = msg.clock.to_sec()
                    if not math.isfinite(value) or value < 0 or clock_last is not None and value < clock_last:
                        raise ValueError('invalid or rewound simulation clock')
                    if clock_first is None:
                        clock_first = value
                        phase.after = value
                    if clock_last is None or value > clock_last:
                        clock_advanced_at = time.monotonic()
                    clock_last = value
                else:
                    phase.update(topic, msg)
            except ValueError as err:
                failure = str(err)
                gate.notify()

    rospy.init_node('xgc_flight_phase', anonymous=True, disable_signals=True)
    if not rospy.get_param('/use_sim_time', False):
        raise ValueError('measured simulation flight requires /use_sim_time and /clock')
    types = {'state': State, 'land': ExtendedState, 'odom': Odometry}
    with ExitStack() as stack:
        for topic, kind in list(phase.topics.items()) + [('/clock', 'clock')]:
            sub = rospy.Subscriber(topic, Clock if kind == 'clock' else types[kind], receive, topic, queue_size=4)
            stack.callback(sub.unregister)
        until = time.monotonic() + (60 if landed else 15)
        with gate:
            while not rospy.is_shutdown():
                if failure:
                    raise ValueError(failure)
                if (clock_first is not None and clock_last - clock_first >= DWELL and
                        time.monotonic() - clock_advanced_at < 0.5 and phase.ready(clock_last)):
                    return dict(sessionId=request['sessionId'], phase='landed' if landed else 'hover',
                                rosTime=clock_last, namespaces=request['namespaces'])
                remaining = until - time.monotonic()
                if remaining <= 0:
                    break
                gate.wait(min(.05, remaining))
    raise ValueError('full fleet did not reach stable ' + ('ground contact and disarm' if landed else 'armed hover'))


def main():
    request = json.load(sys.stdin)
    if request.get('runMode') != 'simulation' or not request.get('sessionId'):
        raise ValueError('a frozen simulation Session is required')
    # Core runs finite commands directly without starting a shell to source Catkin.
    sys.path.insert(0, '/opt/ros/noetic/lib/python3/dist-packages')
    if sys.argv[1:] in (['hover'], ['landed']):
        value = wait_phase(request, landed=sys.argv[1] == 'landed')
    elif sys.argv[1:] == ['verify']:
        value = inspect_bags(request)
    else:
        raise ValueError('expected hover, landed or verify')
    print(json.dumps(value, allow_nan=False))


if __name__ == '__main__':
    try:
        main()
    except (KeyError, ValueError, OSError, RuntimeError) as error:
        sys.exit('flight evidence: ' + str(error))
