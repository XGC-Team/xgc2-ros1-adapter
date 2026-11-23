#!/usr/bin/env python3
"""Real ROS time and per-slot command/evidence contract on a private master."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time

import rosgraph
import rospy
from mavros_msgs.msg import PositionTarget
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, String


def wait(predicate):
    until = time.monotonic() + 5
    while time.monotonic() < until:
        if predicate():
            return
        time.sleep(.01)
    raise AssertionError("timed out waiting for bridge evidence")


def as_ns(stamp):
    return stamp["sec"] * 10**9 + stamp["nsec"]


def exercise(binary):
    root = rospy.get_name()
    slots = [f"/air{i}" for i in range(8)]
    routes = [dict(namespace=s, input=s+"/candidate", output=s+"/enrolled") for s in slots]
    settings = dict(routes=routes, move_topic=root+"/admitted", command_topic=root+"/command",
                    event_topic=root+"/events", dispatch_topic=root+"/dispatch",
                    stale_hold_s=.2, max_lead_s=.1, hold_rate_hz=20.)
    rospy.set_param("/bridge", settings)
    rospy.set_param("/bad_bridge", dict(settings, routes=[routes[0], dict(routes[1], output=routes[0]["input"])]))
    assert subprocess.run([binary, "__name:=bad_bridge"], timeout=6).returncode != 0

    if len(sys.argv) == 3:
        launch_args = ["roslaunch", sys.argv[2], "routes:="+json.dumps(routes)]
        launch_args.extend(k+":="+str(v) for k,v in settings.items() if k!="routes")
        proc = subprocess.Popen(launch_args, start_new_session=True)
    else:
        proc = subprocess.Popen([binary, "__name:=bridge"])
    try:
        clock = rospy.Publisher("/clock", Clock, queue_size=4, latch=True)
        move = rospy.Publisher(settings["move_topic"], Empty, queue_size=2)
        command = rospy.Publisher(settings["command_topic"], String, queue_size=4)
        inputs = [rospy.Publisher(s["input"], PositionTarget, queue_size=5) for s in routes]
        outputs = [[] for _ in routes]
        subs = [rospy.Subscriber(s["output"], PositionTarget, outputs[i].append, queue_size=20)
                for i,s in enumerate(routes)]
        events, audit = [], []
        subs += [rospy.Subscriber(settings[topic], String, lambda m,x=target:x.append(json.loads(m.data)), queue_size=100)
                 for topic,target in (("event_topic",events),("dispatch_topic",audit))]
        n0 = 1_700_000_000 * 10**9
        def stamp(ns): return rospy.Time(ns // 10**9, ns % 10**9)
        def advance(ms):
            clock.publish(Clock(stamp(n0 + ms*10**6)))
            time.sleep(.04)
        def pva(ms, x):
            m = PositionTarget()
            m.header.frame_id = "world"
            m.header.stamp = stamp(n0+int(ms*10**6))
            m.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            m.type_mask = PositionTarget.IGNORE_YAW_RATE
            m.position.x, m.velocity.y, m.acceleration_or_force.z = x, .75, .3
            m.yaw, m.yaw_rate = .4, .1
            return m
        wait(lambda: command.get_num_connections() and move.get_num_connections() and
             all(t.get_num_connections() for t in inputs) and all(s.get_num_connections() for s in subs))
        advance(0)
        for pub in inputs: pub.publish(pva(0, -11.))
        advance(100)
        assert not any(outputs)
        move.publish(Empty()); time.sleep(.04)
        inputs[0].publish(pva(0, -12.))
        bad = pva(100, -13.); bad.type_mask |= PositionTarget.FORCE
        inputs[0].publish(bad); bad = pva(100, -14.); bad.header.stamp = rospy.Time(); inputs[0].publish(bad)
        bad = pva(100, -15.); bad.coordinate_frame = PositionTarget.FRAME_BODY_NED; inputs[0].publish(bad)
        bad = pva(100, -16.); bad.velocity.z = float("nan"); inputs[0].publish(bad)
        inputs[0].publish(pva(301, -17.)); advance(120)
        assert not any(outputs)
        for i,pub in enumerate(inputs[:7]): pub.publish(pva(111.000001, i+1.))
        wait(lambda: len(audit) == 7 and all(outputs[:7]))
        assert all(abs(o[0].velocity.y-.75) < 1e-6 for o in outputs[:7])
        assert all(as_ns(e["sourceStamp"])==as_ns(e["effectiveStamp"])==n0+111000001 and
                   as_ns(e["bridgeStamp"])==n0+120000000 and e["kind"]=="forward" for e in audit)
        move.publish(Empty()); time.sleep(.03)
        advance(280); assert not events
        advance(380)
        wait(lambda: sum(e["kind"]=="stale_hold" for e in events)==7)
        assert all(as_ns(e["sourceStamp"])==n0+111000001 and as_ns(e["bridgeStamp"])==n0+380000000 for e in events)
        assert all(as_ns(e["holdStartStamp"])==as_ns(e["bridgeStamp"]) for e in events)
        assert not outputs[7]
        for i,row in enumerate(outputs[:7]):
            held = row[-1]
            assert held.position.x == i+1 and held.velocity.y == held.acceleration_or_force.z == held.yaw_rate == 0
            assert held.header.stamp == stamp(n0+380000000)
        inputs[0].publish(pva(111.000001, -18.)); inputs[0].publish(pva(101, -19.))
        inputs[0].publish(pva(290, -20.)); advance(430)
        assert len(events)==7
        # The controller owns effective time. This future segment passes immediately with its original stamp.
        inputs[0].publish(pva(480, 21.))
        wait(lambda: any(e["kind"]=="resume" for e in events))
        assert outputs[0][-1].header.stamp == stamp(n0+480000000)
        assert as_ns(events[-1]["effectiveStamp"])==n0+480000000 and as_ns(events[-1]["bridgeStamp"])==n0+430000000
        assert as_ns(events[-1]["holdStartStamp"])==n0+380000000
        advance(660); assert outputs[0][-1].velocity.y == .75
        for text in ["Land","Stop","Takeoff"]:
            command.publish(String(text)); time.sleep(.05)
            n=len(outputs[0]); advance(1000); inputs[0].publish(pva(1000, -22.)); time.sleep(.04)
            assert len(outputs[0])==n
            move.publish(Empty());time.sleep(.04);inputs[0].publish(pva(1000,22.));wait(lambda:len(outputs[0])==n+1)
        advance(300); n=len(outputs[0]);inputs[0].publish(pva(300, -23.));time.sleep(.04);assert len(outputs[0])==n
        move.publish(Empty());time.sleep(.04);inputs[0].publish(pva(300,23.));wait(lambda:len(outputs[0])==n+1)
        # An additional writer is visible through ROS topic connections, even with the fleet timer paused.
        other = rospy.Publisher(routes[0]["output"],PositionTarget,queue_size=1)
        wait(lambda: other.get_num_connections()>=2); other.publish(pva(300,-50.))
        wait(lambda: any(e["kind"]=="writer_conflict" for e in events))
        n=len(audit);advance(450);inputs[0].publish(pva(450,-24.));time.sleep(.04)
        assert len(audit)==n
        print("PASS: eight explicit routes, exact times, stale hold/resume, exclusive writer and flight gates")
    finally:
        if len(sys.argv) == 3:
            os.killpg(proc.pid, signal.SIGINT)
        else:
            proc.terminate()
        proc.wait(timeout=10)


def main():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1",0)); port=sock.getsockname()[1]
    with tempfile.TemporaryDirectory() as root:
        os.environ.update(ROS_MASTER_URI=f"http://127.0.0.1:{port}", ROS_HOME=root, ROS_IP="127.0.0.1")
        with open(Path(root)/"master.log","w") as output:
            process=subprocess.Popen(["roscore","-p",str(port)],stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                wait(lambda:rosgraph.is_master_online())
                rosgraph.Master("/setup").setParam("/use_sim_time",True)
                rospy.init_node("bridge_probe",disable_signals=True)
                exercise(sys.argv[1])
            finally:
                rospy.signal_shutdown("complete")
                os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=10)


if __name__=="__main__":
    main()
