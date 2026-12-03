"""Exercise the Python code embedded in the actual trusted recording recipe.

No ROS installation is required for unit/recipe-stub tests. These tests do not
claim camera precision, a live ROS transport, or native rosbag acquisition.
"""
import ast
import copy
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from xmlrpc.server import SimpleXMLRPCServer


def recipe_script():
    override = os.environ.get("RECORD_FACTS_TEST_SCRIPT")
    if override:
        return Path(override).read_text()
    return (Path(__file__).resolve().parents[1] / "scripts/rosbag_recorder.py").read_text()

SCRIPT = recipe_script()
RUNTIME_SCRIPT = SCRIPT[:SCRIPT.index('try:\n    if sys.argv[1:] == ["--prepare"]:')] + SCRIPT[SCRIPT.index('\ndef require_archive_path'):]
SIM_RECORDER = "lib/xgc_ros1_tools_adapter/xgc_ros1_tools_adapter_rosbag_sim_record"

# These recipe tests exercise recording facts and archive finalization, not the
# SDK transport. Keep that boundary explicit, like the ROS and rosbag stubs.
RECORDER_TRANSPORT_STUB = '''
import sys, types
from unittest.mock import Mock
xrpc = types.ModuleType("xgc2_xrpc")
xrpc.Endpoint = lambda kind, address: types.SimpleNamespace(kind=kind, address=address)
xrpc.ServiceRef = lambda target, service, version, instance, protocol, endpoint: types.SimpleNamespace(
    target_id=target, service=service, api_version=version, instance_id=instance,
    protocol=protocol, endpoint=endpoint)
xrpc.Fault = RuntimeError
xrpc.Runtime = Mock(return_value=Mock(spec=["close"]))
xrpc.Host = Mock(return_value=Mock(spec=["start", "close"]))
xrpc.Host.return_value.start.return_value = xrpc.Host.return_value
sys.modules["xgc2_xrpc"] = xrpc
'''

module = ast.parse(SCRIPT)
namespace = {}
# Compile production imports/class without launching the recorder at import.
selected = [node for node in module.body if isinstance(node, (ast.Import, ast.ImportFrom)) or
            isinstance(node, ast.ClassDef) and node.name == "RecordFacts" or
            isinstance(node, ast.FunctionDef) and node.name == "local_world_receipt_clock"]
exec(compile(ast.Module(body=selected, type_ignores=[]), "record-recipe", "exec"), namespace)
RecordFacts = namespace["RecordFacts"]


def master_probe(test, server=None, get_uri=None):
    if server is None:
        server = SimpleXMLRPCServer(("127.0.0.1", 0), logRequests=False)
    uri = "http://127.0.0.1:%s" % server.server_address[1]
    server.register_function(get_uri or (lambda _caller: [1, "uri", uri]), "getUri")
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    test.addCleanup(server.server_close)
    test.addCleanup(server.shutdown)
    return uri


def applied(sequence=1, instance="epoch-A", gain=2.5, event="applied", ros=None):
    return {
        "schemaVersion": 1,
        "source": {"id": "camera:world:optical", "kind": "camera-extrinsic",
                   "instanceId": instance, "resolutionId": "frozen-selection-A"},
        "sequence": sequence, "event": event, "evidence": "producer-applied",
        "effectiveAt": {"rosTimeNs": str(ros if ros is not None else sequence * 10),
                        "unixTimeNs": str(900000000000000000 + sequence),
                        "monotonicTimeNs": str(sequence * 100)},
        "values": {"gain": gain, "groundZ": None,
                   "transforms": [{"parentFrame": "world", "childFrame": "optical",
                                   "translation": [1.0, 2.0, 3.0], "quaternionXyzw": [0, 0, 0, 1]}]},
        "provenance": {"boundary": "complete-tf-chain-broadcast-returned",
                       "appliesTo": "camera-transform-publication",
                       "overrides": [{"source": "workflow-binding", "value": gain}]},
    }


class RecordFactsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.facts = RecordFacts({}, str(self.directory / "record"))

    def document(self):
        result = {}
        self.facts.snapshot(result)
        return result["recordFacts"]

    def body(self, event, directory=None):
        return (Path(directory or self.facts.directory) / event["content"]["relativePath"]).read_bytes()

    def test_only_central_local_simulation_uses_the_frozen_world_clock(self):
        clock = namespace["local_world_receipt_clock"]
        endpoint = str(self.directory / "world.sock")
        context = {"runMode": "simulation", "targetId": "local", "scene": {"simulator": "xsim"},
                   "experimentType": "simulation-only", "endpoints": {"world": endpoint}}
        self.assertIsNone(clock(context))  # Existing installed worlds still work.
        Path(endpoint + ".clock-v1").touch()
        self.assertEqual(clock(context), endpoint)
        for replacement in ({"runMode": "physical"}, {"runMode": "hybrid"}, {"targetId": "edge"},
                            {"slotId": "uav1"}, {"recordingEndpoint": {"targetId": "local"}},
                            {"experimentType": "onboard"}, {"scene": {"simulator": "gazebo"}}):
            with self.subTest(replacement=replacement):
                self.assertIsNone(clock(dict(context, **replacement)))

    def test_file_revisions_are_portable_and_do_not_claim_applied(self):
        source = self.directory / "intrinsics.yaml"
        declaration = {"role": "intrinsic", "path": str(source)}
        self.facts.file(declaration, "calibration-file")
        source.write_bytes(b"K: [100, 0, 50]\n")
        self.facts.file(declaration, "calibration-file")
        self.facts.file(declaration, "calibration-file")
        source.write_bytes(b"K: [200, 0, 50]\n")
        self.facts.file(declaration, "calibration-file")
        source.unlink()
        self.facts.file(declaration, "calibration-file")
        events = self.document()["events"]
        self.assertEqual(len(events), 4)
        self.assertEqual(events[0]["evidence"], "unavailable")
        self.assertNotIn("content", events[0])
        destination = self.directory / "elsewhere"
        shutil.copytree(self.facts.directory, destination)
        shutil.rmtree(self.facts.directory)
        self.assertEqual(self.body(events[1], destination), b"K: [100, 0, 50]\n")
        self.assertEqual(self.body(events[2], destination), b"K: [200, 0, 50]\n")
        for event in events[1:3]:
            self.assertEqual(event["evidence"], "snapshot-observed")
            self.assertIsNone(event["validUntil"])
            self.assertEqual(hashlib.sha256(self.body(event, destination)).hexdigest(), event["content"]["sha256"])

    def test_parent_segment_source_copies_to_role_destination_not_raw_path(self):
        (self.directory / "ros1_ws").mkdir()
        install = self.directory / "ws_impc_dr/install"
        install.mkdir(parents=True)
        source = install / "build-inputs.yaml"
        source.write_bytes(b"K: 1\n")
        path = str(self.directory / "ros1_ws" / ".." / "ws_impc_dr/install/build-inputs.yaml")
        self.assertNotEqual(os.path.normpath(path), path)
        self.facts.file({"role": "build-inputs", "path": path}, "algorithm-file")
        event, = self.document()["events"]
        self.assertEqual(event["evidence"], "snapshot-observed")
        self.assertEqual(event["source"], "build-inputs")
        self.assertEqual(event["content"]["relativePath"],
                         "record-facts/algorithm-file-build-inputs-revision-000001.yaml")
        self.assertNotIn("..", event["content"]["relativePath"])
        self.assertNotIn(str(self.directory), event["content"]["relativePath"])
        self.assertEqual(self.body(event), b"K: 1\n")

    def test_only_declared_parameters_and_runtime_changes_are_observed(self):
        server = SimpleXMLRPCServer(("127.0.0.1", 0), logRequests=False)
        values = {"/controller/gain": 2.5}
        calls = []
        def get_parameter(caller, name):
            calls.append((caller, name))
            return [1, "ok", values[name]] if name in values else [-1, "missing", 0]
        server.register_function(get_parameter, "getParam")
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.facts.declarations = {"parameters": [{"name": "/controller/gain", "purpose": "final gain", "requestedValue": 1}]}
        with patch.dict(os.environ, {"ROS_MASTER_URI": "http://127.0.0.1:%s" % server.server_address[1]}):
            self.facts.poll()
            values["/controller/gain"] = 4.0
            self.facts.poll()
            del values["/controller/gain"]
            self.facts.poll()
            self.facts.poll()
            values["/controller/gain"] = 4.0
            self.facts.poll()
        events = self.document()["events"]
        self.assertEqual(len(events), 4)
        self.assertEqual(json.loads(self.body(events[0])), 2.5)
        self.assertEqual(json.loads(self.body(events[1])), 4.0)
        self.assertEqual(events[2]["evidence"], "unavailable")
        self.assertEqual(events[3]["evidence"], "snapshot-observed")
        self.assertTrue(all(name == "/controller/gain" for _, name in calls))
        self.assertEqual(self.facts.declarations["parameters"][0]["requestedValue"], 1)

    def test_actual_producer_raw_bytes_values_overrides_and_intervals(self):
        first = json.dumps(applied(1), indent=2)
        observed = {"unixTimeNs": "2", "monotonicTimeNs": "3"}
        self.facts.producer(first, observed)
        self.facts.producer(first, observed)  # Repeated latched message.
        self.facts.producer(json.dumps(applied(2, gain=8)), observed)
        self.facts.producer(json.dumps(applied(3, gain=8, event="stopped")), observed)
        events = self.document()["events"]
        self.assertEqual(len(events), 3)
        self.assertEqual(self.body(events[0]), first.encode())
        self.assertEqual(events[0]["validity"]["until"], applied(2)["effectiveAt"])
        self.assertEqual(events[1]["validity"]["endReason"], "stopped")
        self.assertIsNone(events[2]["validity"])
        self.assertEqual(events[0]["observedAt"]["unixTimeNs"], "2")
        self.assertEqual(json.loads(self.body(events[1]))["provenance"]["overrides"][0]["value"], 8)
        self.assertEqual(json.loads(self.body(events[0]))["values"]["transforms"][0]["translation"], [1, 2, 3])

    def test_late_recording_restart_and_sequence_gaps_never_fill_history(self):
        self.facts.producer(json.dumps(applied(7)), self.facts.clock())
        self.facts.producer(json.dumps(applied(9)), self.facts.clock())
        self.facts.producer(json.dumps(applied(1, instance="epoch-B")), self.facts.clock())
        result = self.document()
        events = result["events"]
        self.assertEqual(events[0]["continuity"], "prior-events-unobserved")
        self.assertEqual(events[0]["validity"]["endReason"], "sequence-gap")
        self.assertIsNone(events[0]["validity"]["until"])
        self.assertIsNone(events[1]["validity"]["until"])
        self.assertEqual(events[2]["source"]["instanceId"], "epoch-B")
        self.assertEqual(result["coverage"]["beforeObservation"], "unknown")

    def test_ros_clock_reset_is_not_a_synthetic_alignment(self):
        self.facts.producer(json.dumps(applied(1, ros=1000)), self.facts.clock())
        self.facts.producer(json.dumps(applied(2, ros=10)), self.facts.clock())
        result = self.document()
        self.assertEqual(result["events"][1]["continuity"], "ros-clock-regression")
        self.assertIsNone(result["events"][0]["validity"]["until"])
        self.assertEqual(result["coverage"]["clockAlignment"], "not-inferred")

    def test_invalid_or_non_finite_receipts_never_become_applied(self):
        bad = []
        for key, value in (("schemaVersion", 2), ("sequence", True), ("evidence", "requested"), ("event", "maybe")):
            body = applied()
            body[key] = value
            bad.append(json.dumps(body))
        body = applied()
        body["effectiveAt"]["rosTimeNs"] = "NaN"
        bad.append(json.dumps(body))
        bad.extend(['{"schemaVersion":1,"schemaVersion":1}', json.dumps(applied()).replace('2.5', 'NaN')])
        for text in bad:
            self.facts.enqueue("producer", "/xgc/record_facts", text)
            self.facts.process_messages()
        self.assertTrue(all(event["evidence"] == "unavailable" for event in self.document()["events"]))

    def test_sequence_conflict_is_rejected_without_overwriting_previous_bytes(self):
        self.facts.producer(json.dumps(applied()), self.facts.clock())
        with self.assertRaises(ValueError):
            self.facts.producer(json.dumps(applied(gain=99)), self.facts.clock())
        events = self.document()["events"]
        self.assertEqual(len(events), 1)
        self.assertEqual(json.loads(self.body(events[0]))["values"]["gain"], 2.5)

    def test_symlink_fifo_and_oversize_files_do_not_block_or_forge_hashes(self):
        regular = self.directory / "real"
        regular.write_bytes(b"secret")
        link = self.directory / "link"
        link.symlink_to(regular)
        fifo = self.directory / "fifo"
        os.mkfifo(fifo)
        large = self.directory / "large"
        with large.open("wb") as stream:
            stream.truncate(self.facts.MAX_BYTES + 1)
        started = time.monotonic()
        for path in (link, fifo, large):
            self.facts.file({"role": path.name, "path": str(path)}, "algorithm-file")
        self.assertLess(time.monotonic() - started, 1)
        self.assertTrue(all(event["evidence"] == "unavailable" and "content" not in event for event in self.document()["events"]))

    def test_overflow_and_shutdown_are_explicit_not_fake_complete(self):
        self.facts.MAX_EVENTS = 1
        self.facts.observation("parameter", "/gain", 1)
        self.facts.observation("parameter", "/gain", 2)
        for _ in range(300):
            self.facts.enqueue("producer", "/xgc/record_facts", json.dumps(applied()))
        document = {}
        self.facts.finish(document)
        result = document["recordFacts"]
        self.assertGreater(result["coverage"]["droppedEvents"], 0)
        self.assertEqual(result["coverage"]["pendingAtClose"], 256)
        self.assertEqual(result["status"], "closed")
        self.assertIsNotNone(result["observationEndedAt"])

    def test_manifest_revision_does_not_change_producer_wire_version(self):
        receipt = applied()
        self.assertEqual(receipt["schemaVersion"], 1)
        self.facts.producer(json.dumps(receipt), self.facts.clock())
        document = self.document()
        self.assertEqual(document["schemaVersion"], 2)
        self.assertEqual(document["contract"], "xgc.record-facts/v2")
        self.assertEqual(json.loads(self.body(document["events"][0]))["schemaVersion"], 1)

    def test_readable_names_and_empty_declarations(self):
        self.facts.declarations = {"calibrationFiles": None, "algorithmSidecarFiles": None, "parameters": None}
        self.facts.poll()
        self.facts.observation("parameter", "/controller/gain", 2)
        document = self.document()
        event = document["events"][0]
        self.assertIn("parameter-controller-gain-revision-", event["content"]["relativePath"])
        self.assertNotIn(event["content"]["sha256"], event["content"]["relativePath"])
        self.assertEqual(document["contract"], "xgc.record-facts/v2")
        self.assertEqual(document["schemaVersion"], 2)

    def test_ros_subscriptions_retain_late_producers_and_camera_observations(self):
        from types import SimpleNamespace as NS
        from unittest import mock
        callbacks = {}
        def subscribe(topic, message_type, callback, **options):
            callbacks[topic] = callback
            return NS(unregister=lambda: None)
        modules = {"rospy": NS(init_node=lambda *a, **k: None, Subscriber=subscribe),
                   "std_msgs": NS(), "std_msgs.msg": NS(String=object),
                   "sensor_msgs": NS(), "sensor_msgs.msg": NS(CameraInfo=object)}
        with mock.patch.dict(sys.modules, modules):
            self.facts.ros(["/xgc/camera/world"])
        self.assertEqual(set(callbacks), {"/xgc/record_facts", "/xgc/camera/world/camera_info"})
        callbacks["/xgc/record_facts"](NS(data=json.dumps(applied())))
        message = NS(header=NS(frame_id="camera_optical", stamp=NS(to_nsec=lambda: 120)),
            width=640, height=480, distortion_model="plumb_bob", D=[0], K=[1]*9,
            R=[1]*9, P=[1]*12, binning_x=0, binning_y=0,
            roi=NS(x_offset=0,y_offset=0,height=480,width=640,do_rectify=False))
        callbacks["/xgc/camera/world/camera_info"](message)
        self.facts.process_messages()
        message.K[0] = 2
        message.header.stamp.to_nsec = lambda: 130
        callbacks["/xgc/camera/world/camera_info"](message)
        self.facts.process_messages()
        events = self.document()["events"]
        camera = [event for event in events if event["kind"] == "camera-info"]
        self.assertEqual(len(camera), 2)
        self.assertEqual(camera[0]["observedAt"]["rosHeaderTimeNs"], "120")
        self.assertEqual(camera[1]["observedAt"]["rosHeaderTimeNs"], "130")
        self.assertEqual(json.loads(self.body(camera[0]))["K"][0], 1)
        self.assertTrue(all(event["evidence"] == "snapshot-observed" for event in camera))
        self.assertTrue(any(event["kind"] == "producer" and event["evidence"] == "producer-applied" for event in events))

    def test_native_recipe_still_finalizes_its_existing_record_identity(self):
        self.run_native_recipe()

    def _descendants(self, pid):
        found = set()
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            try:
                stat = (entry / "stat").read_text().rsplit(")", 1)[1].split()
            except (FileNotFoundError, PermissionError, ProcessLookupError, IndexError):
                continue
            if int(stat[1]) == pid:
                found.add(int(entry.name))
        return found

    def _armed_ros_master(self, sparse, topics, sim_time, admission_delay):
        # The fake recorder has actual child identity. The second connection
        # (or, without a publisher, its subscription) is delayed.
        published = topics[:1] if sparse else topics
        server = SimpleXMLRPCServer(("127.0.0.1", 0), logRequests=False)
        uri = "http://127.0.0.1:%s" % server.server_address[1]
        counts = self.arming_calls = {"graphs": 0, "bus": 0, "pid": 0, "subscriptions": 0,
                                      "timebase": 0, "masterUri": 0}

        def child_identity():
            # Select the real fake recorder and its configured ROS name.
            for recipe in self._descendants(os.getpid()):
                for pid in sorted(self._descendants(recipe)):
                    try:
                        argv = Path("/proc/%d/cmdline" % pid).read_bytes().split(b"\0")
                    except (FileNotFoundError, PermissionError):
                        continue
                    if any(arg.endswith(("/" + SIM_RECORDER).encode()) for arg in argv):
                        name = next((arg.split(b":=", 1)[1] for arg in argv if arg.startswith(b"__name:=")), b"")
                        return pid, "/" + name.decode() if name else "/record_%d" % pid
            return None, None

        def get_system_state(_caller):
            counts["graphs"] += 1
            pid, name = child_identity()
            publishers = [[topic, ["/fixture_publisher_%d" % index]] for index, topic in enumerate(published)]
            registered = topics[:1] if sparse and counts["subscriptions"] < 3 else topics
            subscribers = [[topic, [name]] for topic in registered] if pid else []
            return [1, "state", [publishers, subscribers, []]]

        def lookup_node(_caller, name):
            pid, child_name = child_identity()
            if pid is not None and name == child_name:
                return [1, "uri", uri]
            return [-1, "unknown node", ""]

        def get_pid(_caller):
            counts["pid"] += 1
            pid, _name = child_identity()
            return [1, "pid", pid] if pid is not None else [-1, "no child", 0]

        def get_bus_info(_caller):
            counts["bus"] += 1
            return [1, "bus", [[index, "/fixture_publisher_%d" % index, "i", "TCPROS", topic, index == 0 or counts["bus"] >= 3]
                               for index, topic in enumerate(published)]]

        def get_subscriptions(_caller):
            counts["subscriptions"] += 1
            known = topics[:1] if sparse and counts["subscriptions"] < 3 else topics
            return [1, "subscriptions", [[topic, "*"] for topic in known]]

        def get_param(caller, name):
            if caller != "/xgc_rosbag_ready" or name != "/use_sim_time":
                return [-1, "missing", 0]
            counts["timebase"] += 1
            return [-1, "missing", 0] if sim_time is None else [1, "found", sim_time]

        def get_uri(_caller):
            counts["masterUri"] += 1
            if child_identity()[0] is not None:
                raise AssertionError("native registrations started before the master answered")
            if admission_delay:
                time.sleep(admission_delay)
            return [1, "uri", uri]

        server.register_function(lambda _caller, _scope: [1, "topics", [[t, "std_msgs/String"] for t in published]],
                                 "getPublishedTopics")
        server.register_function(get_system_state, "getSystemState")
        server.register_function(lookup_node, "lookupNode")
        server.register_function(get_pid, "getPid")
        server.register_function(get_bus_info, "getBusInfo")
        server.register_function(get_subscriptions, "getSubscriptions")
        server.register_function(get_param, "getParam")
        return master_probe(self, server, get_uri)

    def assert_recorder_armed(self, sparse, *, clock_selected=False, sim_time=None, admission_delay=0):
        setup = '''
import json, threading, types
from pathlib import Path
def readiness_host(_address, routes, **kwargs):
    host = types.SimpleNamespace(close=lambda: None)
    def probe():
        call = types.SimpleNamespace(query="wait_ready_ms=30000", remaining=lambda: 3.0,
                                     check_cancelled=lambda: None)
        reply = routes[("GET", "/v1/describe")](call, None)
        reply["firstBagObservedAt"] = manifest["firstBagObservedAt"]
        reply["archiveExists"] = Path(manifest_path).is_file()
        result = Path(os.environ["RECORDER_READY_RESULT"])
        staging = result.with_suffix(".tmp")
        staging.write_text(json.dumps(reply))
        staging.replace(result)
    def start():
        threading.Thread(target=probe, daemon=True).start()
        return host
    host.start = start
    return host
xrpc.Host = readiness_host
'''
        topics = ["/xgc/record_facts", "/clock" if clock_selected else "/tf"]
        master_uri = self._armed_ros_master(sparse, topics, sim_time, admission_delay)
        document = self.run_native_recipe(setup, wait_for_ready=True, topics=topics, master_uri=master_uri)
        reply = json.loads((self.directory / "ready.json").read_text())
        self.assertTrue(reply["ready"])
        self.assertTrue(reply["archiveExists"])
        self.assertIsNone(reply["firstBagObservedAt"])
        self.assertEqual(self.arming_calls, {"graphs": 1, "bus": 1 if sparse else 3, "pid": 1,
                                             "subscriptions": 3 if sparse else 1, "timebase": 1, "masterUri": 1})
        timebase = reply["facts"]["timebase"]
        self.assertIs(timebase["useSimTime"], sim_time)
        self.assertEqual(timebase["rosMasterUri"], master_uri)
        self.assertEqual(timebase["clockPublisherObserved"], clock_selected and not sparse)
        self.assertEqual(timebase["clockRecorderSubscribed"], clock_selected)
        self.assertEqual(timebase["clockRecorderConnected"], clock_selected and not sparse)
        self.assertIsNone(timebase["clockSampleObserved"])
        # This fixture writes opaque bytes. Even with a publisher and an
        # inbound connection, the closed sample stays unknown.
        self.assertEqual(document["recordFacts"]["timebase"], timebase)

    def test_recorder_ready_releases_held_describe_before_any_bag_exists(self):
        # A valid initial answer can exceed the individual graph probe timeout.
        # The child creates its first bag only after describe returns.
        self.assert_recorder_armed(sparse=False, admission_delay=0.4)

    def test_external_master_admission_rejects_once_before_starting_recorder(self):
        calls = []
        def reject(caller):
            calls.append(caller)
            return [-1, "upstream not ready", ""]
        uri = master_probe(self, get_uri=reject)
        self.run_native_recipe(master_uri=uri, admission_rejected=True)
        self.assertEqual(calls, ["/xgc_rosbag_ready"])

    def test_unpublished_explicit_topic_still_needs_owned_registration(self):
        self.assert_recorder_armed(sparse=True)

    def test_clock_ready_records_publisher_and_sim_param_once(self):
        self.assert_recorder_armed(sparse=False, clock_selected=True, sim_time=True)

    def test_clock_wall_param_and_absent_publisher_are_distinct(self):
        self.assert_recorder_armed(sparse=True, clock_selected=True, sim_time=False)

    def test_blocked_ros_registration_and_shutdown_do_not_hold_the_recorder(self):
        # The callback crosses the real observer process pipe. Both registration
        # and its shutdown hook then hang, as rospy can do after losing a master.
        setup = '''import sys, types, time
def block(*args, **kwargs):
    while True:
        time.sleep(1)
rospy = types.ModuleType("rospy")
rospy.init_node = lambda *args, **kwargs: None
rospy.signal_shutdown = block
rospy.spin = block
def subscribe(topic, message_type, callback, **kwargs):
    callback(types.SimpleNamespace(data=RECEIPT))
    block()
rospy.Subscriber = subscribe
sys.modules["rospy"] = rospy
sys.modules["std_msgs"] = types.ModuleType("std_msgs")
sys.modules["std_msgs.msg"] = types.SimpleNamespace(String=object)
sys.modules["sensor_msgs"] = types.ModuleType("sensor_msgs")
sys.modules["sensor_msgs.msg"] = types.SimpleNamespace(CameraInfo=object)
'''.replace("RECEIPT", repr(json.dumps(applied())))
        document = self.run_native_recipe(setup)
        producers = [event for event in document["recordFacts"]["events"] if event["kind"] == "producer"]
        self.assertEqual(len(producers), 1)
        self.assertEqual(json.loads(self.body(producers[0], self.directory / "Experiments" / "Data")), applied())

    def run_native_recipe(self, setup="", wait_for_ready=False, topics=None, master_uri=None,
                          admission_rejected=False):
        if "sys.argv[1:]" not in SCRIPT:
            self.skipTest("standalone fragment run; full recipe exercised in isolated checkout")
        root = self.directory / "ros"
        native = root / SIM_RECORDER
        native.parent.mkdir(parents=True)
        source = self.directory / "calibration.yaml"
        source.write_text("K: 1\n")
        native.write_text("#!/usr/bin/env python3\nimport os,sys,time\nfrom pathlib import Path\na=sys.argv\np=Path(a[a.index('--output-name')+1]+'_0.bag.active')\np.write_bytes(b'bag-stub')\ntime.sleep(1.4)\nPath(os.environ['FACT_TEST_FILE']).write_text('K: 2\\n')\ntime.sleep(1.4)\np.rename(str(p)[:-7])\n")
        if wait_for_ready:
            body = native.read_text()
            body = body.replace("p.write_bytes(b'bag-stub')", """deadline=time.monotonic()+4
ready=Path(os.environ['RECORDER_READY_RESULT'])
while not ready.exists() and time.monotonic()<deadline:
    time.sleep(.01)
if not ready.exists():
    raise SystemExit('describe did not release before first bag')
import json
if not json.loads(ready.read_text())['ready']:
    raise SystemExit('recorder not ready before first bag')
p.write_bytes(b'bag-stub')""")
            native.write_text(body)
        native.chmod(0o700)
        topics = topics or ["/xgc/record_facts", "/tf"]
        manifest = {"schemaVersion": 1, "recordNamingVersion": 1, "recordingId": "a" * 32,
                    "recordingProfile": "general", "topics": topics, "estimatedBytes": 0,
                    "experimentName": "experiment", "runMode": "simulation", "targetId": "local",
                    "sessionId": "facts-session", "runId": "facts-test",
                    "factSources": {"calibrationFiles": [{"role": "calibration", "path": str(source)}]}}
        directory = self.directory / "Experiments" / "Data"
        prefix = directory / "record"
        command = [sys.executable, "-c", RECORDER_TRANSPORT_STUB + setup + RUNTIME_SCRIPT, str(root), str(prefix), json.dumps(topics),
                   "64", "1", "1", "none", "true", "1", "0", "1", json.dumps(manifest)]
        result = subprocess.run(command, text=True, capture_output=True, timeout=10,
                                env=dict(os.environ, FACT_TEST_FILE=str(source),
                                         ROS_MASTER_URI=master_uri or master_probe(self),
                                         XGC_USER_FILES_DIR=str(self.directory), XGC_RECORDER_RUN_ID="facts-test",
                                         RECORDER_READY_RESULT=str(self.directory / "ready.json"),
                                         XGC_RECORDER_SOCKET=str(self.directory / "rpc.sock")))
        if admission_rejected:
            self.assertEqual(result.returncode, 1, result.stderr)
            self.assertIn("ROS master admission failed before native recorder startup", result.stderr)
            self.assertFalse((directory / "session-manifest.json").exists())
            self.assertEqual(list(directory.glob("*.bag*")), [])
            return
        self.assertEqual(result.returncode, 0, result.stderr)
        document = json.loads((directory / "session-manifest.json").read_text())
        self.assertEqual(document["bagFiles"][0]["id"], "bag." + "a" * 32 + ".0")
        self.assertEqual(document["archiveFinalizationState"], "finalized")
        events = [event for event in document["recordFacts"]["events"] if event["kind"] == "calibration-file"]
        self.assertEqual(len(events), 2)
        self.assertEqual(self.body(events[0], directory), b"K: 1\n")
        self.assertEqual(self.body(events[1], directory), b"K: 2\n")
        self.assertEqual(document["recordingStartedAtEvidence"], "recorder-launch-request")
        self.assertEqual(document["firstBagObservedAtEvidence"], "file-presence-observed-not-first-sample")
        self.assertEqual(document["recordFacts"]["status"], "closed")
        return document

    def test_topic_coverage_tracks_startup_unpublished_and_finalized_first_sample_evidence(self):
        if "sys.argv[1:]" not in SCRIPT:
            self.skipTest("standalone fragment run; full recipe exercised in isolated checkout")
        topics = [
            "/clock",
            "/tf",
            "/uav1/mavros/state",
            "/uav1/mavros/vision_pose/pose",
            "/uav1/pose",
        ]
        published = ["/clock", "/tf", "/uav1/mavros/state", "/uav1/pose"]
        server = SimpleXMLRPCServer(("127.0.0.1", 0), logRequests=False)
        uri = "http://127.0.0.1:%s" % server.server_address[1]

        def child_identity():
            for recipe in self._descendants(os.getpid()):
                for pid in sorted(self._descendants(recipe)):
                    try:
                        argv = Path("/proc/%d/cmdline" % pid).read_bytes().split(b"\0")
                    except (FileNotFoundError, PermissionError):
                        continue
                    if any(arg.endswith(("/" + SIM_RECORDER).encode()) for arg in argv):
                        name = next((arg.split(b":=", 1)[1] for arg in argv if arg.startswith(b"__name:=")), b"")
                        return pid, "/" + name.decode() if name else "/record_%d" % pid
            return None, None

        server.register_function(lambda _c, _s: [1, "topics", [[t, "std_msgs/String"] for t in published]], "getPublishedTopics")
        server.register_function(lambda _c: (
            lambda pid, name: [1, "state", [
                [[t, ["/pub"]] for t in published],
                [[t, [name]] for t in topics] if pid else [],
                [],
            ]]
        )(*child_identity()), "getSystemState")
        server.register_function(lambda _c, name: (
            [1, "uri", uri] if child_identity()[1] == name else [-1, "unknown", ""]
        ), "lookupNode")
        server.register_function(lambda _c: (
            lambda pid, _n: [1, "pid", pid] if pid is not None else [-1, "no child", 0]
        )(*child_identity()), "getPid")
        server.register_function(lambda _c: [1, "bus", [
            [idx, "/pub", "i", "TCPROS", topic, True] for idx, topic in enumerate(published)
        ]], "getBusInfo")
        server.register_function(lambda _c: [1, "subscriptions", [[t, "*"] for t in topics]], "getSubscriptions")
        server.register_function(lambda _c, name: [1, "found", True] if name == "/use_sim_time" else [-1, "missing", 0], "getParam")
        master_uri = master_probe(self, server)

        setup = '''
import json, threading, types
from pathlib import Path
def readiness_host(_address, routes, **kwargs):
    host = types.SimpleNamespace(close=lambda: None)
    def probe():
        call = types.SimpleNamespace(query="wait_ready_ms=30000", remaining=lambda: 3.0,
                                     check_cancelled=lambda: None)
        reply = routes[("GET", "/v1/describe")](call, None)
        result = Path(os.environ["RECORDER_READY_RESULT"])
        staging = result.with_suffix(".tmp")
        staging.write_text(json.dumps(reply))
        staging.replace(result)
    def start():
        threading.Thread(target=probe, daemon=True).start()
        return host
    host.start = start
    return host
xrpc.Host = readiness_host
'''
        root = self.directory / "ros"
        native = root / SIM_RECORDER
        native.parent.mkdir(parents=True)
        # Child writes a genuine ROS1 Bag v2.0 file with chunk + Index Data (op=0x04) + Connection (0x07) + Chunk Info (0x06).
        native.write_text('''#!/usr/bin/env python3
import json, os, struct, sys, time
from pathlib import Path

def rec(fields, data):
    header = b"".join(struct.pack("<I", len(k) + 1 + len(v)) + k + b"=" + v for k, v in fields)
    return struct.pack("<I", len(header)) + header + struct.pack("<I", len(data)) + data

def tpack(ns):
    return struct.pack("<II", ns // 10**9, ns % 10**9)

deadline = time.monotonic() + 4
ready = Path(os.environ["RECORDER_READY_RESULT"])
while not ready.exists() and time.monotonic() < deadline:
    time.sleep(0.01)
if not ready.exists():
    raise SystemExit("describe did not release")

prefix = sys.argv[sys.argv.index("--output-name") + 1]
active = Path(prefix + "_0.bag.active")

conns = [
    (0, "/clock", "rosgraph_msgs/Clock", [1700000001000000000, 1700000001100000000]),
    (1, "/uav1/mavros/state", "mavros_msgs/State", [1700000001500000000, 1700000001250000000, 1700000001750000000]),
    (2, "/tf", "tf2_msgs/TFMessage", [1700000001300000000]),
]
conn_records = b""
chunk_payload = b""
index_records = b""
chunk_info_pairs = b""
all_stamps = []
for cid, topic, dtype, stamps in conns:
    cdata = b"".join(struct.pack("<I", len(k) + 1 + len(v)) + k + b"=" + v for k, v in (
        (b"topic", topic.encode()), (b"type", dtype.encode()), (b"md5sum", b"0"), (b"message_definition", b"")
    ))
    conn_records += rec([(b"op", b"\\x07"), (b"conn", struct.pack("<I", cid)), (b"topic", topic.encode())], cdata)
    idx_data = b"".join(tpack(ns) + struct.pack("<I", 0) for ns in stamps)
    index_records += rec([(b"op", b"\\x04"), (b"ver", struct.pack("<I", 1)),
                          (b"conn", struct.pack("<I", cid)), (b"count", struct.pack("<I", len(stamps)))], idx_data)
    chunk_info_pairs += struct.pack("<II", cid, len(stamps))
    all_stamps.extend(stamps)
chunk_payload += conn_records
chunk_rec = rec([(b"op", b"\\x05"), (b"compression", b"none"), (b"size", struct.pack("<I", len(chunk_payload)))], chunk_payload)

magic = b"#ROSBAG V2.0\\n"
placeholder_header = rec([
    (b"op", b"\\x03"),
    (b"index_pos", struct.pack("<Q", 0)),
    (b"conn_count", struct.pack("<I", len(conns))),
    (b"chunk_count", struct.pack("<I", 1)),
], b"")
chunk_pos = len(magic) + len(placeholder_header)
index_pos = chunk_pos + len(chunk_rec) + len(index_records)
bag_header = rec([
    (b"op", b"\\x03"),
    (b"index_pos", struct.pack("<Q", index_pos)),
    (b"conn_count", struct.pack("<I", len(conns))),
    (b"chunk_count", struct.pack("<I", 1)),
], b"")
chunk_info = rec([
    (b"op", b"\\x06"),
    (b"ver", struct.pack("<I", 1)),
    (b"chunk_pos", struct.pack("<Q", chunk_pos)),
    (b"start_time", tpack(min(all_stamps))),
    (b"end_time", tpack(max(all_stamps))),
    (b"count", struct.pack("<I", len(conns))),
], chunk_info_pairs)
active.write_bytes(magic + bag_header + chunk_rec + index_records + conn_records + chunk_info)
active.rename(str(active)[:-7])
''')
        native.chmod(0o700)
        manifest = {"schemaVersion": 1, "recordNamingVersion": 1, "recordingId": "f" * 32,
                    "recordingProfile": "general", "topics": topics, "estimatedBytes": 0,
                    "experimentName": "coverage-test", "runMode": "simulation", "targetId": "local",
                    "sessionId": "coverage-session", "runId": "coverage-run"}
        directory = self.directory / "Experiments" / "Coverage"
        prefix = directory / "record"
        command = [sys.executable, "-c", RECORDER_TRANSPORT_STUB + setup + RUNTIME_SCRIPT, str(root), str(prefix),
                   json.dumps(topics), "64", "1", "1", "none", "true", "1", "0", "1", json.dumps(manifest)]
        result = subprocess.run(command, text=True, capture_output=True, timeout=10,
                                env=dict(os.environ,
                                         ROS_MASTER_URI=master_uri,
                                         XGC_USER_FILES_DIR=str(self.directory),
                                         XGC_RECORDER_RUN_ID="coverage-run",
                                         RECORDER_READY_RESULT=str(self.directory / "ready.json"),
                                         XGC_RECORDER_SOCKET=str(self.directory / "rpc.sock")))
        self.assertEqual(result.returncode, 0, result.stderr)

        # 1. Verify live /v1/describe facts distinguish published vs unpublished safety topics without breaking ready.
        reply = json.loads((self.directory / "ready.json").read_text())
        self.assertTrue(reply["ready"])
        arm_cov = reply["facts"]["topicCoverage"]
        self.assertEqual(arm_cov["evidence"], "startup-graph-observed-not-samples")
        self.assertEqual(arm_cov["unpublishedAtArmTopics"], ["/uav1/mavros/vision_pose/pose"])
        self.assertEqual(arm_cov["missingSafetyCriticalAtArm"], ["/uav1/mavros/vision_pose/pose"])
        self.assertEqual(arm_cov["publishedAtArmTopics"], ["/clock", "/tf", "/uav1/mavros/state", "/uav1/pose"])
        self.assertEqual(arm_cov["topics"]["/uav1/mavros/vision_pose/pose"]["coverageStatus"], "unpublished_at_arm")
        self.assertEqual(arm_cov["topics"]["/uav1/mavros/state"]["coverageStatus"], "connected_samples_unverified")

        # 2. Verify finalized session-manifest.json distinguishes observed vs zero_samples vs selected_but_unpublished.
        final = json.loads((directory / "session-manifest.json").read_text())
        cov = final["topicCoverage"]
        self.assertEqual(cov, final["recordFacts"]["topicCoverage"])
        self.assertEqual(cov["evidence"], "finalized-bag-index")
        self.assertEqual(cov["observedSampleTopics"], ["/clock", "/tf", "/uav1/mavros/state"])
        self.assertEqual(cov["zeroSampleTopics"], ["/uav1/mavros/vision_pose/pose", "/uav1/pose"])
        self.assertEqual(cov["unpublishedSelectedTopics"], ["/uav1/mavros/vision_pose/pose"])
        self.assertEqual(cov["missingSafetyCriticalTopics"], ["/uav1/mavros/vision_pose/pose", "/uav1/pose"])
        self.assertEqual(cov["topics"]["/uav1/mavros/state"]["sampleCount"], 3)
        self.assertEqual(cov["topics"]["/uav1/mavros/state"]["firstSampleTimeNs"], "1700000001250000000")
        self.assertEqual(cov["topics"]["/uav1/mavros/state"]["coverageStatus"], "observed")
        self.assertEqual(cov["topics"]["/clock"]["sampleCount"], 2)
        self.assertEqual(cov["topics"]["/clock"]["firstSampleTimeNs"], "1700000001000000000")
        self.assertEqual(cov["topics"]["/uav1/mavros/vision_pose/pose"]["sampleCount"], 0)
        self.assertIsNone(cov["topics"]["/uav1/mavros/vision_pose/pose"]["firstSampleTimeNs"])
        self.assertEqual(cov["topics"]["/uav1/mavros/vision_pose/pose"]["coverageStatus"], "selected_but_unpublished")
        self.assertEqual(cov["topics"]["/uav1/pose"]["sampleCount"], 0)
        self.assertEqual(cov["topics"]["/uav1/pose"]["coverageStatus"], "zero_samples")
        self.assertIs(final["recordFacts"]["timebase"]["clockSampleObserved"], True)
        self.assertEqual(final["recordFacts"]["timebase"]["clockSampleEvidence"], "finalized-bag-index")


if __name__ == "__main__":
    unittest.main()
