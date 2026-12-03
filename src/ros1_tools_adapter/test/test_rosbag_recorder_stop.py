"""Real process/signal regressions for the native recorder's owned shutdown.

The recorder never preempts the process-tree owner's shutdown budget: it
forwards the signal to its rosbag child and waits for it. A requested stop is an
intent, so success requires a clean child exit and one verified issued bag.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

from test_rosbag_record_facts import RECORDER_TRANSPORT_STUB, RUNTIME_SCRIPT, SIM_RECORDER, master_probe

BAG_BYTES = b"owned-native-recording"


class NativeRecorderStopTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.process = None
        self.addCleanup(self.stop_group)

    def stop_group(self):
        if self.process is not None:
            # On a regression failure, let the recorder reap its child before
            # falling back to killing the isolated test process group.
            if self.process.poll() is None and hasattr(self, "child_pid"):
                try:
                    os.kill(self.child_pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    self.process.communicate(timeout=3)
                except subprocess.TimeoutExpired:
                    pass
            try:
                os.killpg(self.process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.process.communicate(timeout=3)

    def start_recorder(self, mode="cooperative", run_mode="simulation"):
        """Start the recorder against a real stub rosbag child.

        Modes: cooperative renames its closed volume and exits 0; empty-topic
        renames a data-free but issued volume; partial exits 0 leaving only
        ``.bag.active``; empty exits 0 with no bag at all; ignore never finishes
        finalizing, so only the owner can escalate.
        """
        root = self.directory / "ros"
        native = root / (SIM_RECORDER if run_mode == "simulation" else "lib/rosbag/record")
        native.parent.mkdir(parents=True)
        native.write_text('''#!/usr/bin/env python3
import os, signal, sys, time
from pathlib import Path
prefix = sys.argv[sys.argv.index('--output-name') + 1]
active = Path(prefix + '_0.bag.active')
mode = os.environ['STOP_MODE']
stopping = False
def stop(signum, frame):
    global stopping
    Path(os.environ['STOP_OBSERVED']).write_text(str(signum))
    if mode != 'ignore':
        stopping = True
signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
if mode in ('cooperative', 'partial', 'ignore'):
    active.write_bytes(b'owned-native-recording')
elif mode == 'empty-topic':
    active.write_bytes(b'#ROSBAG V2.0\\n')
Path(os.environ['CHILD_READY']).write_text(str(os.getpid()))
while not stopping:
    time.sleep(.01)
if mode in ('partial', 'empty'):
    sys.exit(0)
active.rename(str(active)[:-7])
''')
        native.chmod(0o700)
        topics = ["/tf"]
        manifest = {"schemaVersion": 1, "recordNamingVersion": 1, "recordingId": "c" * 32,
                    "recordingProfile": "general", "topics": topics, "estimatedBytes": 0,
                    "experimentName": "Stop regression", "runMode": run_mode, "targetId": "local"}
        self.archive = self.directory / "Experiments" / "Data"
        command = [sys.executable, "-c", RECORDER_TRANSPORT_STUB + RUNTIME_SCRIPT,
                   str(root), str(self.archive / "record"), json.dumps(topics),
                   "64", "1", "1", "none", "true", "1", "0", "1", json.dumps(manifest)]
        self.process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        text=True, start_new_session=True, env=dict(os.environ,
                                        ROS_MASTER_URI=master_probe(self),
                                        XGC_USER_FILES_DIR=str(self.directory), XGC_RECORDER_RUN_ID="stop-test",
                                        XGC_RECORDER_SOCKET=str(self.directory / "rpc.sock"),
                                        STOP_MODE=mode,
                                        STOP_OBSERVED=str(self.directory / "signal-observed"),
                                        CHILD_READY=str(self.directory / "child-ready")))
        deadline = time.monotonic() + 5
        while not (self.directory / "child-ready").exists() and self.process.poll() is None and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertTrue((self.directory / "child-ready").exists(), "native recorder child did not start")
        self.child_pid = int((self.directory / "child-ready").read_text())

    def manifest(self):
        return json.loads((self.archive / "session-manifest.json").read_text())

    def cancel_and_read(self, signum, returncode=0):
        started = time.monotonic()
        self.process.send_signal(signum)
        try:
            stdout, stderr = self.process.communicate(timeout=8)
        except subprocess.TimeoutExpired:
            raise AssertionError("native recorder did not bound cancellation of its real child within 8s") from None
        self.assertLess(time.monotonic() - started, 8)
        self.assertEqual(self.process.returncode, returncode, stdout + stderr)
        self.assertEqual(int((self.directory / "signal-observed").read_text()), signum)
        with self.assertRaises(ProcessLookupError):
            os.kill(self.child_pid, 0)
        manifest = self.manifest()
        self.assertEqual(manifest["terminationSignal"], signum)
        self.assertEqual(manifest["recordFacts"]["status"], "closed")
        return manifest

    def test_sigterm_publishes_the_issued_bag(self):
        self.start_recorder("cooperative", run_mode="hybrid")
        manifest = self.cancel_and_read(signal.SIGTERM)
        self.assertEqual(manifest["recorderExitCode"], 0)
        self.assertEqual(manifest["status"], "stopped")
        self.assertEqual(manifest["archiveFinalizationState"], "finalized")
        self.assertEqual(manifest["bagFiles"], [{"id": "bag." + "c" * 32 + ".0", "name": "record.bag",
                                               "state": "finalized", "sizeBytes": len(BAG_BYTES)}])
        self.assertEqual((self.archive / "record.bag").read_bytes(), BAG_BYTES)

    def test_sigint_publishes_the_issued_bag(self):
        self.start_recorder("cooperative")
        manifest = self.cancel_and_read(signal.SIGINT)
        self.assertEqual(manifest["recorderExitCode"], 0)
        self.assertEqual(manifest["status"], "stopped")
        self.assertEqual(manifest["archiveFinalizationState"], "finalized")
        self.assertEqual(manifest["bagFiles"][0]["name"], "record.bag")

    def test_data_free_issued_bag_is_a_successful_capture(self):
        # An authored physical Scene may supply no data; the issued volume is
        # still the artifact. Emptiness is not failure, absence is.
        self.start_recorder("empty-topic")
        manifest = self.cancel_and_read(signal.SIGTERM)
        self.assertEqual(manifest["status"], "stopped")
        self.assertEqual(manifest["archiveFinalizationState"], "finalized")
        self.assertEqual(manifest["bagFiles"], [{"id": "bag." + "c" * 32 + ".0", "name": "record.bag",
                                               "state": "finalized", "sizeBytes": len(b"#ROSBAG V2.0\n")}])
        self.assertEqual((self.archive / "record.bag").read_bytes(), b"#ROSBAG V2.0\n")

    def test_clean_child_without_an_issued_bag_fails(self):
        # The child exits 0 on the forwarded signal but never finalizes its
        # volume, so only a partial `.bag.active` exists. A requested stop is
        # not evidence of a capture.
        self.start_recorder("partial")
        manifest = self.cancel_and_read(signal.SIGTERM, returncode=1)
        self.assertEqual(manifest["recorderExitCode"], 0)
        self.assertEqual(manifest["status"], "failed")
        self.assertEqual(manifest["archiveFinalizationState"], "failed")
        self.assertIn("no closed bag volume was issued", manifest["archiveFinalizationError"])
        self.assertEqual(manifest["bagFiles"], [{"name": "record_0.bag.active", "state": "partial",
                                               "sizeBytes": len(BAG_BYTES)}])
        self.assertTrue((self.archive / "record_0.bag.active").exists())
        self.assertFalse((self.archive / "record.bag").exists())

    def test_clean_child_with_no_bag_fails(self):
        self.start_recorder("empty")
        manifest = self.cancel_and_read(signal.SIGTERM, returncode=1)
        self.assertEqual(manifest["status"], "failed")
        self.assertEqual(manifest["archiveFinalizationState"], "failed")
        self.assertEqual(manifest["bagFiles"], [])
        self.assertFalse((self.archive / "record.bag").exists())

    def test_archive_rename_failure_fails(self):
        self.start_recorder("cooperative")
        foreign = self.archive / "record.bag"
        foreign.write_bytes(b"foreign-bytes")
        manifest = self.cancel_and_read(signal.SIGTERM, returncode=1)
        self.assertEqual(manifest["status"], "failed")
        self.assertEqual(manifest["archiveFinalizationState"], "failed")
        self.assertIn("already exists", manifest["archiveFinalizationError"])
        self.assertEqual(foreign.read_bytes(), b"foreign-bytes")
        self.assertTrue((self.archive / "record_0.bag").exists())

    def test_owner_escalation_reaps_an_ignoring_child_without_success(self):
        # The adapter must not preempt the owner's shutdown budget: a child that
        # ignores the forwarded signal keeps the adapter waiting past the old
        # hidden 5 s deadline. Only the owner's SIGKILL ends the group.
        self.start_recorder("ignore")
        self.process.send_signal(signal.SIGTERM)
        observed = self.directory / "signal-observed"
        deadline = time.monotonic() + 5
        while not observed.exists() and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(int(observed.read_text()), signal.SIGTERM)
        time.sleep(6.0)
        self.assertIsNone(self.process.poll(), "the adapter preempted the owner's shutdown budget")
        os.kill(self.child_pid, 0)  # the ignoring child is still physically alive
        manifest = self.manifest()
        self.assertEqual(manifest["stopRequestSignal"], signal.SIGTERM)
        self.assertIn("stopRequestedAt", manifest)
        self.assertNotIn(manifest["status"], ("stopped", "completed"))
        self.assertNotEqual(manifest.get("archiveFinalizationState"), "finalized")

        os.killpg(self.process.pid, signal.SIGKILL)
        self.process.communicate(timeout=5)
        self.assertEqual(self.process.returncode, -signal.SIGKILL)

        def stopped(pid):
            try:
                state = Path("/proc/{}/stat".format(pid)).read_text().split(") ", 1)[1][0]
            except (FileNotFoundError, IndexError):
                return True
            return state == "Z"  # dead, awaiting the init reaper

        deadline = time.monotonic() + 5
        while not stopped(self.child_pid) and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertTrue(stopped(self.child_pid), "the escalated child is still running")
        self.assertTrue((self.archive / "record_0.bag.active").exists())
        self.assertFalse((self.archive / "record.bag").exists())
        self.assertNotEqual(self.manifest()["status"], "stopped")

    def test_preflight_enforces_non_zero_default_budget_and_soft_reserve_margin(self):
        root = self.directory / "ros"
        native = root / SIM_RECORDER
        native.parent.mkdir(parents=True)
        native.write_text("#!/usr/bin/env python3\nimport sys\nsys.exit(0)\n")
        native.chmod(0o700)
        topics = ["/tf"]
        manifest = {"schemaVersion": 1, "recordNamingVersion": 1, "recordingId": "d" * 32,
                    "recordingProfile": "general", "topics": topics, "estimatedBytes": 0,
                    "experimentName": "Preflight margin", "runMode": "simulation", "targetId": "local"}
        archive = self.directory / "Experiments" / "Preflight"
        # minFreeSpaceGiB=1 -> reserve=1 GiB, soft_reserve=1.5 GiB; split=64 MiB * 1 -> default non-video budget=64 MiB.
        for label, free_bytes in (
            ("below-soft-reserve", 1024 ** 3 + 256 * 1024 * 1024),
            ("below-non-video-budget", 1024 ** 3 + 512 * 1024 * 1024 + 32 * 1024 * 1024),
        ):
            with self.subTest(case=label):
                patch_disk = f'''
import collections, os, shutil
_Usage = collections.namedtuple("_Usage", ["total", "used", "free"])
os.statvfs = lambda _path: type("Capacity", (), {{"f_bavail": {free_bytes}, "f_frsize": 1}})()
'''
                command = [sys.executable, "-c", RECORDER_TRANSPORT_STUB + patch_disk + RUNTIME_SCRIPT,
                           str(root), str(archive / "record"), json.dumps(topics),
                           "64", "1", "1", "none", "true", "1", "0", "1", json.dumps(manifest)]
                result = subprocess.run(command, text=True, capture_output=True, timeout=8,
                                        env=dict(os.environ,
                                                 ROS_MASTER_URI=master_probe(self),
                                                 XGC_USER_FILES_DIR=str(self.directory),
                                                 XGC_RECORDER_RUN_ID="preflight-test",
                                                 XGC_RECORDER_SOCKET=str(self.directory / "rpc.sock")))
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("ROS bag capacity preflight failed", result.stderr)
                self.assertFalse((archive / "session-manifest.json").exists())

    def test_live_low_free_space_guard_stops_only_recorder_and_finalizes_cleanly(self):
        root = self.directory / "ros"
        native = root / "lib/rosbag/record"
        native.parent.mkdir(parents=True)
        native.write_text('''#!/usr/bin/env python3
import os, signal, sys, time
from pathlib import Path
prefix = sys.argv[sys.argv.index('--output-name') + 1]
active = Path(prefix + '_0.bag.active')
stopping = False
def stop(signum, frame):
    global stopping
    Path(os.environ['STOP_OBSERVED']).write_text(str(signum))
    stopping = True
signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
active.write_bytes(b'owned-native-recording')
Path(os.environ['CHILD_READY']).write_text(str(os.getpid()))
while not stopping:
    time.sleep(.01)
active.rename(str(active)[:-7])
''')
        native.chmod(0o700)
        topics = ["/tf"]
        manifest = {"schemaVersion": 1, "recordNamingVersion": 1, "recordingId": "e" * 32,
                    "recordingProfile": "general", "topics": topics, "estimatedBytes": 0,
                    "experimentName": "Live disk guard", "runMode": "physical", "targetId": "edge-01",
                    "sessionId": "s", "runId": "e" * 32, "slotIds": ["one"]}
        self.archive = self.directory / "Experiments" / "LowDisk"
        low_free = 1024 ** 3 + 256 * 1024 * 1024  # 1.25 GiB: above --min-space=1G, below soft_reserve=1.5 GiB
        soft_reserve = 1024 ** 3 + 512 * 1024 * 1024
        ready_marker = str(self.directory / "child-ready")
        patch_disk = f'''
import collections, os, shutil
_Usage = collections.namedtuple("_Usage", ["total", "used", "free"])
def _dynamic_disk_usage(_path):
    free = {low_free} if os.path.exists({ready_marker!r}) else (10 << 30)
    return _Usage(10 << 30, (10 << 30) - free, free)
os.statvfs = lambda path: type("Capacity", (), {{"f_bavail": _dynamic_disk_usage(path).free, "f_frsize": 1}})()
'''
        command = [sys.executable, "-c", RECORDER_TRANSPORT_STUB + patch_disk + RUNTIME_SCRIPT,
                   str(root), str(self.archive / "record"), json.dumps(topics),
                   "64", "1", "1", "none", "true", "1", "0", "1", json.dumps(manifest)]
        started = time.monotonic()
        self.process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        text=True, start_new_session=True, env=dict(os.environ,
                                        ROS_MASTER_URI=master_probe(self),
                                        XGC_USER_FILES_DIR=str(self.directory), XGC_RECORDER_RUN_ID="disk-guard-test",
                                        XGC_RECORDER_SOCKET=str(self.directory / "rpc.sock"),
                                        STOP_OBSERVED=str(self.directory / "signal-observed"),
                                        CHILD_READY=ready_marker))
        stdout, stderr = self.process.communicate(timeout=8)
        elapsed = time.monotonic() - started
        self.assertEqual(self.process.returncode, 0, stdout + stderr)
        self.assertIn("XGC_RECORDING_LOW_SPACE_STOPPED", stdout)
        self.assertGreaterEqual(elapsed, 4.5, "live guard should fire on the periodic 5 s check")
        self.assertEqual(int((self.directory / "signal-observed").read_text()), signal.SIGINT)
        self.assertEqual((self.archive / "record.bag").read_bytes(), BAG_BYTES)
        self.assertFalse((self.archive / "record_0.bag.active").exists())
        final = self.manifest()
        self.assertEqual(final["status"], "stopped")
        self.assertEqual(final["archiveFinalizationState"], "finalized")
        self.assertTrue(final["capacityLimitReached"])
        # This master supplies no recorder registration, so the guard has to
        # publish its receipt even though no ready fact can have been issued.
        self.assertFalse((final.get("recordFacts") or {}).get("timebase"))
        notice = json.loads((self.archive / "recording-capacity.json").read_text())
        self.assertEqual([notice["sessionId"], notice["runId"], notice["slotIds"]], ["s", "e" * 32, ["one"]])
        self.assertEqual(notice["capacityAlert"]["observedAt"], final["capacityAlert"]["observedAt"])
        self.assertEqual(notice["capacityStopReason"], "low_free_space")
        self.assertEqual(final["capacityStopReason"], "low_free_space")
        self.assertEqual(final["capacityAlertKind"], "low_space")
        self.assertEqual(final["capacityProbeStatus"], "low_space")
        self.assertEqual(final["capacityProbeConsecutiveFailures"], 0)
        self.assertNotIn("capacityProbeError", final)
        self.assertEqual(final["capacityAlert"]["kind"], "recording.capacity_alert")
        self.assertEqual(final["capacityAlert"]["capacityAlertKind"], "low_space")
        self.assertEqual(final["capacityAlert"]["reason"], "low_free_space")
        self.assertEqual(final["capacityAlert"]["event"], "low_space_stopped")
        self.assertIs(final["capacityAlert"]["recordingStopped"], True)
        self.assertIs(final["capacityAlert"]["flightControlAffected"], False)
        self.assertEqual(final["capacityAlert"]["freeBytes"], low_free)
        self.assertEqual(final["capacityAlert"]["thresholdBytes"], soft_reserve)
        self.assertTrue(any(ev["capacityAlertKind"] == "low_space" for ev in final["capacityEvents"]))
        self.assertEqual(final["capacityFreeBytes"], low_free)
        self.assertEqual(final["capacityThresholdBytes"], soft_reserve)
        self.assertEqual(final["capacityObservedFreeBytes"], low_free)
        self.assertEqual(final["capacitySoftReserveBytes"], soft_reserve)
        self.assertIn("capacityGuardTriggeredAt", final)
        self.assertEqual(final["capacityPreflight"]["softReserveBytes"], soft_reserve)
        self.assertEqual(final["capacityPreflight"]["defaultNonVideoBudgetBytes"], 64 * 1024 * 1024)
        self.assertEqual(len(final["parts"]), 1)
        self.assertEqual(final["parts"][0]["size"], len(BAG_BYTES))

    def test_live_disk_probe_oserror_is_surfaced_as_probe_error_never_low_space(self):
        root = self.directory / "ros"
        native = root / "lib/rosbag/record"
        native.parent.mkdir(parents=True)
        native.write_text('''#!/usr/bin/env python3
import os, signal, sys, time
from pathlib import Path
prefix = sys.argv[sys.argv.index('--output-name') + 1]
active = Path(prefix + '_0.bag.active')
stopping = False
def stop(signum, frame):
    global stopping
    Path(os.environ['STOP_OBSERVED']).write_text(str(signum))
    stopping = True
signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
active.write_bytes(b'owned-native-recording')
Path(os.environ['CHILD_READY']).write_text(str(os.getpid()))
while not stopping:
    time.sleep(.01)
active.rename(str(active)[:-7])
''')
        native.chmod(0o700)
        topics = ["/tf"]
        manifest = {"schemaVersion": 1, "recordNamingVersion": 1, "recordingId": "a" * 32,
                    "recordingProfile": "general", "topics": topics, "estimatedBytes": 0,
                    "experimentName": "Live disk probe error", "runMode": "physical", "targetId": "edge-02"}
        self.archive = self.directory / "Experiments" / "ProbeError"
        ready_marker = str(self.directory / "child-ready")
        patch_disk = f'''
import collections, errno, os, shutil
_Usage = collections.namedtuple("_Usage", ["total", "used", "free"])
def _failing_disk_usage(_path):
    if os.path.exists({ready_marker!r}):
        raise OSError(errno.EIO, "statvfs I/O error")
    return _Usage(10 << 30, 1 << 30, 9 << 30)
os.statvfs = lambda path: type("Capacity", (), {{"f_bavail": _failing_disk_usage(path).free, "f_frsize": 1}})()
'''
        command = [sys.executable, "-c", RECORDER_TRANSPORT_STUB + patch_disk + RUNTIME_SCRIPT,
                   str(root), str(self.archive / "record"), json.dumps(topics),
                   "64", "1", "1", "none", "true", "1", "0", "1", json.dumps(manifest)]
        self.process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        text=True, start_new_session=True, env=dict(os.environ,
                                        ROS_MASTER_URI=master_probe(self),
                                        XGC_USER_FILES_DIR=str(self.directory), XGC_RECORDER_RUN_ID="probe-error-test",
                                        XGC_RECORDER_SOCKET=str(self.directory / "rpc.sock"),
                                        STOP_OBSERVED=str(self.directory / "signal-observed"),
                                        CHILD_READY=ready_marker))
        deadline = time.monotonic() + 5
        while not Path(ready_marker).exists() and self.process.poll() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(Path(ready_marker).exists(), "native recorder child did not start")
        self.child_pid = int(Path(ready_marker).read_text())

        # Wait past one periodic 5 s live probe interval and assert manifest surfaced probe_error
        # without falsely stopping the recorder child as low_free_space.
        probe_deadline = time.monotonic() + 9.0
        observed_live = None
        while time.monotonic() < probe_deadline:
            manifest_file = self.archive / "session-manifest.json"
            if manifest_file.exists():
                doc = json.loads(manifest_file.read_text())
                if doc.get("capacityAlertKind") == "probe_error":
                    observed_live = doc
                    break
            time.sleep(0.05)
        self.assertIsNotNone(observed_live, "live OSError probe failure was swallowed instead of surfaced")
        self.assertIsNone(self.process.poll(), "probe_error must not falsely terminate recording as low_space")
        self.assertFalse(observed_live.get("capacityLimitReached", False))
        self.assertNotIn("capacityStopReason", observed_live)
        self.assertEqual(observed_live["capacityAlertKind"], "probe_error")
        self.assertEqual(observed_live["capacityProbeStatus"], "probe_error")
        self.assertIn("statvfs I/O error", observed_live["capacityProbeError"])
        self.assertGreaterEqual(observed_live["capacityProbeConsecutiveFailures"], 1)
        self.assertEqual(observed_live["capacityAlert"]["capacityAlertKind"], "probe_error")
        self.assertEqual(observed_live["capacityAlert"]["reason"], "disk_probe_error")
        self.assertIsNone(observed_live["capacityAlert"]["freeBytes"])
        self.assertIs(observed_live["capacityAlert"]["recordingStopped"], False)

        # Normal operator stop still finalizes cleanly and retains the probe_error record.
        final = self.cancel_and_read(signal.SIGTERM, returncode=0)
        self.assertEqual(final["status"], "stopped")
        self.assertEqual(final["archiveFinalizationState"], "finalized")
        self.assertFalse(final["capacityLimitReached"])
        self.assertNotIn("capacityStopReason", final)
        self.assertEqual(final["capacityAlertKind"], "probe_error")
        self.assertEqual(final["capacityProbeStatus"], "probe_error")
        self.assertIn("statvfs I/O error", final["capacityProbeError"])
        self.assertGreaterEqual(final["capacityProbeConsecutiveFailures"], 2)
        self.assertTrue(any(ev["capacityAlertKind"] == "probe_error" for ev in final["capacityEvents"]))

    def test_monitor_disk_space_unit_distinguishes_probe_error_recovery_and_low_space(self):
        import ast
        import collections
        import errno

        script_path = Path(__file__).resolve().parents[1] / "scripts/rosbag_recorder.py"
        tree = ast.parse(script_path.read_text())
        fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "_monitor_disk_space")
        ns = {"MAX_CAPACITY_EVENTS": 64}
        exec(compile(ast.Module(body=[fn], type_ignores=[]), str(script_path), "exec"), ns)
        monitor = ns["_monitor_disk_space"]

        Usage = collections.namedtuple("Usage", ["total", "used", "free"])
        state = {
            "limitReached": False,
            "stopReason": None,
            "alertKind": None,
            "probeStatus": "ok",
            "probeError": None,
            "consecutiveProbeFailures": 0,
            "totalProbeFailures": 0,
            "observedFreeBytes": 5 << 30,
            "lastCheckedAt": None,
            "latestAlert": None,
        }
        doc = {}
        stops = []

        # 1. Two consecutive OSError probes increment consecutive failure count without triggering low_space.
        def fail_probe(_path):
            raise OSError(errno.ESTALE, "stale mount")

        changed1, ev1 = monitor(
            "/tmp/out", 1024, state, doc,
            host="edge-01", rec_id="rec-1",
            disk_usage_fn=fail_probe, now_fn=lambda: "2026-12-02T11:00:01Z",
            on_low_space=stops.append,
        )
        changed2, ev2 = monitor(
            "/tmp/out", 1024, state, doc,
            host="edge-01", rec_id="rec-1",
            disk_usage_fn=fail_probe, now_fn=lambda: "2026-12-02T11:00:03Z",
            on_low_space=stops.append,
        )
        self.assertTrue(changed1 and changed2)
        self.assertEqual(stops, [])
        self.assertFalse(state["limitReached"])
        self.assertEqual(ev1["capacityAlertKind"], "probe_error")
        self.assertEqual(ev2["consecutiveProbeFailures"], 2)
        self.assertEqual(doc["capacityAlertKind"], "probe_error")
        self.assertEqual(doc["capacityProbeStatus"], "probe_error")
        self.assertIn("stale mount", doc["capacityProbeError"])
        self.assertEqual(doc["capacityProbeConsecutiveFailures"], 2)

        # 2. Healthy probe clears consecutive failures and resets probeStatus to ok while retaining event history.
        changed3, ev3 = monitor(
            "/tmp/out", 1024, state, doc,
            host="edge-01", rec_id="rec-1",
            disk_usage_fn=lambda _p: Usage(10000, 5000, 5000),
            now_fn=lambda: "2026-12-02T11:00:05Z",
            on_low_space=stops.append,
        )
        self.assertTrue(changed3)
        self.assertIsNone(ev3)
        self.assertEqual(doc["capacityProbeStatus"], "ok")
        self.assertEqual(doc["capacityProbeConsecutiveFailures"], 0)
        self.assertNotIn("capacityProbeError", doc)
        self.assertEqual(len(doc["capacityEvents"]), 2)

        # 3. Confirmed low free space emits low_space alert and invokes on_low_space callback.
        changed4, ev4 = monitor(
            "/tmp/out", 1024, state, doc,
            host="edge-01", rec_id="rec-1",
            disk_usage_fn=lambda _p: Usage(10000, 9500, 500),
            now_fn=lambda: "2026-12-02T11:00:07Z",
            on_low_space=stops.append,
        )
        self.assertTrue(changed4)
        self.assertEqual(len(stops), 1)
        self.assertEqual(ev4["capacityAlertKind"], "low_space")
        self.assertEqual(ev4["freeBytes"], 500)
        self.assertEqual(doc["capacityAlertKind"], "low_space")
        self.assertEqual(doc["capacityStopReason"], "low_free_space")
        self.assertTrue(doc["capacityLimitReached"])
        self.assertEqual(len(doc["capacityEvents"]), 3)


if __name__ == "__main__":
    unittest.main()
