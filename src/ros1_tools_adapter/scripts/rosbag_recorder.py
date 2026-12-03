#!/usr/lib/xgc2/xrpc/python/bin/python3
import os, stat, sys

# Planning and API previews execute this same recorder entry before any ROS
# import, archive access, or recorder process is created.
import json
import re


def resolve_recording_topics(document):
    parameters = document["parameters"]
    robots = document["robots"]["robots"] or []
    requested = set(parameters.get("slotIds") or [])
    all_slots = not requested
    selected = []
    for robot in robots:
        if all_slots or robot["id"] in requested:
            selected.append(robot)
            requested.discard(robot["id"])
    if requested:
        raise ValueError("ROS bag Experiment slots are outside the frozen Robot selection: " + ", ".join(sorted(requested)))
    if parameters.get("robotTopics") and not selected:
        raise ValueError("ROS bag robot topics require at least one robot in the frozen asset component")
    absolute = re.compile(r"/[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*")
    measurement_topic = re.compile(r"/[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z][A-Za-z0-9_]*)*")
    declared = parameters.get("topicsBySlot")
    if declared is not None:
        known = {robot["id"] for robot in robots}
        if set(declared) - known:
            raise ValueError("recording topic policies contain slots outside the frozen Robot roster")
        missing = [robot["id"] for robot in selected if robot["id"] not in declared]
        if missing:
            raise ValueError("selected slots lack explicit recording topics: " + ", ".join(missing))
    topics = set(parameters.get("globalTopics") or [])
    for camera in parameters.get("cameras") or []:
        topics.update(camera["root"] + "/" + topic for topic in camera["topics"])
    for robot in selected:
        namespace = robot["namespace"].rstrip("/")
        if not absolute.fullmatch(namespace):
            raise ValueError("frozen robot %r has invalid ROS namespace" % robot["id"])
        topics.update(namespace + "/" + topic for topic in parameters.get("robotTopics") or [])
        if declared is not None:
            topics.update(declared[robot["id"]])
    if parameters.get("includeMotionCapture"):
        added = False
        for robot in selected:
            if robot.get("extension") is not None and not any(robot.get(kind) for kind in ("px4", "scout", "mecanum")):
                continue
            runtime = robot.get("runtimeParameters") or {}
            pose, twist = runtime.get("localization_pose_topic"), runtime.get("localization_twist_topic")
            if not isinstance(pose, str) or not measurement_topic.fullmatch(pose):
                raise ValueError("robot %s requires an explicit frozen localization pose topic" % robot["id"])
            topics.add(pose)
            if twist is not None:
                if not isinstance(twist, str) or not measurement_topic.fullmatch(twist):
                    raise ValueError("robot %s has an invalid frozen localization twist topic" % robot["id"])
                topics.add(twist)
            added = True
        if not added:
            raise ValueError("robot measurement was requested but the selected asset scope declares no rigid bodies")
    for excluded in parameters.get("excludedTopics") or []:
        if excluded["topic"] in topics:
            raise ValueError("ROS bag topic %r is both recorded and excluded" % excluded["topic"])
    if not 1 <= len(topics) <= 2048:
        raise ValueError("ROS bag resolved topic count must be between 1 and 2048")
    for topic in topics:
        if len(topic.encode("utf-8")) > 1024 or not absolute.fullmatch(topic):
            raise ValueError("resolved ROS bag topic %r is invalid" % topic)
    if sum(len(topic.encode("utf-8")) for topic in topics) > 131072:
        raise ValueError("ROS bag resolved topics exceed 131072 bytes")
    return {"slotIds": [robot["id"] for robot in selected], "topics": sorted(topics)}


# Preparation belongs to this recorder, shared by preview and recording.
import copy
import hashlib
import math


def json_bytes(value):
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode("utf-8")


def read_document():
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError("duplicate field " + key)
            result[key] = value
        return result
    data = sys.stdin.buffer.read((16 << 20) + 1)
    if len(data) > 16 << 20:
        raise ValueError("frozen recorder request exceeds 16 MiB")
    return json.loads(data, object_pairs_hook=unique)


def read_preview_request():
    document = read_document()
    if not isinstance(document, dict) or set(document) != {"parameters", "robots", "context"}:
        raise ValueError("recorder preview requires parameters, frozen Robot selection and context")
    if not all(isinstance(document[key], dict) for key in document):
        raise ValueError("recorder preview fields must be objects")
    if not isinstance(document["robots"].get("robots"), list):
        raise ValueError("recorder preview requires a frozen Robot selection")
    return document


def read_record_request():
    document = read_document()
    if not isinstance(document, dict) or set(document) != {"parameters", "context"}:
        raise ValueError("recorder request requires parameters and frozen Session context")
    if not all(isinstance(document[key], dict) for key in document):
        raise ValueError("recorder request fields must be objects")
    session = document["context"]
    robots = []
    for robot in session["robots"]:
        # Model-backed simulation slots have no physicalBinding; the Core freeze
        # emits one only for a real device attachment.
        derived, physical = robot.get("derived") or {}, robot.get("physicalBinding") or {}
        asset = physical.get("asset") or {}
        robots.append({"id": robot["slotId"], "namespace": robot["namespace"], "kind": robot["kind"],
                       "profileId": robot["profile"]["id"], "runtimeParameters": robot["profile"]["parameters"],
                       "hybridSource": robot["source"], "initialPose": robot["binding"]["initialPose"],
                       "modelId": derived.get("modelId"),
                       "robotAssetId": physical.get("assetId"), "robotAssetCommitId": physical.get("assetCommitId"),
                       "visualization": derived.get("visualization", {}),
                       **{key: asset[key] for key in ("px4", "scout", "mecanum", "extension") if key in asset}})
    document["robots"] = {"robots": robots, "experimentResourceId": session["experimentResourceId"],
                          "experimentCommitId": session["experimentCommitId"]}
    # A member recorder consumes the accepted robot-ros service on its actual
    # execution target. The central Session simulation endpoint is not that
    # service, and must remain unchanged in the frozen Session.
    endpoint = session.get("recordingEndpoint")
    if endpoint is not None:
        if (not isinstance(endpoint, dict)
                or set(endpoint) != {"targetId", "rosMasterUri", "rosIp"}
                or not endpoint["targetId"] or endpoint["targetId"] != session.get("targetId")):
            raise ValueError("recording endpoint does not belong to the actual target")
        selected = document["parameters"].get("slotIds")
        if not isinstance(selected, list) or not selected:
            raise ValueError("member recording endpoint requires explicit frozen slots")
        by_slot = {robot["slotId"]: robot for robot in session["robots"]}
        for slot in selected:
            member = by_slot.get(slot)
            if member is None or (member.get("adapter") or {}).get("targetId") != endpoint["targetId"]:
                raise ValueError("recording endpoint differs from the frozen slot adapter target")
        # A one-slot member capture has an exact explicit slot scope. Central
        # and multi-slot captures retain shared scope instead of choosing a
        # roster position as their identity.
        exact_slot = selected[0] if len(selected) == 1 else ""
        if session.get("slotId", exact_slot) != exact_slot:
            raise ValueError("recording slot scope differs from the selected member group")
        session = dict(session, slotId=exact_slot)
    else:
        endpoint = session["simulation"]
    document["context"] = dict(session, rosMasterUri=endpoint["rosMasterUri"],
                               rosIp=endpoint["rosIp"])
    return document


def normalize_parameters(value, context, preview):
    p = copy.deepcopy(value)
    fields = {"worldBoundary", "recordAllTopics", "slotIds", "robotTopics", "topicsBySlot", "globalTopics", "recordingProfile", "cameras", "expectedDurationMinutes", "estimatedVideoBitrateMbps", "capacitySafetyFactor", "includeMotionCapture", "excludedTopics", "sessionId", "experimentResourceId", "experimentCommitId", "localizationOffset", "calibrationFiles", "factParameters", "algorithmSidecarFiles", "splitSizeMiB", "maxSplits", "minFreeSpaceGiB", "compression", "repeatLatched", "rosInstallPath", "rosMasterUri", "rosIp", "rosHostname"}
    if set(p) - fields:
        raise ValueError("unknown recorder parameters: " + ", ".join(sorted(set(p) - fields)))
    for name in ("sessionId", "experimentResourceId", "experimentCommitId", "localizationOffset", "worldBoundary", "rosMasterUri", "rosIp"):
        if name in context:
            if name in p and p[name] != context[name]:
                raise ValueError(name + " disagrees with the frozen Session context")
            p[name] = copy.deepcopy(context[name])
    if not preview and not context.get("rosMasterUri"):
        raise ValueError("recording requires an explicit frozen Session rosMasterUri")
    for name in ("rosInstallPath", "rosMasterUri", "rosIp", "rosHostname", "compression", "recordingProfile", "sessionId", "experimentResourceId", "experimentCommitId"):
        if name in p:
            if not isinstance(p[name], str):
                raise ValueError(name + " must be a string")
            p[name] = p[name].strip()
    profile = (p.get("recordingProfile") or "general").lower()
    if profile not in ("general", "camera_scientific"):
        raise ValueError("recordingProfile must be general or camera_scientific")
    p["recordingProfile"] = profile
    scientific = profile == "camera_scientific"
    for name, default in (("splitSizeMiB", 5120 if scientific else 1024), ("maxSplits", 2 if scientific else 10), ("minFreeSpaceGiB", 2), ("expectedDurationMinutes", 60), ("estimatedVideoBitrateMbps", 24 if scientific else 0), ("capacitySafetyFactor", 1.25), ("compression", "none" if scientific else "lz4"), ("repeatLatched", True), ("recordAllTopics", False), ("includeMotionCapture", False), ("rosInstallPath", "/opt/ros/noetic"), ("rosIp", ""), ("rosHostname", "")):
        if name not in p or name in ("splitSizeMiB", "maxSplits", "minFreeSpaceGiB", "expectedDurationMinutes", "estimatedVideoBitrateMbps", "capacitySafetyFactor", "compression", "rosInstallPath") and p[name] in (0, ""):
            p[name] = default
    for name in ("recordAllTopics", "includeMotionCapture", "repeatLatched"):
        if not isinstance(p[name], bool):
            raise ValueError(name + " must be boolean")
    for name, low, high in (("splitSizeMiB", 64, 102400), ("maxSplits", 1, 1000), ("minFreeSpaceGiB", 1, 1024), ("expectedDurationMinutes", 1, 10080)):
        if type(p[name]) is not int or not low <= p[name] <= high:
            raise ValueError(name + " is outside its storage bound")
    for name, low, high in (("estimatedVideoBitrateMbps", 0, 10000), ("capacitySafetyFactor", 1, 4)):
        if type(p[name]) not in (int, float) or not math.isfinite(p[name]) or not low <= p[name] <= high:
            raise ValueError(name + " is outside its finite bound")
    p["compression"] = p["compression"].lower()
    if p["compression"] not in ("none", "lz4", "bz2") or scientific and p["compression"] != "none":
        raise ValueError("invalid compression for the recording profile")
    if not os.path.isabs(p["rosInstallPath"]) or os.path.normpath(p["rosInstallPath"]) != p["rosInstallPath"] or "\x00" in p["rosInstallPath"]:
        raise ValueError("rosInstallPath must be a clean absolute path")
    import urllib.parse
    if not preview or "rosMasterUri" in p:
        uri = urllib.parse.urlsplit(p.get("rosMasterUri", ""))
        if uri.scheme not in ("http", "https") or not uri.hostname or uri.username or uri.password or uri.query or uri.fragment:
            raise ValueError("rosMasterUri must be an explicit ROS master URL")
    if p["rosIp"] and p["rosHostname"]:
        raise ValueError("ROS_IP and ROS_HOSTNAME are mutually exclusive")
    absolute = re.compile(r"/[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*")
    relative = re.compile(r"[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*")
    def topics(name, values, pattern, maximum):
        if not isinstance(values, list) or len(values) > maximum or any(not isinstance(v, str) for v in values):
            raise ValueError(name + " exceeds its declared list bound")
        values = sorted(set(v.strip() for v in values))
        if any(len(v.encode("utf-8")) > 1024 or not pattern.fullmatch(v) for v in values):
            raise ValueError(name + " contains an invalid ROS graph name")
        return values
    p["robotTopics"] = topics("robotTopics", p.get("robotTopics", []), relative, 256)
    p["globalTopics"] = topics("globalTopics", p.get("globalTopics", ["/tf", "/tf_static", "/clock"]), absolute, 1024)
    p["slotIds"] = topics("slotIds", p.get("slotIds", []), re.compile(r"[a-z][a-z0-9-]{0,63}"), 256)
    if "topicsBySlot" in p:
        policies = p["topicsBySlot"]
        if not isinstance(policies, dict) or len(policies) > 256:
            raise ValueError("topicsBySlot requires at most 256 explicit slot declarations")
        normalized = {}
        for slot, selected_topics in policies.items():
            topics("topicsBySlot slot", [slot], re.compile(r"[a-z][a-z0-9-]{0,63}"), 1)
            normalized[slot] = topics("topicsBySlot topics", selected_topics, absolute, 256)
            if not normalized[slot]:
                raise ValueError("topicsBySlot requires nonempty topics for each declared slot")
        if len(json_bytes(normalized)) > 131072:
            raise ValueError("topicsBySlot exceeds 131072 bytes")
        p["topicsBySlot"] = normalized
    cameras = p.setdefault("cameras", [])
    if not isinstance(cameras, list) or len(cameras) > 32:
        raise ValueError("cameras exceeds its declared list bound")
    seen = set()
    for camera in cameras:
        if not isinstance(camera, dict) or set(camera) != {"root", "topics"}:
            raise ValueError("camera requires root and topics")
        camera["root"] = topics("camera root", [camera["root"]], absolute, 1)[0]
        if camera["root"] in seen:
            raise ValueError("duplicate camera root")
        seen.add(camera["root"])
        camera["topics"] = topics("camera topics", camera["topics"], relative, 32)
        if not camera["topics"]:
            raise ValueError("camera must explicitly name topics")
    p["cameras"] = sorted(cameras, key=lambda c: c["root"])
    if scientific != bool(cameras):
        raise ValueError("camera_scientific requires authored cameras; general uses globalTopics")
    if not p["robotTopics"] and not p.get("topicsBySlot") and not p["globalTopics"] and not p["includeMotionCapture"] and not scientific:
        raise ValueError("recorder requires explicit topic selection")
    if scientific and not preview and (not p.get("sessionId") or "localizationOffset" not in p):
        raise ValueError("scientific recording requires frozen sessionId and localizationOffset")
    for name, maximum in (("sessionId", 64), ("experimentResourceId", 128), ("experimentCommitId", 128)):
        if name in p and len(p[name].encode("utf-8")) > maximum:
            raise ValueError(name + " exceeds its identity bound")
    if "localizationOffset" in p:
        offset = p["localizationOffset"]
        if not isinstance(offset, dict) or set(offset) != {"x", "y", "z"} or any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 1000000 for v in offset.values()):
            raise ValueError("localizationOffset must contain finite XYZ meters within 1e6")
    boundary = p.get("worldBoundary")
    if boundary is not None and not isinstance(boundary, dict) or len(json_bytes(boundary)) > 65536:
        raise ValueError("worldBoundary must preserve the bounded frozen object or null")
    for name, extensions in (("calibrationFiles", (".yaml", ".yml")), ("algorithmSidecarFiles", (".mat", ".yaml", ".yml", ".json"))):
        files = p.setdefault(name, [])
        if not isinstance(files, list) or len(files) > 32:
            raise ValueError(name + " exceeds its declared bound")
        roles = set()
        for file in files:
            if not isinstance(file, dict) or set(file) != {"role", "path"}:
                raise ValueError(name + " requires role and path")
            role, path = file["role"].strip(), file["path"].strip()
            if not re.fullmatch(r"[a-z][a-z0-9-]{0,63}", role) or role in roles or not os.path.isabs(path) or "\x00" in path or os.path.splitext(path)[1].lower() not in extensions:
                raise ValueError("invalid or duplicate sidecar declaration")
            roles.add(role)
            file.update(role=role, path=path)
    excluded = p.setdefault("excludedTopics", [])
    if not isinstance(excluded, list) or len(excluded) > 64:
        raise ValueError("excludedTopics exceeds its declared bound")
    seen = set()
    for excluded_topic in excluded:
        if not isinstance(excluded_topic, dict) or set(excluded_topic) != {"topic", "reason"}:
            raise ValueError("excluded topic requires topic and reason")
        topic = topics("excluded topic", [excluded_topic["topic"]], absolute, 1)[0]
        reason = excluded_topic["reason"].strip()
        if topic in seen or not reason or len(reason.encode("utf-8")) > 512:
            raise ValueError("duplicate excluded topic or invalid reason")
        excluded_topic.update(topic=topic, reason=reason)
        seen.add(topic)
    p["excludedTopics"] = sorted(excluded, key=lambda v: v["topic"])
    facts = p.setdefault("factParameters", [])
    if not isinstance(facts, list) or len(facts) > 64:
        raise ValueError("factParameters exceeds its declared bound")
    seen = set()
    for fact in facts:
        if not isinstance(fact, dict) or not {"name", "purpose"} <= set(fact) or set(fact) - {"name", "purpose", "requestedValue"}:
            raise ValueError("invalid fact parameter declaration")
        name = topics("fact parameter", [fact["name"]], absolute, 1)[0]
        purpose = fact["purpose"].strip()
        if name in seen or not purpose or len(purpose.encode("utf-8")) > 512 or "requestedValue" in fact and len(json_bytes(fact["requestedValue"])) > 65536:
            raise ValueError("invalid or duplicate fact parameter")
        seen.add(name)
    estimated = math.ceil(p["expectedDurationMinutes"] * 60 * p["estimatedVideoBitrateMbps"] * 1000000 / 8 * p["capacitySafetyFactor"])
    if not scientific and estimated > p["splitSizeMiB"] * 1048576 * p["maxSplits"]:
        raise ValueError("planned split capacity is smaller than the estimated session")
    return p, estimated


def prepare(document, preview=False):
    p, estimated = normalize_parameters(document["parameters"], document["context"], preview)
    robots, context = document["robots"], document["context"]
    for key in ("experimentResourceId", "experimentCommitId"):
        if p.get(key) and p[key] != robots.get(key):
            raise ValueError(key + " does not match the frozen robot selection")
    resolved = resolve_recording_topics({"parameters": p, "robots": robots})
    sidecar = []
    for robot in robots.get("robots") or []:
        item = {key: copy.deepcopy(robot.get(key)) for key in ("id", "kind", "namespace", "hybridSource", "modelId", "robotAssetId", "robotAssetCommitId", "robotAssetDigest", "profileId", "initialPose", "visualization")}
        item["visualizationDigest"] = hashlib.sha256(json_bytes(item["visualization"])).hexdigest()
        runtime = robot.get("runtimeParameters") or {}
        body = runtime.get("mocap_rigid_body", "").strip()
        if not body:
            for kind in ("px4", "scout", "mecanum"):
                if robot.get(kind) is not None:
                    body = robot[kind].get("mocapRigidBodyName", "").strip()
                    break
        if body:
            item["mocapRigidBodyName"] = body
        sidecar.append(item)
    manifest = {"schemaVersion": 1, "recordNamingVersion": 1, "experimentName": context["experimentName"], "runMode": context["runMode"], "recordingProfile": p["recordingProfile"], "recordAllTopics": p["recordAllTopics"], "includeMotionCapture": p["includeMotionCapture"], "experimentResourceId": robots["experimentResourceId"], "experimentCommitId": robots["experimentCommitId"], "slotIds": resolved["slotIds"], "cameras": p["cameras"], "cameraTopicRoots": [c["root"] for c in p["cameras"]], "excludedTopics": p["excludedTopics"], "topics": resolved["topics"], "expectedDurationMinutes": p["expectedDurationMinutes"], "estimatedVideoBitrateMbps": p["estimatedVideoBitrateMbps"], "capacitySafetyFactor": p["capacitySafetyFactor"], "estimatedBytes": estimated, "robots": sidecar, "requestEvidence": "workflow-bound-request-not-producer-applied", "requestedParameters": document["parameters"], "factSources": {name: p[name] for name in ("calibrationFiles", "algorithmSidecarFiles")}, "timestampContract": {"imageTime": "xgc_camera_msgs/FrameTiming.source_time", "sceneTime": "ROS message header stamp or /clock", "alignment": "immutable sidecar; source bags are never rewritten"}}
    manifest["factSources"]["parameters"] = p["factParameters"]
    for key in ("sessionId", "localizationOffset", "worldBoundary"):
        if key in p:
            manifest[key] = p[key]
    if p["recordingProfile"] == "camera_scientific":
        manifest["scientificTotalLimitBytes"] = 10 * 1024 ** 3
    return p, resolved, manifest


def local_world_receipt_clock(context):
    # Use the immutable endpoint projection only for the local central XSim
    # world. No user parameter or ROS graph lookup selects the authority.
    if (context.get("runMode") != "simulation" or context.get("targetId") != "local"
            or context.get("slotId") or context.get("recordingEndpoint")
            or context.get("experimentType") == "onboard"
            or (context.get("scene") or {}).get("simulator") != "xsim"):
        return None
    endpoint = (context.get("endpoints") or {}).get("world")
    if isinstance(endpoint, str) and endpoint.startswith("/") and os.path.lexists(endpoint + ".clock-v1"):
        return endpoint
    return None


def record_arguments(document):
    p, resolved, manifest = prepare(document)
    import subprocess
    context = document["context"]
    archive = json.loads(subprocess.check_output(
        ["/usr/lib/xgc2/xgc-storage", "record-archive"], input=json_bytes({
            "session": {name: context[name] for name in (
                "experimentResourceId", "experimentName", "runMode")},
            "run": {"id": os.environ["XGC_RECORDER_RUN_ID"]}, "kind": "rosbag",
            "capacity": {"reserveBytes": (p["minFreeSpaceGiB"] << 30) + (512 << 20),
                         "estimatedBytes": min(manifest["estimatedBytes"] or (256 << 20), manifest.get("scientificTotalLimitBytes", p["splitSizeMiB"] * (1 << 20) * p["maxSplits"]))}
        }), timeout=10))
    os.environ["XGC_USER_FILES_DIR"] = archive["userFilesDir"]
    if "capacityFreeBytes" in archive:
        manifest["admissionFreeBytes"] = archive["capacityFreeBytes"]
    os.environ["ROS_MASTER_URI"] = p["rosMasterUri"]
    os.environ.pop("XGC_RECORDER_WORLD_CLOCK", None)
    world = local_world_receipt_clock(context)
    if world:
        os.environ["XGC_RECORDER_WORLD_CLOCK"] = world
        manifest["timestampContract"]["bagReceiveTime"] = "current frame of the same local XSim world"
    for name, field in (("ROS_IP", "rosIp"), ("ROS_HOSTNAME", "rosHostname")):
        if p[field]: os.environ[name] = p[field]
        else: os.environ.pop(name, None)
    output = archive["path"]
    slot_id = context.get("slotId", "")
    if not isinstance(slot_id, str) or slot_id and not re.fullmatch(r"[a-z][a-z0-9-]{0,63}", slot_id):
        raise ValueError("recording context.slotId is invalid")
    manifest.update(targetId=context["targetId"], slotId=slot_id, recordingId=archive["recordId"], recordPlannedAt=archive["plannedAt"],
                    runId=os.environ["XGC_RECORDER_RUN_ID"])
    return [sys.argv[0], p["rosInstallPath"], output[:-4], json.dumps(resolved["topics"]), str(p["splitSizeMiB"]), str(p["maxSplits"]), str(p["minFreeSpaceGiB"]), p["compression"], str(p["repeatLatched"]).lower(), str(p["expectedDurationMinutes"]), str(p["estimatedVideoBitrateMbps"]), str(p["capacitySafetyFactor"]), json_bytes(manifest).decode("utf-8")]


external_master_admission = True
try:
    if sys.argv[1:] == ["--prepare"]:
        _, resolved, manifest = prepare(read_preview_request(), preview=True)
        sys.stdout.buffer.write(json_bytes(dict(resolved, estimatedBytes=manifest["estimatedBytes"])))
        raise SystemExit(0)
    if sys.argv[1:] != ["--record"]:
        raise ValueError("usage: xgc_ros1_tools_adapter_rosbag_recorder --prepare|--record")
    document = read_record_request()
    context = document["context"]
    # Managed Session and member graphs have already awaited their owner.
    external_master_admission = (context.get("recordingEndpoint") is None
                                 and context["simulation"].get("rosMasterManaged") is not True)
    sys.argv = record_arguments(document)
except (ValueError, TypeError, KeyError) as error:
    sys.stderr.write("%s: %s\n" % (type(error).__name__, error))
    raise SystemExit(2)


def require_archive_path(path, playback=False):
    user_root = os.environ.get("XGC_USER_FILES_DIR", "")
    if not user_root or not os.path.isabs(user_root) or os.path.normpath(user_root) != user_root or user_root == "/":
        raise SystemExit("XGC_USER_FILES_DIR must select a clean absolute operator archive")
    archive = os.path.join(user_root, "Experiments")
    if not path or path.strip() != path or not os.path.isabs(path) or os.path.normpath(path) != path:
        raise SystemExit("ROS bag path must be a clean absolute path")
    if not playback and (path.endswith("/") or os.path.basename(path) in ("", ".", "..")):
        raise SystemExit("outputPrefix must end in a file name stem")
    inspected = path if playback else os.path.dirname(path)
    if os.path.commonpath([archive, inspected]) != archive:
        raise SystemExit("ROS bag path must be inside the operator Experiments archive")
    current = "/"
    for part in inspected.split("/")[1:]:
        current = os.path.join(current, part)
        try:
            info = os.lstat(current)
        except FileNotFoundError:
            break
        if stat.S_ISLNK(info.st_mode):
            raise SystemExit("ROS bag path component is a symlink")
        if not (playback and current == path and current != archive) and not stat.S_ISDIR(info.st_mode):
            raise SystemExit("ROS bag path component must be a directory")

require_archive_path(sys.argv[2])

import datetime
import shutil
import signal
import struct
import subprocess

# Record fact evidence is subordinate to this recorder's session-manifest.
# No current configuration is promoted to a producer application receipt.
import queue
import threading
import multiprocessing
import time


class RecordFacts:
    TOPIC = "/xgc/record_facts"
    MAX_BYTES = 1 << 20
    MAX_EVENTS = 4096
    MAX_TOTAL_BYTES = 64 << 20
    POLL_SECONDS = 1.0

    def __init__(self, manifest, directory):
        self.directory = directory
        self.declarations = manifest.get("factSources") or {}
        self.lock = threading.RLock()
        self.closed = threading.Event()
        self.messages = queue.Queue(maxsize=256)
        self.threads = []
        self.subscribers = []
        self.previous = {}
        self.producers = {}
        self.revision = 0
        self.persisted = -1
        self.dropped = 0
        self.stored_bytes = 0
        self.stored_hashes = set()
        self.stored_paths = {}
        self.rospy = None
        self.ros_process = None
        self.sealed = False
        self.state = {
            "schemaVersion": 2,
            "contract": "xgc.record-facts/v2",
            "observationStartedAt": self.clock(),
            "observationEndedAt": None,
            "status": "observing",
            "events": [],
            "coverage": {
                "applied": "producer-reported-only",
                "snapshots": "sampled-observations-not-application",
                "beforeObservation": "unknown",
                "afterLastApplication": "end-not-observed",
                "clockAlignment": "not-inferred",
                "unreportedSources": "unknown",
                "droppedEvents": 0,
            },
        }

    @staticmethod
    def clock():
        return {"unixTimeNs": str(time.time_ns()),
                "monotonicTimeNs": str(time.monotonic_ns())}

    @staticmethod
    def encoded(value):
        return json.dumps(value, sort_keys=True, separators=(",", ":"),
                          ensure_ascii=False, allow_nan=False).encode("utf-8")

    def enqueue(self, kind, source, payload, observed=None):
        if self.closed.is_set():
            return
        try:
            self.messages.put_nowait((kind, source, payload, observed or self.clock()))
        except queue.Full:
            with self.lock:
                self.dropped += 1
                self.revision += 1

    def store(self, data, label="fact", suffix=".json"):
        if len(data) > self.MAX_BYTES:
            raise ValueError("fact-payload-too-large")
        digest = hashlib.sha256(data).hexdigest()
        if digest not in self.stored_hashes and self.stored_bytes + len(data) > self.MAX_TOTAL_BYTES:
            raise ValueError("fact-byte-budget-exhausted")
        label = re.sub(r"[^a-zA-Z0-9_]+", "-", label).strip("-")[:64] or "fact"
        suffix = suffix if re.fullmatch(r"\.[a-zA-Z0-9]{1,8}", suffix) else ".data"
        relative = self.stored_paths.get(digest)
        if relative is None:
            relative = "record-facts/%s-revision-%06d%s" % (label, len(self.stored_hashes) + 1, suffix)
        root = os.path.join(self.directory, "record-facts")
        os.makedirs(root, exist_ok=True)
        if not stat.S_ISDIR(os.lstat(root).st_mode):
            raise ValueError("fact-directory-not-regular")
        path = os.path.join(self.directory, relative)
        try:
            fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
        except FileExistsError:
            fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
            with os.fdopen(fd, "rb") as stream:
                if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
                    raise ValueError("fact-blob-not-regular")
                existing = stream.read(self.MAX_BYTES + 1)
            if existing != data:
                raise ValueError("fact-blob-conflict")
        else:
            try:
                with os.fdopen(fd, "wb") as stream:
                    stream.write(data)
                    stream.flush()
                    os.fsync(stream.fileno())
                dfd = os.open(root, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
                try:
                    os.fsync(dfd)
                finally:
                    os.close(dfd)
            except BaseException:
                # A partial blob is never referenced by the manifest.
                os.unlink(path)
                raise
        if digest not in self.stored_hashes:
            self.stored_hashes.add(digest)
            self.stored_paths[digest] = relative
            self.stored_bytes += len(data)
        return {"relativePath": relative, "sha256": digest, "sizeBytes": len(data)}

    def append(self, event):
        with self.lock:
            if self.sealed:
                return None
            events = self.state["events"]
            if len(events) >= self.MAX_EVENTS:
                self.dropped += 1
                self.revision += 1
                return None
            event["ordinal"] = len(events)
            events.append(event)
            self.revision += 1
            return event

    def observation(self, kind, source, value, observed=None):
        data = self.encoded(value)
        key = (kind, source)
        digest = hashlib.sha256(data).hexdigest()
        if self.previous.get(key) == digest:
            return
        content = self.store(data, kind + "-" + source)
        entry = self.append({"kind": kind, "source": source,
            "evidence": "snapshot-observed", "observedAt": observed or self.clock(),
            "content": content, "validUntil": None,
            "validity": "observation-only; between-sample changes are unknown"})
        if entry is not None:
            self.previous[key] = digest

    def unavailable(self, kind, source, reason):
        key = ("unavailable", kind, source)
        if self.previous.get(key) == reason:
            return
        entry = self.append({"kind": kind, "source": source, "evidence": "unavailable",
                             "observedAt": self.clock(), "reason": reason})
        if entry is not None:
            self.previous[key] = reason
            self.previous.pop((kind, source), None)

    def file(self, declaration, kind):
        source = declaration["role"]
        path = declaration["path"]
        try:
            fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
            with os.fdopen(fd, "rb") as stream:
                before = os.fstat(stream.fileno())
                if not stat.S_ISREG(before.st_mode):
                    raise ValueError("not-regular")
                if before.st_size > self.MAX_BYTES:
                    raise ValueError("too-large")
                data = stream.read(self.MAX_BYTES + 1)
                after = os.fstat(stream.fileno())
            identity = lambda info: (info.st_dev, info.st_ino, info.st_size,
                                     info.st_mtime_ns, info.st_ctime_ns)
            if len(data) > self.MAX_BYTES:
                raise ValueError("too-large")
            if identity(before) != identity(after):
                raise ValueError("changed-during-read")
            digest = hashlib.sha256(data).hexdigest()
            if self.previous.get((kind, source)) == digest:
                return
            content = self.store(data, kind + "-" + source, os.path.splitext(path)[1])
            event = self.append({"kind": kind, "source": source,
                "evidence": "snapshot-observed", "observedAt": self.clock(),
                "content": content, "validUntil": None,
                "validity": "file-bytes-observed; consumer-load-unknown"})
            if event is not None:
                self.previous[(kind, source)] = digest
                self.previous.pop(("unavailable", kind, source), None)
        except (OSError, ValueError) as exc:
            self.unavailable(kind, source, str(exc) if isinstance(exc, ValueError) else type(exc).__name__)

    @staticmethod
    def validate_producer(value):
        if not isinstance(value, dict) or type(value.get("schemaVersion")) is not int or value["schemaVersion"] != 1:
            raise ValueError("unsupported-producer-schema")
        source = value.get("source")
        if not isinstance(source, dict) or any(not isinstance(source.get(key), str) or
                not source[key] or len(source[key]) > 512 for key in ("id", "instanceId", "kind")):
            raise ValueError("invalid-producer-identity")
        sequence = value.get("sequence")
        if type(sequence) is not int or sequence < 1 or sequence > 9007199254740991:
            raise ValueError("invalid-producer-sequence")
        if value.get("event") not in ("applied", "stopped") or value.get("evidence") != "producer-applied":
            raise ValueError("invalid-producer-evidence")
        clock = value.get("effectiveAt")
        if not isinstance(clock, dict) or any(not isinstance(clock.get(key), str) or
                not re.fullmatch(r"[0-9]{1,30}", clock[key]) for key in
                ("rosTimeNs", "unixTimeNs", "monotonicTimeNs")):
            raise ValueError("invalid-producer-clock")
        if not isinstance(value.get("values"), dict) or not isinstance(value.get("provenance"), dict):
            raise ValueError("missing-producer-values-or-provenance")
        RecordFacts.encoded(value)
        return (source["kind"], source["id"], source["instanceId"])

    def producer(self, text, observed):
        if not isinstance(text, str) or len(text.encode("utf-8")) > self.MAX_BYTES:
            raise ValueError("fact-payload-too-large")
        def reject_constant(_value):
            raise ValueError("non-finite-producer-json")
        def unique_object(pairs):
            result = {}
            for name, item in pairs:
                if name in result:
                    raise ValueError("duplicate-producer-key")
                result[name] = item
            return result
        value = json.loads(text, parse_constant=reject_constant, object_pairs_hook=unique_object)
        key = self.validate_producer(value)
        content = self.store(text.encode("utf-8"), "application-" + value["source"]["kind"])
        previous = self.producers.get(key)
        sequence = value["sequence"]
        continuity = "first-observed" if sequence == 1 else "prior-events-unobserved"
        if previous:
            if sequence == previous["sequence"] and content["sha256"] == previous["content"]["sha256"]:
                return
            if sequence <= previous["sequence"]:
                raise ValueError("producer-sequence-replay-or-conflict")
            continuity = "sequence-gap"
            before = previous["effectiveAt"]
            after = value["effectiveAt"]
            if sequence == previous["sequence"] + 1:
                continuity = "consecutive-producer-reports"
                if int(after["monotonicTimeNs"]) < int(before["monotonicTimeNs"]):
                    continuity = "producer-clock-regression"
                elif int(after["rosTimeNs"]) < int(before["rosTimeNs"]):
                    continuity = "ros-clock-regression"
        event = {"kind": "producer", "source": value["source"],
            "sequence": sequence, "event": value["event"], "evidence": "producer-applied",
            "effectiveAt": value["effectiveAt"], "observedAt": observed,
            "content": content, "continuity": continuity,
            "validity": {"from": value["effectiveAt"], "until": None,
                "basis": "producer-reported-transition", "endReason": "end-not-observed"}}
        with self.lock:
            event = self.append(event)
            if event is None:
                return
            if previous and previous["event"] == "applied":
                if continuity == "consecutive-producer-reports":
                    previous["validity"]["until"] = value["effectiveAt"]
                    previous["validity"]["endReason"] = value["event"]
                else:
                    previous["validity"]["endReason"] = continuity
            if value["event"] == "stopped":
                event["validity"] = None
            self.producers[key] = event

    def process_messages(self):
        # Bounded work per pass keeps files/parameters from being starved by a publisher.
        for _ in range(256):
            try:
                kind, source, value, observed = self.messages.get_nowait()
            except queue.Empty:
                break
            try:
                if kind == "producer":
                    self.producer(value, observed)
                elif kind == "unavailable":
                    self.unavailable("observer", source, value)
                else:
                    self.observation(kind, source, value, observed)
            except (ValueError, TypeError, KeyError, OSError, RecursionError) as exc:
                self.unavailable("observer", source, type(exc).__name__ + ":" + str(exc)[:200])

    def poll(self):
        for field, kind in (("calibrationFiles", "calibration-file"),
                            ("algorithmSidecarFiles", "algorithm-file")):
            for declaration in (self.declarations.get(field) or []):
                if self.closed.is_set():
                    return
                self.file(declaration, kind)
        declarations = (self.declarations.get("parameters") or [])
        if not declarations:
            return
        # Exactly authored names: never getParam('/') / getParamNames / scan HOME.
        import xmlrpc.client
        class Transport(xmlrpc.client.Transport):
            def make_connection(self, host):
                connection = super().make_connection(host)
                connection.timeout = 0.25
                return connection
        for declaration in declarations:
            if self.closed.is_set():
                return
            name = declaration["name"]
            try:
                with xmlrpc.client.ServerProxy(os.environ["ROS_MASTER_URI"], transport=Transport()) as master:
                    code, _message, value = master.getParam("/xgc_record_facts", name)
                if code != 1:
                    self.unavailable("parameter", name, "parameter-unavailable")
                    continue
                self.observation("parameter", name, value)
                self.previous.pop(("unavailable", "parameter", name), None)
            except Exception as exc:
                self.unavailable("parameter", name, type(exc).__name__)

    def run(self):
        next_poll = 0.0
        while not self.closed.is_set():
            self.process_messages()
            if time.monotonic() >= next_poll:
                try:
                    self.poll()
                except Exception as exc:
                    self.unavailable("observer", "snapshot-poll", type(exc).__name__)
                next_poll = time.monotonic() + self.POLL_SECONDS
            self.closed.wait(0.05)
        self.process_messages()

    def ros(self, roots):
        try:
            import rospy
            from std_msgs.msg import String
            from sensor_msgs.msg import CameraInfo
            self.rospy = rospy
            rospy.init_node("xgc_record_facts", anonymous=True, disable_signals=True)
            if self.closed.is_set():
                return
            self.subscribers.append(rospy.Subscriber(self.TOPIC, String,
                lambda message: self.enqueue("producer", self.TOPIC, message.data), queue_size=256))
            def camera(topic):
                def receive(message):
                    # CameraInfo is publisher-observed, not proof of consumer loading.
                    values = {"frameId": message.header.frame_id, "width": message.width,
                        "height": message.height, "distortionModel": message.distortion_model,
                        "D": list(message.D), "K": list(message.K), "R": list(message.R), "P": list(message.P),
                        "binningX": message.binning_x, "binningY": message.binning_y,
                        "roi": {"xOffset": message.roi.x_offset, "yOffset": message.roi.y_offset,
                            "height": message.roi.height, "width": message.roi.width,
                            "doRectify": message.roi.do_rectify}}
                    observed = self.clock()
                    observed["rosHeaderTimeNs"] = str(message.header.stamp.to_nsec())
                    self.enqueue("camera-info", topic, values, observed)
                return receive
            for root in roots:
                topic = root.rstrip("/") + "/camera_info"
                self.subscribers.append(rospy.Subscriber(topic, CameraInfo, camera(topic), queue_size=4))
            self.enqueue("observer", "ros-subscriptions", {"status": "subscribed", "factTopic": self.TOPIC,
                "cameraInfoTopics": [root.rstrip("/") + "/camera_info" for root in roots]})
        except Exception as exc:
            self.enqueue("unavailable", "ros-subscriptions", type(exc).__name__)

    def ros_worker(self, reader, writer, roots):
        # rospy registration can hold its topic lock while retrying a lost
        # master. Keep its shutdown hooks outside the recorder process.
        reader.close()
        def emit(kind, source, payload, observed=None):
            with self.lock:
                writer.send((kind, source, payload, observed or self.clock()))
        self.enqueue = emit
        def stop(_signum, _frame):
            if self.rospy is not None:
                self.rospy.signal_shutdown("recording finished")
            raise SystemExit(0)
        signal.signal(signal.SIGTERM, stop)
        self.ros(roots)
        if self.rospy is not None:
            self.rospy.spin()
        writer.close()

    def read_ros(self, reader):
        try:
            while True:
                self.enqueue(*reader.recv())
        except (EOFError, OSError):
            pass
        finally:
            reader.close()

    def start(self, roots):
        context = multiprocessing.get_context("fork")
        reader, writer = context.Pipe(duplex=False)
        self.ros_process = context.Process(target=self.ros_worker,
            args=(reader, writer, roots), daemon=True)
        self.ros_process.start()
        writer.close()
        for target, args in ((self.run, ()), (self.read_ros, (reader,))):
            thread = threading.Thread(target=target, args=args, daemon=True)
            self.threads.append(thread)
            thread.start()

    def snapshot(self, document):
        with self.lock:
            if self.persisted == self.revision:
                return False
            self.state["coverage"]["droppedEvents"] = self.dropped
            document["recordFacts"] = copy.deepcopy(self.state)
            if "topicCoverage" in self.state:
                document["topicCoverage"] = copy.deepcopy(self.state["topicCoverage"])
            self.persisted = self.revision
            return True

    def record_timebase(self, timebase):
        with self.lock:
            self.state["timebase"] = timebase
            self.revision += 1

    def timebase(self):
        with self.lock:
            return self.state.get("timebase")

    def record_topic_coverage(self, coverage):
        with self.lock:
            self.state["topicCoverage"] = coverage
            self.revision += 1

    def topic_coverage(self):
        with self.lock:
            return copy.deepcopy(self.state.get("topicCoverage"))

    def finish(self, document):
        # Stop accepting callbacks first; a blocked ROS master or file does not
        # delay native recorder shutdown. Such coverage is explicitly unknown.
        self.closed.set()
        if self.ros_process is not None:
            self.ros_process.terminate()
            self.ros_process.join(timeout=0.3)
            if self.ros_process.is_alive():
                self.ros_process.kill()
                self.ros_process.join()
            self.ros_process.close()
        for thread in self.threads:
            thread.join(timeout=0.3)
        with self.lock:
            self.sealed = True
            self.state["status"] = "closed"
            self.state["observationEndedAt"] = self.clock()
            self.state["coverage"]["pendingAtClose"] = self.messages.qsize()
            self.state["coverage"]["observerStillStopping"] = any(t.is_alive() for t in self.threads)
            self.revision += 1
        self.snapshot(document)


(root, output_prefix, topics_json, split_size_text, max_splits_text,
 min_space_text, compression, repeat_latched, duration_text, bitrate_text,
 safety_text, manifest_json) = sys.argv[1:]
topics = json.loads(topics_json)
manifest = json.loads(manifest_json)
if not isinstance(topics, list) or not topics or not all(isinstance(topic, str) and topic.startswith("/") for topic in topics):
    raise SystemExit("trusted ROS bag topic list is invalid")
if not isinstance(manifest, dict) or manifest.get("schemaVersion") != 1 or manifest.get("topics") != topics:
    raise SystemExit("trusted ROS bag session manifest is invalid")
excluded_topics = manifest.get("excludedTopics") or []
if not isinstance(excluded_topics, list) or not all(
        isinstance(item, dict) and isinstance(item.get("topic"), str) and item["topic"].startswith("/")
        and isinstance(item.get("reason"), str) and item["reason"] for item in excluded_topics):
    raise SystemExit("trusted ROS bag excludedTopics are invalid")
excluded_names = [item["topic"] for item in excluded_topics]
if any(topic in topics for topic in excluded_names):
    raise SystemExit("trusted ROS bag topic list contains an excluded topic")

# Recording owns derived-stream selection. No workflow preset scan or frozen
# copy roster is needed: original scientific topics never match this namespace.
exclusion_pattern = ""
if manifest.get("recordAllTopics", False):
    derived_pattern = r"/xgc/display(?:/.*)?"
    explicit_copies = [topic for topic in topics if topic.startswith("/xgc/display/")]
    if explicit_copies:
        derived_pattern = "(?!(?:" + "|".join(re.escape(topic) for topic in explicit_copies) + ")$)" + derived_pattern
    exclusion_pattern = "^(?:" + "|".join([re.escape(topic) for topic in excluded_names] + [derived_pattern]) + ")$"
    if len(exclusion_pattern.encode("utf8")) > 96 * 1024:
        raise SystemExit("ROS bag exclusion pattern exceeds 96KiB")
    manifest["excludedTopicPatterns"] = [{"pattern": derived_pattern, "reason": "derived display copies; explicitly selected copies and scientific sources remain recorded"}]
naming_version = manifest.get("recordNamingVersion", 0)
if naming_version not in (0, 1) or isinstance(naming_version, bool):
    raise SystemExit("trusted ROS bag record naming version is invalid")
recording_id = manifest.get("recordingId")
if naming_version == 1 and (not isinstance(recording_id, str) or re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,254}", recording_id) is None):
    raise SystemExit("trusted ROS bag record identity is invalid")
recording_profile = manifest.get("recordingProfile")
if recording_profile not in ("general", "camera_scientific"):
    raise SystemExit("trusted ROS bag recording profile is invalid")
if compression not in ("none", "lz4", "bz2"):
    raise SystemExit("trusted ROS bag compression is invalid")
if repeat_latched not in ("true", "false"):
    raise SystemExit("trusted ROS bag repeat-latched value is invalid")
try:
    split_size = int(split_size_text)
    max_splits = int(max_splits_text)
    min_space_gib = int(min_space_text)
    duration_minutes = int(duration_text)
    bitrate_mbps = float(bitrate_text)
    safety_factor = float(safety_text)
except ValueError as exc:
    raise SystemExit("trusted ROS bag capacity parameters are invalid") from exc
if split_size < 64 or max_splits < 1 or min_space_gib < 1 or duration_minutes < 1 or bitrate_mbps < 0 or safety_factor < 1:
    raise SystemExit("trusted ROS bag capacity parameters are out of range")
output_directory = os.path.dirname(output_prefix)
os.makedirs(output_directory, exist_ok=True)
expected_bytes = math.ceil(duration_minutes * 60 * bitrate_mbps * 1000000 / 8 * safety_factor)
planned_capacity_bytes = split_size * 1024 * 1024 * max_splits
stop_limit_bytes = planned_capacity_bytes
if recording_profile == "camera_scientific":
    limit = manifest.get("scientificTotalLimitBytes")
    if isinstance(limit, bool) or not isinstance(limit, int) or limit < 64 * 1024 * 1024:
        raise SystemExit("trusted ROS bag scientificTotalLimitBytes is invalid")
    stop_limit_bytes = limit
LIVE_DISK_GUARD_INTERVAL_SECONDS = 5.0
SOFT_RESERVE_HEADROOM_BYTES = 512 * 1024 * 1024
DEFAULT_NON_VIDEO_BUDGET_BYTES = 256 * 1024 * 1024
SAFETY_CRITICAL_EXACT_TOPICS = frozenset((
    "/clock",
    "/command",
    "/tro_dmpc_v2/planning_state",
    "/tro_dmpc_v2/runtime",
    "/formation/switch_pattern",
    "/move_base_simple/goal",
))
SAFETY_CRITICAL_TOPIC_SUFFIXES = (
    "/pose",
    "/mavros/state",
    "/mavros/extended_state",
    "/mavros/vision_pose/pose",
    "/mavros/imu/data",
    "/mavros/battery",
    "/mavros/local_position/odom",
    "/mavros/local_position/pose",
    "/mavros/local_position/velocity_local",
    "/mavros/setpoint_raw/local",
    "/alg/setpoint_raw/local",
    "/alg/v2_stats",
)


def is_safety_critical_topic(topic):
    return topic in SAFETY_CRITICAL_EXACT_TOPICS or any(
        topic.endswith(suffix) for suffix in SAFETY_CRITICAL_TOPIC_SUFFIXES
    )


def build_startup_topic_coverage(selected_topics, published_topics, registered_topics, connected_topics, observed_at):
    selected_sorted = sorted(set(selected_topics))
    published_set = set(published_topics)
    registered_set = set(registered_topics)
    connected_set = set(connected_topics) if connected_topics is not None else set()
    entries = {}
    published_at_arm = []
    connected_at_arm = []
    unpublished_at_arm = []
    safety_critical = []
    missing_safety_at_arm = []
    for topic in selected_sorted:
        published = topic in published_set
        subscribed = topic in registered_set
        connected = topic in connected_set
        critical = is_safety_critical_topic(topic)
        if published:
            published_at_arm.append(topic)
            startup_status = "connected" if connected else "published_not_connected"
            coverage_status = "connected_samples_unverified" if connected else "published_samples_unverified"
        else:
            unpublished_at_arm.append(topic)
            startup_status = "unpublished"
            coverage_status = "unpublished_at_arm"
        if connected:
            connected_at_arm.append(topic)
        if critical:
            safety_critical.append(topic)
            if not published:
                missing_safety_at_arm.append(topic)
        entries[topic] = {
            "selected": True,
            "safetyCritical": critical,
            "publishedAtArm": published,
            "subscribedAtArm": subscribed,
            "connectedAtArm": connected,
            "startupStatus": startup_status,
            "sampleCount": None,
            "firstSampleTimeNs": None,
            "coverageStatus": coverage_status,
        }
    return {
        "schemaVersion": 1,
        "evidence": "startup-graph-observed-not-samples",
        "observedAt": observed_at,
        "selectedTopics": selected_sorted,
        "publishedAtArmTopics": published_at_arm,
        "connectedAtArmTopics": connected_at_arm,
        "unpublishedAtArmTopics": unpublished_at_arm,
        "safetyCriticalTopics": safety_critical,
        "missingSafetyCriticalAtArm": missing_safety_at_arm,
        "missingSafetyCriticalTopics": list(missing_safety_at_arm),
        "observedSampleTopics": None,
        "zeroSampleTopics": None,
        "unpublishedSelectedTopics": list(unpublished_at_arm),
        "topics": entries,
    }


reserve_bytes = min_space_gib * 1024 * 1024 * 1024
soft_reserve_bytes = reserve_bytes + SOFT_RESERVE_HEADROOM_BYTES
def available_bytes(directory):
    statfs = os.statvfs(directory)
    return statfs.f_bavail * statfs.f_frsize

free_bytes = manifest.pop("admissionFreeBytes", None)
if free_bytes is None:
    free_bytes = available_bytes(output_directory)
if manifest.get("estimatedBytes") != expected_bytes:
    raise SystemExit("trusted ROS bag capacity estimate does not match the session manifest")
if recording_profile != "camera_scientific" and expected_bytes > planned_capacity_bytes:
    raise SystemExit("ROS bag capacity preflight failed: planned split capacity is smaller than the estimated session")
default_non_video_budget_bytes = min(DEFAULT_NON_VIDEO_BUDGET_BYTES, stop_limit_bytes) if expected_bytes == 0 else 0
needed_bytes = min(expected_bytes if expected_bytes > 0 else default_non_video_budget_bytes, stop_limit_bytes)
manifest_path = os.path.join(output_directory, "session-manifest.json")

def utc_now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat().replace("+00:00", "Z")

def write_capture_json(path, document):
    encoded = (json.dumps(document, ensure_ascii=False, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8")
    temporary = path + ".part." + str(os.getpid())
    try:
        with open(temporary, "wb") as stream:
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass
    directory_fd = os.open(output_directory, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)

prefix_name = os.path.basename(output_prefix)
native_pattern = re.compile(re.escape(prefix_name) + r"_(0|[1-9][0-9]*)\.bag$")

last_capacity_notice = None

def write_capacity_notice(document):
    global last_capacity_notice
    alert = document.get("capacityAlert")
    if alert and alert.get("observedAt") != last_capacity_notice:
        notice = {key: document.get(key) for key in ("sessionId", "runId", "recordingId", "targetId", "slotIds",
                  "capacityAlertKind", "capacityStopReason", "capacityLimitReached", "capacityProbeError",
                  "capacityThresholdBytes", "capacityFreeBytes", "capacityAlert")}
        write_capture_json(os.path.join(output_directory, "recording-capacity.json"), notice)
        last_capacity_notice = alert.get("observedAt")

def write_manifest(document):
    write_capacity_notice(document)
    write_capture_json(manifest_path, document)


def recorded_paths():
    # User-readable experiment names may contain glob metacharacters.
    paths = []
    for entry in os.scandir(output_directory):
        suffix = entry.name[len(prefix_name):] if entry.name.startswith(prefix_name) else ""
        if suffix[:1] in ("_", "-", ".") and (suffix.endswith(".bag") or suffix.endswith(".bag.active")):
            paths.append(entry.path)
    return sorted(paths)

def recorded_bytes():
    total = 0
    for path in recorded_paths():
        try:
            info = os.lstat(path)
            if stat.S_ISREG(info.st_mode):
                total += info.st_size
        except OSError:
            continue
    return total

def move_closed_without_replacement(source, destination):
    source_info = os.lstat(source)
    if not stat.S_ISREG(source_info.st_mode):
        raise RuntimeError("finalized bag is not a regular file")
    source_fd = os.open(source, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0))
    try:
        opened = os.fstat(source_fd)
        if (opened.st_dev, opened.st_ino, opened.st_size) != (source_info.st_dev, source_info.st_ino, source_info.st_size):
            raise RuntimeError("closed bag changed before preservation")
        os.fsync(source_fd)
    finally:
        os.close(source_fd)
    try:
        os.link(source, destination, follow_symlinks=False)
    except FileExistsError:
        destination_info = os.lstat(destination)
        # Interrupted link+unlink resumes only when both names are this exact
        # inode. Foreign existing bytes are never replaced, even if identical.
        if not stat.S_ISREG(destination_info.st_mode) or (source_info.st_dev, source_info.st_ino) != (destination_info.st_dev, destination_info.st_ino):
            raise RuntimeError("readable bag destination already exists")
    directory_fd = os.open(output_directory, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try:
        os.fsync(directory_fd)
        os.unlink(source)
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)

def inventory_partial_files(document):
    # Retained `.bag.active` bytes are evidence of an incomplete native
    # finalization; every failure path reports them instead of dropping them.
    document.setdefault("bagFiles", [])
    known = {entry.get("name") for entry in document["bagFiles"]}
    try:
        paths = recorded_paths()
    except OSError:
        return
    for path in paths:
        name = os.path.basename(path)
        if not name.endswith(".bag.active") or name in known:
            continue
        try:
            info = os.lstat(path)
        except OSError:
            continue
        if stat.S_ISREG(info.st_mode):
            document["bagFiles"].append({"name": name, "state": "partial", "sizeBytes": info.st_size})

MAX_INDEX_SCAN_RECORDS = 1000000
MAX_CHUNK_INDEX_RECORDS = 4096
MAX_INDEX_SCAN_BYTES = 16 * 1024 * 1024
MAX_CAPACITY_EVENTS = 64


def _monitor_disk_space(
    output_dir,
    soft_reserve,
    state,
    manifest_doc,
    *,
    phase="live",
    host="",
    rec_id="",
    disk_usage_fn=None,
    now_fn=None,
    on_low_space=None,
    facts_observer=None,
    stop_on_low_space=True,
):
    """Probe output_dir free space via statvfs/disk_usage and record measured
    low-space OR probe-error capacity events without ever swallowing OSError
    or mislabeling probe failures as confirmed low space.
    """
    observed_at = (now_fn or utc_now)()
    max_events = int(globals().get("MAX_CAPACITY_EVENTS", 64))
    state["lastCheckedAt"] = observed_at
    try:
        free_val = int(disk_usage_fn(output_dir).free) if disk_usage_fn is not None else available_bytes(output_dir)
    except OSError as exc:
        err_msg = "%s: %s" % (type(exc).__name__, exc)
        state["consecutiveProbeFailures"] = int(state.get("consecutiveProbeFailures", 0)) + 1
        state["totalProbeFailures"] = int(state.get("totalProbeFailures", 0)) + 1
        state["probeError"] = err_msg
        state["probeStatus"] = "probe_error"
        if state.get("alertKind") != "low_space":
            state["alertKind"] = "probe_error"
        event = {
            "kind": "recording.capacity_alert",
            "capacityAlertKind": "probe_error",
            "severity": "warning",
            "phase": phase,
            "host": host,
            "path": output_dir,
            "freeBytes": None,
            "thresholdBytes": soft_reserve,
            "recordingStopped": False,
            "flightControlAffected": False,
            "reason": "disk_probe_error",
            "status": "probe_error",
            "capacityProbeError": err_msg,
            "consecutiveProbeFailures": state["consecutiveProbeFailures"],
            "totalProbeFailures": state["totalProbeFailures"],
            "recordingId": rec_id,
            "observedAt": observed_at,
        }
        events = manifest_doc.setdefault("capacityEvents", [])
        if len(events) < max_events:
            events.append(event)
        manifest_doc["capacityAlertKind"] = state["alertKind"]
        manifest_doc["capacityProbeStatus"] = "probe_error"
        manifest_doc["capacityProbeError"] = err_msg
        manifest_doc["capacityProbeConsecutiveFailures"] = state["consecutiveProbeFailures"]
        manifest_doc["capacityProbeTotalFailures"] = state["totalProbeFailures"]
        manifest_doc["capacityProbeLastErrorAt"] = observed_at
        if state.get("alertKind") != "low_space":
            state["latestAlert"] = event
            manifest_doc["capacityAlert"] = event
        if facts_observer is not None:
            facts_observer.append({
                "kind": "capacity-alert",
                "source": "disk-guard",
                "evidence": "statvfs-error",
                "observedAt": facts_observer.clock(),
                "alert": event,
            })
        return True, event

    state["observedFreeBytes"] = free_val
    state["consecutiveProbeFailures"] = 0
    state["probeError"] = None
    if free_val <= soft_reserve:
        state["limitReached"] = True
        state["stopReason"] = "low_free_space"
        state["alertKind"] = "low_space"
        state["probeStatus"] = "low_space"
        event = {
            "kind": "recording.capacity_alert",
            "capacityAlertKind": "low_space",
            "event": "low_space_stopped",
            "severity": "critical",
            "phase": phase,
            "host": host,
            "path": output_dir,
            "freeBytes": free_val,
            "thresholdBytes": soft_reserve,
            "recordingStopped": bool(stop_on_low_space),
            "flightControlAffected": False,
            "reason": "low_free_space",
            "status": "low_space",
            "consecutiveProbeFailures": 0,
            "totalProbeFailures": int(state.get("totalProbeFailures", 0)),
            "recordingId": rec_id,
            "observedAt": observed_at,
        }
        state["latestAlert"] = event
        events = manifest_doc.setdefault("capacityEvents", [])
        if len(events) < max_events:
            events.append(event)
        manifest_doc["capacityLimitReached"] = True
        manifest_doc["capacityStopReason"] = "low_free_space"
        manifest_doc["capacityAlertKind"] = "low_space"
        manifest_doc["capacityProbeStatus"] = "low_space"
        manifest_doc["capacityProbeConsecutiveFailures"] = 0
        manifest_doc["capacityProbeTotalFailures"] = int(state.get("totalProbeFailures", 0))
        manifest_doc.pop("capacityProbeError", None)
        manifest_doc["capacityFreeBytes"] = free_val
        manifest_doc["capacityThresholdBytes"] = soft_reserve
        manifest_doc["capacityObservedFreeBytes"] = free_val
        manifest_doc["capacitySoftReserveBytes"] = soft_reserve
        manifest_doc["capacityGuardTriggeredAt"] = observed_at
        manifest_doc["capacityAlert"] = event
        if facts_observer is not None:
            facts_observer.append({
                "kind": "capacity-alert",
                "source": "disk-guard",
                "evidence": "statvfs-observed",
                "observedAt": facts_observer.clock(),
                "alert": event,
            })
        if stop_on_low_space and on_low_space is not None:
            on_low_space(event)
        return True, event

    changed = False
    if state.get("probeStatus") == "probe_error":
        state["probeStatus"] = "ok"
        manifest_doc["capacityProbeStatus"] = "ok"
        manifest_doc["capacityProbeConsecutiveFailures"] = 0
        manifest_doc.pop("capacityProbeError", None)
        changed = True
    return changed, None


def _parse_bag_header_fields(raw):
    fields = {}
    offset = 0
    total = len(raw)
    while offset < total:
        if offset + 4 > total:
            return None
        field_len = struct.unpack_from("<I", raw, offset)[0]
        offset += 4
        if offset + field_len > total:
            return None
        entry = raw[offset:offset + field_len]
        offset += field_len
        sep = entry.find(b"=")
        if sep <= 0:
            return None
        fields[entry[:sep]] = entry[sep + 1:]
    return fields


def _read_bag_record_header(stream, file_size):
    raw_len = stream.read(4)
    if not raw_len:
        return None
    if len(raw_len) != 4:
        raise ValueError("truncated bag header length")
    header_len = struct.unpack("<I", raw_len)[0]
    if header_len > 16 * 1024 * 1024 or stream.tell() + header_len + 4 > file_size:
        raise ValueError("invalid bag header length")
    header_bytes = stream.read(header_len)
    if len(header_bytes) != header_len:
        raise ValueError("truncated bag header")
    fields = _parse_bag_header_fields(header_bytes)
    if fields is None:
        raise ValueError("malformed bag header")
    raw_data_len = stream.read(4)
    if len(raw_data_len) != 4:
        raise ValueError("truncated bag data length")
    data_len = struct.unpack("<I", raw_data_len)[0]
    data_pos = stream.tell()
    if data_pos + data_len > file_size:
        raise ValueError("truncated bag record payload")
    return fields, data_pos, data_len


def inspect_bag_index(
    stream,
    *,
    max_records=None,
    max_chunk_index_records=None,
    max_scan_bytes=None,
):
    """Inspect a closed ROS1 Bag v2.0 index without decompressing payloads.

    Rejects truncated or EOF-only indexes, bounds total retained/scanned index
    bytes via MAX_INDEX_SCAN_BYTES, tracks scan completeness explicitly
    (indexScanComplete / indexScanTruncatedReason), and never substitutes a
    chunk start time for an unknown topic timestamp.
    """
    try:
        record_limit = int(
            globals().get("MAX_INDEX_SCAN_RECORDS", 1000000) if max_records is None else max_records
        )
        chunk_idx_limit = int(
            globals().get("MAX_CHUNK_INDEX_RECORDS", 4096)
            if max_chunk_index_records is None else max_chunk_index_records
        )
        byte_budget = int(
            globals().get("MAX_INDEX_SCAN_BYTES", 16 * 1024 * 1024)
            if max_scan_bytes is None else max_scan_bytes
        )
        if record_limit <= 0 or chunk_idx_limit <= 0 or byte_budget <= 0:
            raise ValueError("invalid index scan bounds")

        file_size = os.fstat(stream.fileno()).st_size
        stream.seek(0)
        magic = stream.read(13)
        if magic != b"#ROSBAG V2.0\n":
            return None
        header_rec = _read_bag_record_header(stream, file_size)
        if header_rec is None:
            return None
        bag_fields, header_data_pos, header_data_len = header_rec
        if bag_fields.get(b"op") != b"\x03":
            return None
        index_pos_raw = bag_fields.get(b"index_pos")
        conn_count_raw = bag_fields.get(b"conn_count")
        chunk_count_raw = bag_fields.get(b"chunk_count")
        if (index_pos_raw is None or len(index_pos_raw) != 8
                or conn_count_raw is None or len(conn_count_raw) != 4
                or chunk_count_raw is None or len(chunk_count_raw) != 4):
            return None
        index_pos = struct.unpack("<Q", index_pos_raw)[0]
        expected_conn_count = struct.unpack("<I", conn_count_raw)[0]
        expected_chunk_count = struct.unpack("<I", chunk_count_raw)[0]
        header_end = header_data_pos + header_data_len
        # Reject unindexed bags (index_pos == 0), overlapping headers, and any
        # index pointing at or beyond EOF.
        if index_pos < header_end or index_pos >= file_size:
            return None
        stream.seek(index_pos)

        connections = {}
        topic_counts = {}
        first_chunk_for_conn = {}
        exact_first_ns_by_conn = {}
        clock_sample = False
        retained_bytes = 0
        index_scan_complete = True
        index_scan_truncated_reason = None
        conn_records_seen = 0
        chunk_info_records_seen = 0

        def read_budgeted(data_len):
            nonlocal retained_bytes, index_scan_complete, index_scan_truncated_reason
            if retained_bytes + data_len > byte_budget:
                index_scan_complete = False
                index_scan_truncated_reason = "index_byte_budget_exceeded"
                return None
            retained_bytes += data_len
            data = stream.read(data_len)
            if len(data) != data_len:
                raise ValueError("truncated bag record payload")
            return data

        def handle_connection(fields, data):
            conn_raw = fields.get(b"conn")
            topic_raw = fields.get(b"topic")
            if conn_raw is None or len(conn_raw) != 4 or topic_raw is None:
                raise ValueError("malformed connection record")
            cid = struct.unpack("<I", conn_raw)[0]
            topic = topic_raw.decode("utf-8", errors="replace")
            conn_fields = _parse_bag_header_fields(data)
            if conn_fields is None:
                raise ValueError("malformed connection header payload")
            datatype = (conn_fields.get(b"type") or b"").decode("utf-8", errors="replace")
            connections[cid] = (topic, datatype)

        def handle_index_data(fields, data):
            conn_raw = fields.get(b"conn")
            count_raw = fields.get(b"count")
            ver_raw = fields.get(b"ver")
            if (conn_raw is None or len(conn_raw) != 4 or count_raw is None
                    or len(count_raw) != 4 or ver_raw != struct.pack("<I", 1)):
                raise ValueError("malformed index_data record")
            cid = struct.unpack("<I", conn_raw)[0]
            count = struct.unpack("<I", count_raw)[0]
            if len(data) < count * 12:
                raise ValueError("truncated index_data record payload")
            if count == 0:
                return
            earliest = None
            for idx in range(count):
                sec, nsec = struct.unpack_from("<II", data, idx * 12)
                stamp_ns = sec * 1000000000 + nsec
                if earliest is None or stamp_ns < earliest:
                    earliest = stamp_ns
            if earliest is not None:
                prev = exact_first_ns_by_conn.get(cid)
                if prev is None or earliest < prev:
                    exact_first_ns_by_conn[cid] = earliest

        def handle_chunk_info(fields, data):
            ver_raw = fields.get(b"ver")
            chunk_pos_raw = fields.get(b"chunk_pos")
            start_raw = fields.get(b"start_time")
            count_raw = fields.get(b"count")
            if (ver_raw != struct.pack("<I", 1) or chunk_pos_raw is None or len(chunk_pos_raw) != 8
                    or start_raw is None or len(start_raw) != 8 or count_raw is None or len(count_raw) != 4):
                raise ValueError("malformed chunk_info record")
            chunk_pos = struct.unpack("<Q", chunk_pos_raw)[0]
            if chunk_pos < header_end or chunk_pos >= file_size:
                raise ValueError("chunk_pos out of file bounds")
            sec, nsec = struct.unpack("<II", start_raw)
            start_ns = sec * 1000000000 + nsec
            pair_count = struct.unpack("<I", count_raw)[0]
            if len(data) < pair_count * 8:
                raise ValueError("truncated chunk_info record payload")
            for idx in range(pair_count):
                cid, msg_count = struct.unpack_from("<II", data, idx * 8)
                if msg_count <= 0:
                    continue
                prev = first_chunk_for_conn.get(cid)
                if prev is None or start_ns < prev[0]:
                    first_chunk_for_conn[cid] = (start_ns, chunk_pos)
                topic_info = connections.get(cid)
                if topic_info is not None:
                    topic, _dtype = topic_info
                    topic_counts[topic] = topic_counts.get(topic, 0) + msg_count

        pending_chunk_infos = []
        records_read = 0
        while stream.tell() < file_size:
            if records_read >= record_limit:
                index_scan_complete = False
                index_scan_truncated_reason = "index_record_limit_exceeded"
                break
            records_read += 1
            rec = _read_bag_record_header(stream, file_size)
            if rec is None:
                break
            fields, data_pos, data_len = rec
            op = fields.get(b"op")
            if op == b"\x07":
                payload = read_budgeted(data_len)
                if payload is None:
                    break
                conn_records_seen += 1
                handle_connection(fields, payload)
            elif op == b"\x06":
                payload = read_budgeted(data_len)
                if payload is None:
                    break
                chunk_info_records_seen += 1
                pending_chunk_infos.append((
                    {k: fields.get(k) for k in (b"ver", b"chunk_pos", b"start_time", b"count")},
                    payload,
                ))
            elif op == b"\x04":
                payload = read_budgeted(data_len)
                if payload is None:
                    break
                handle_index_data(fields, payload)
            else:
                stream.seek(data_pos + data_len)

        # If the scan reached EOF without hitting limits/budgets, verify the
        # trailing index actually contained all declared connections and chunks.
        if index_scan_complete and (
            conn_records_seen < expected_conn_count or chunk_info_records_seen < expected_chunk_count
        ):
            return None

        for fields, data in pending_chunk_infos:
            handle_chunk_info(fields, data)

        # Resolve exact per-topic first-sample timestamps from Index Data (op=0x04)
        # immediately following each unique earliest chunk. Never substitute a
        # chunk start time when exact per-message index timestamps are unavailable.
        if index_scan_complete:
            unique_chunk_positions = sorted({pos for _start_ns, pos in first_chunk_for_conn.values()})
            for chunk_pos in unique_chunk_positions:
                stream.seek(chunk_pos)
                chunk_rec = _read_bag_record_header(stream, file_size)
                if chunk_rec is None:
                    raise ValueError("truncated chunk record at EOF")
                c_fields, c_data_pos, c_data_len = chunk_rec
                if c_fields.get(b"op") != b"\x05":
                    raise ValueError("chunk_pos does not point to chunk record")
                stream.seek(c_data_pos + c_data_len)
                scanned = 0
                while stream.tell() < file_size:
                    if scanned >= chunk_idx_limit:
                        peek_pos = stream.tell()
                        next_rec = _read_bag_record_header(stream, file_size)
                        if next_rec is not None and next_rec[0].get(b"op") == b"\x04":
                            index_scan_complete = False
                            index_scan_truncated_reason = "chunk_index_record_limit_exceeded"
                        stream.seek(peek_pos)
                        break
                    idx_rec = _read_bag_record_header(stream, file_size)
                    if idx_rec is None:
                        break
                    i_fields, i_data_pos, i_data_len = idx_rec
                    if i_fields.get(b"op") != b"\x04":
                        break
                    scanned += 1
                    payload = read_budgeted(i_data_len)
                    if payload is None:
                        break
                    handle_index_data(i_fields, payload)
                if not index_scan_complete:
                    break

        first_sample_ns = {}
        for cid, (topic, datatype) in connections.items():
            if topic == "/clock" and datatype == "rosgraph_msgs/Clock" and cid in first_chunk_for_conn:
                clock_sample = True
            if index_scan_complete:
                exact_ns = exact_first_ns_by_conn.get(cid)
                if exact_ns is not None:
                    prev = first_sample_ns.get(topic)
                    if prev is None or exact_ns < prev:
                        first_sample_ns[topic] = exact_ns

        return {
            "topicCounts": topic_counts,
            "topicFirstSampleNs": {topic: str(ns) for topic, ns in first_sample_ns.items()} if index_scan_complete else {},
            "clockSampleObserved": True if clock_sample else (False if index_scan_complete else None),
            "indexScanComplete": index_scan_complete,
            "indexScanTruncatedReason": index_scan_truncated_reason,
            "indexScanBytesRead": retained_bytes,
        }
    except (OSError, ValueError, struct.error):
        return None


def clock_sample_in_index(stream):
    # Bag v2 stores connection IDs and counts in chunk summaries. No message
    # payload or per-message index is needed for this finite observation.
    try:
        import rosbag
    except ImportError:
        summary = inspect_bag_index(stream)
        return None if summary is None else summary["clockSampleObserved"]
    try:
        stream.seek(0)
        with os.fdopen(os.dup(stream.fileno()), "rb") as view, rosbag.Bag(view, "r", skip_index=True) as bag:
            if bag.version != 200:
                return None
            clocks = {c.id for c in bag._get_connections("/clock") if c.datatype == "rosgraph_msgs/Clock"}
            return any(chunk.connection_counts.get(clock, 0) > 0 for chunk in bag._chunks for clock in clocks)
    except (OSError, ValueError, rosbag.ROSBagException):
        return None


def publish_parts(document):
    # A central recorder can cover several frozen slots. Empty slotId retains
    # that shared scope; it must never be guessed from the first selected robot.
    slot_id = document.get("slotId", "")
    if not isinstance(slot_id, str) or slot_id and not re.fullmatch(r"[a-z][a-z0-9-]{0,63}", slot_id):
        raise RuntimeError("recorder part has invalid accepted slotId")
    parts = []
    if document.get("archiveFinalizationState") != "finalized" or document.get("status") == "failed":
        document["parts"] = parts
        return
    def identity(info):
        return {"device": info.st_dev, "inode": info.st_ino, "sizeBytes": info.st_size,
                "mtimeNs": info.st_mtime_ns, "ctimeNs": info.st_ctime_ns}
    timebase = (document.get("recordFacts") or {}).get("timebase")
    inspect_clock = timebase is not None and timebase["clockCaptureSelected"]
    bag_inspector = globals().get("inspect_bag_index")
    inspect_topics = bag_inspector is not None and bool(document.get("topics"))
    clock_samples = []
    part_topic_summaries = []
    for entry in document.get("bagFiles") or []:
        if entry.get("state") != "finalized":
            continue
        name = entry["name"]
        if not isinstance(name, str) or os.path.basename(name) != name or name in ("", ".", ".."):
            raise RuntimeError("recorder part name is outside its owned directory")
        path = os.path.join(output_directory, name)
        info = os.lstat(path)
        if not stat.S_ISREG(info.st_mode) or info.st_size != entry["sizeBytes"]:
            raise RuntimeError("issued bag identity changed")
        observed = identity(info)
        cached = document.get("partContentReceipts", {}).get(name, {})
        receipt = cached.get("contentIdentity")
        if receipt:
            if receipt != observed or not re.fullmatch(r"[0-9a-f]{64}", cached.get("sha256", "")):
                raise RuntimeError("issued bag content changed after publication")
            pinned = cached["sha256"]
            clock_sample = cached.get("clockSampleObserved")
            topic_summary = cached.get("topicIndexSummary")
        else:
            descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
            with os.fdopen(descriptor, "rb") as stream:
                if identity(os.fstat(stream.fileno())) != observed:
                    raise RuntimeError("issued bag changed before hashing")
                digest = hashlib.sha256()
                for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(chunk)
                topic_summary = bag_inspector(stream) if inspect_topics else None
                if inspect_clock:
                    if topic_summary is not None:
                        clock_sample = topic_summary["clockSampleObserved"]
                    else:
                        clock_sample = clock_sample_in_index(stream)
                else:
                    clock_sample = None
                if identity(os.fstat(stream.fileno())) != observed:
                    raise RuntimeError("issued bag changed during hashing")
            pinned = digest.hexdigest()
            cached = {"sha256": pinned, "contentIdentity": observed}
            if inspect_clock:
                cached["clockSampleObserved"] = clock_sample
            if inspect_topics:
                cached["topicIndexSummary"] = topic_summary
            document.setdefault("partContentReceipts", {})[name] = cached
        if inspect_clock:
            clock_samples.append(clock_sample)
        if inspect_topics:
            part_topic_summaries.append(topic_summary)
        parts.append({"slotId": slot_id, "targetId": document["targetId"], "sourcePath": path,
                      "sha256": pinned, "size": info.st_size})
    document["parts"] = parts
    if True in clock_samples:
        timebase["clockSampleObserved"] = True
    elif clock_samples and None not in clock_samples and len(clock_samples) == len(document["bagFiles"]):
        timebase["clockSampleObserved"] = False
    if clock_samples and timebase["clockSampleObserved"] is not None:
        timebase["clockSampleEvidence"] = "finalized-bag-index"
    if inspect_topics and part_topic_summaries and all(item is not None for item in part_topic_summaries):
        all_scans_complete = all(item.get("indexScanComplete", True) for item in part_topic_summaries)
        truncation_reasons = sorted({
            item["indexScanTruncatedReason"]
            for item in part_topic_summaries
            if not item.get("indexScanComplete", True) and item.get("indexScanTruncatedReason")
        })
        merged_counts = {}
        merged_first_ns = {}
        for item in part_topic_summaries:
            for topic, count in (item.get("topicCounts") or {}).items():
                merged_counts[topic] = merged_counts.get(topic, 0) + int(count)
            if all_scans_complete:
                for topic, ns_text in (item.get("topicFirstSampleNs") or {}).items():
                    ns_val = int(ns_text)
                    prev = merged_first_ns.get(topic)
                    if prev is None or ns_val < prev:
                        merged_first_ns[topic] = ns_val
        selected_sorted = sorted(set(document.get("topics") or []))
        existing_coverage = document.get("topicCoverage")
        if not isinstance(existing_coverage, dict):
            existing_coverage = (document.get("recordFacts") or {}).get("topicCoverage")
        coverage = copy.deepcopy(existing_coverage) if isinstance(existing_coverage, dict) else {
            "schemaVersion": 1,
            "selectedTopics": selected_sorted,
            "publishedAtArmTopics": [],
            "connectedAtArmTopics": [],
            "unpublishedAtArmTopics": [],
            "safetyCriticalTopics": [],
            "missingSafetyCriticalAtArm": [],
            "topics": {},
        }
        prior_topics = coverage.get("topics") or {}
        critical_fn = globals().get("is_safety_critical_topic")
        updated_topics = {}
        observed_topics = []
        zero_sample_topics = [] if all_scans_complete else None
        unpublished_selected = [] if all_scans_complete else None
        safety_critical = []
        missing_safety = [] if all_scans_complete else None
        for topic in selected_sorted:
            prior = dict(prior_topics.get(topic) or {})
            critical = bool(prior.get("safetyCritical")) if "safetyCritical" in prior else (
                critical_fn(topic) if critical_fn is not None else False
            )
            published_at_arm = prior.get("publishedAtArm")
            observed_count = merged_counts.get(topic, 0)
            if critical:
                safety_critical.append(topic)
            if all_scans_complete:
                sample_count = observed_count
                first_ns = str(merged_first_ns[topic]) if sample_count > 0 and topic in merged_first_ns else None
                if sample_count > 0:
                    observed_topics.append(topic)
                    coverage_status = "observed"
                else:
                    zero_sample_topics.append(topic)
                    if published_at_arm is False:
                        unpublished_selected.append(topic)
                        coverage_status = "selected_but_unpublished"
                    else:
                        coverage_status = "zero_samples"
                if critical and sample_count == 0:
                    missing_safety.append(topic)
                prior.pop("partialObservedSampleCount", None)
            else:
                # Never fabricate measured sampleCount=0 or timestamps when the
                # index scan was truncated by a scan limit or byte budget.
                sample_count = None
                first_ns = None
                coverage_status = "incomplete"
                if observed_count > 0:
                    observed_topics.append(topic)
                    prior["partialObservedSampleCount"] = observed_count
                else:
                    prior.pop("partialObservedSampleCount", None)
            prior.update({
                "selected": True,
                "safetyCritical": critical,
                "sampleCount": sample_count,
                "firstSampleTimeNs": first_ns,
                "coverageStatus": coverage_status,
            })
            updated_topics[topic] = prior
        coverage.update({
            "schemaVersion": 1,
            "evidence": "finalized-bag-index" if all_scans_complete else "finalized-bag-index-incomplete",
            "indexScanComplete": all_scans_complete,
            "indexScanTruncatedReason": "; ".join(truncation_reasons) if truncation_reasons else None,
            "selectedTopics": selected_sorted,
            "safetyCriticalTopics": safety_critical,
            "observedSampleTopics": observed_topics,
            "zeroSampleTopics": zero_sample_topics,
            "unpublishedSelectedTopics": unpublished_selected,
            "missingSafetyCriticalTopics": missing_safety,
            "topics": updated_topics,
        })
        document["topicCoverage"] = coverage
        if isinstance(document.get("recordFacts"), dict):
            document["recordFacts"]["topicCoverage"] = copy.deepcopy(coverage)

def finalize_archive_files(document):
    def issued_bag_name(index, count):
        # One closed volume is the record. A part suffix would imply another volume exists.
        if count == 1 and index == 0:
            return prefix_name + ".bag"
        return prefix_name + "-part" + str(index + 1).zfill(2) + ".bag"
    # Pin this writer's exact closed inodes before any rename. A readable name
    # appearing later cannot become an issued file merely by matching a pattern.
    document["archiveFinalizationState"] = "pending"
    document["bagFiles"] = []
    write_manifest(document)
    segments = document.get("archiveSegments")
    if segments is None:
        segments = []
        for path in recorded_paths():
            name = os.path.basename(path)
            if name.endswith(".bag.active"):
                continue
            match = native_pattern.fullmatch(name)
            if match is None:
                continue
            info = os.lstat(path)
            if not stat.S_ISREG(info.st_mode):
                raise RuntimeError("bag inventory contains an unexpected closed file")
            index = int(match.group(1))
            segments.append({"sourceName": name, "name": "", "index": index, "device": info.st_dev, "inode": info.st_ino, "sizeBytes": info.st_size})
        closed_count = len(segments)
        for segment in segments:
            segment["name"] = issued_bag_name(segment["index"], closed_count)
        document["archiveSegments"] = segments
    document["archiveFinalizationState"] = "pending"
    document["bagFiles"] = []
    write_manifest(document)
    try:
        by_index = {}
        closed_count = len(segments)
        for segment in segments:
            index = segment["index"]
            source_name = prefix_name + "_" + str(index) + ".bag"
            final_name = issued_bag_name(index, closed_count)
            if not isinstance(index, int) or isinstance(index, bool) or index < 0 or segment["sourceName"] != source_name or segment["name"] != final_name or index in by_index:
                raise RuntimeError("bag finalization identity is invalid")
            source = os.path.join(output_directory, source_name)
            destination = os.path.join(output_directory, final_name)
            expected = (segment["device"], segment["inode"], segment["sizeBytes"])
            if os.path.lexists(source):
                info = os.lstat(source)
                if not stat.S_ISREG(info.st_mode) or (info.st_dev, info.st_ino, info.st_size) != expected:
                    raise RuntimeError("closed bag changed before finalization")
                move_closed_without_replacement(source, destination)
            info = os.lstat(destination)
            if not stat.S_ISREG(info.st_mode) or (info.st_dev, info.st_ino, info.st_size) != expected:
                raise RuntimeError("finalized bag identity changed")
            by_index[index] = {"id": "bag." + recording_id + "." + str(index), "name": final_name, "state": "finalized", "sizeBytes": info.st_size}
        # A successful capture needs one verified issued bag. An empty-topic
        # bag still satisfies this because rosbag writes a closed volume; a
        # signal request that issued nothing does not.
        if not by_index:
            raise RuntimeError("no closed bag volume was issued")
        expected_names = {entry["name"] for entry in by_index.values()}
        for path in recorded_paths():
            name = os.path.basename(path)
            info = os.lstat(path)
            if not stat.S_ISREG(info.st_mode):
                raise RuntimeError("bag inventory contains a non-regular file")
            if name.endswith(".bag.active"):
                document["bagFiles"].append({"name": name, "state": "partial", "sizeBytes": info.st_size})
            elif name not in expected_names:
                raise RuntimeError("bag inventory contains an unowned closed file")
        document["bagFiles"].extend(by_index[index] for index in sorted(by_index))
        document["archiveFinalizationState"] = "finalized"
        document.pop("archiveFinalizationError", None)
    except Exception as exc:
        document["status"] = "failed"
        document["archiveFinalizationState"] = "failed"
        document["archiveFinalizationError"] = str(exc)
        inventory_partial_files(document)
        write_manifest(document)
        raise
    publish_parts(document)
    write_manifest(document)

if naming_version == 1:
    if os.path.lexists(manifest_path):
        if not stat.S_ISREG(os.lstat(manifest_path).st_mode):
            raise SystemExit("existing ROS bag manifest is not a regular file")
        with open(manifest_path, "r", encoding="utf-8") as stream:
            existing = json.load(stream)
        if existing.get("recordingId") != recording_id or existing.get("recordNamingVersion") != 1:
            raise SystemExit("existing ROS bag manifest belongs to another record")
        if existing.get("recordingEndedAt") and existing.get("status") in ("stopped", "completed", "failed") and existing.get("archiveFinalizationState") in ("pending", "failed"):
            finalize_archive_files(existing)
            failed = existing.get("status") == "failed" or existing.get("recorderExitCode", 1) != 0
            raise SystemExit(1 if failed else 0)
        raise SystemExit("ROS bag record has already started; existing bytes are retained")
    if recorded_paths():
        raise SystemExit("ROS bag record already contains files; existing bytes are retained")
if free_bytes <= soft_reserve_bytes or needed_bytes > free_bytes - soft_reserve_bytes:
    raise SystemExit(
        "ROS bag capacity preflight failed: insufficient free space after the configured reserve "
        "(freeBytes=%d softReserveBytes=%d requiredBudgetBytes=%d)"
        % (free_bytes, soft_reserve_bytes, needed_bytes)
    )

import xmlrpc.client
from xml.parsers.expat import ExpatError

ARM_WORKER_SECONDS = 35.0
ROS_READY_CALLER = "/xgc_rosbag_ready"


def admit_external_master(uri, deadline):
    # roscpp does not recover a rejected initial registerSubscriber. An
    # external master has no Session owner event, so admit this request once.
    from contextlib import closing
    from http.client import HTTPConnection, HTTPException, HTTPSConnection
    from urllib.parse import urlsplit

    target = urlsplit(uri)
    connect = HTTPSConnection if target.scheme == "https" else HTTPConnection
    try:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("recorder startup budget exhausted")
        with closing(connect(target.hostname, target.port, timeout=remaining)) as connection:
            request = xmlrpc.client.dumps((ROS_READY_CALLER,), methodname="getUri")
            connection.request("POST", target.path or "/RPC2", request, {"Content-Type": "text/xml"})
            response = connection.getresponse()
            if response.status == 200:
                ((code, _message, master_uri),), _method = xmlrpc.client.loads(response.read())
                if code == 1 and isinstance(master_uri, str) and master_uri and time.monotonic() < deadline:
                    return
    except (OSError, HTTPException, xmlrpc.client.Error, ExpatError, TypeError, ValueError):
        pass
    raise SystemExit("ROS master admission failed before native recorder startup: " + uri)


master_uri = os.environ["ROS_MASTER_URI"]
arming_deadline = time.monotonic() + ARM_WORKER_SECONDS
if external_master_admission:
    admit_external_master(master_uri, arming_deadline)

facts = RecordFacts(manifest, output_directory)
facts.start(manifest.get("cameraTopicRoots") or [])
facts.snapshot(manifest)
manifest["recordingStartedAtEvidence"] = "recorder-launch-request"
manifest["firstBagObservedAt"] = None
manifest["firstBagObservedAtEvidence"] = "file-presence-observed-not-first-sample"
manifest["recordingStartedAt"] = utc_now()
manifest["status"] = "recording"
manifest["capacityPreflight"] = {
    "freeBytes": free_bytes,
    "minimumReserveBytes": reserve_bytes,
    "softReserveBytes": soft_reserve_bytes,
    "softReserveHeadroomBytes": SOFT_RESERVE_HEADROOM_BYTES,
    "defaultNonVideoBudgetBytes": default_non_video_budget_bytes,
    "effectiveRequiredBytes": needed_bytes,
    "plannedCapacityBytes": planned_capacity_bytes,
    "estimatedBytes": expected_bytes,
    "splitPolicy": "preserve-all",
    "stopLimitBytes": stop_limit_bytes,
}
write_manifest(manifest)
# Wait on the native recorder itself; the Python CLI can exit on a signal
# before its recorder child has finalized and renamed the bag.
from uuid import uuid4

if manifest.get("runMode") == "simulation":
    executable = os.path.join(root, "lib", "xgc_ros1_tools_adapter", "xgc_ros1_tools_adapter_rosbag_sim_record")
else:
    executable = os.path.join(root, "lib", "rosbag", "record")
recorder_name = "record_" + uuid4().hex
recorder_node = "/" + "/".join(filter(None, os.environ.get("ROS_NAMESPACE", "").split("/") + [recorder_name]))
arguments = [executable, "__name:=" + recorder_name, "--split", "--size=" + str(split_size)]
arguments.append("--min-space=" + str(min_space_gib) + "G")
if os.environ.get("XGC_RECORDER_WORLD_CLOCK"):
    arguments.extend(["--world-receipt-clock", os.environ["XGC_RECORDER_WORLD_CLOCK"]])
if compression != "none":
    arguments.append("--" + compression)
if repeat_latched == "true":
    arguments.append("--repeat-latched")
arguments.extend(["--output-name" if naming_version == 1 else "--output-prefix", output_prefix])
if manifest.get("recordAllTopics", False):
    arguments.append("--all")
    arguments.extend(["--exclude", exclusion_pattern])
else:
    arguments.extend(topics)
child = None
forwarded_signal = None
signal_delivered = False
capacity_state = {
    "limitReached": False,
    "stopReason": None,
    "alertKind": None,
    "probeStatus": "ok",
    "probeError": None,
    "consecutiveProbeFailures": 0,
    "totalProbeFailures": 0,
    "observedFreeBytes": free_bytes,
    "lastCheckedAt": None,
    "latestAlert": None,
}
# The process-tree owner (the Run engine) is the single shutdown budget owner:
# it signals this group and escalates to SIGKILL at its own grace. This adapter
# forwards the signal to its native recorder child and waits for that child, so
# a slow but honest rosbag finalization is never preempted by a private
# deadline, and an escalation stays visible as a failed artifact.
NATIVE_REAP_WAIT_SECONDS = 1.0

def forward(signum, _frame):
    global forwarded_signal, signal_delivered
    forwarded_signal = signum
    if child is not None and child.poll() is None:
        try:
            child.send_signal(signum)
            signal_delivered = True
        except ProcessLookupError:
            pass

signal.signal(signal.SIGINT, forward)
signal.signal(signal.SIGTERM, forward)
exit_code = 1
recorder_ready = threading.Event()
recorder_armed = threading.Event()
stop_arming = threading.Event()
arm_wake = threading.Event()

class StartupTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 0.25
        return connection


def startup_proxy(address):
    return xmlrpc.client.ServerProxy(address, transport=StartupTransport())


# The master supplies the current publication roster and final registration
# proof. Explicit topics must all be registered. Inbound connections are
# required for producers present now. Record-all discovers topics as they appear.
def arm_recorder(master_uri, deadline):
    caller = ROS_READY_CALLER
    selected = set(topics)
    explicit_topics = set() if manifest.get("recordAllTopics") else selected
    expected, uri = None, None
    refresh_publications = 0.0
    delay = 0.1
    local_registrations = set()

    def lookup_child(master):
        code, _message, candidate = master.lookupNode(caller, recorder_node)
        if code != 1:
            return None
        with startup_proxy(candidate) as daemon:
            code, _message, pid = daemon.getPid(caller)
        return candidate if code == 1 and pid == child.pid else None

    def inbound(address):
        with startup_proxy(address) as daemon:
            code, _message, bus = daemon.getBusInfo(caller)
        if code == 1:
            return {row[4] for row in bus if len(row) > 5 and row[2] == "i" and row[5]}
        return None

    def subscriptions(address):
        with startup_proxy(address) as daemon:
            code, _message, registered = daemon.getSubscriptions(caller)
        return {topic for topic, _type in registered} if code == 1 else set()

    def active():
        return not stop_arming.is_set() and forwarded_signal is None and child.poll() is None

    def observe_timebase(master, publishers, registered, connected):
        observed = facts.clock()
        use_sim_time = None
        try:
            code, _message, value = master.getParam(caller, "/use_sim_time")
            if code == 1 and type(value) is bool:
                use_sim_time = value
        except (OSError, xmlrpc.client.Error, ExpatError, TypeError, ValueError):
            pass
        excluded = {item["topic"] for item in manifest.get("excludedTopics", [])}
        return {
            "targetId": manifest["targetId"], "slotId": manifest.get("slotId", ""), "sessionId": manifest["sessionId"],
            "recordingRunId": manifest["runId"], "rosMasterUri": master_uri, "observedAt": observed,
            "useSimTime": use_sim_time,
            "clockPublisherObserved": any(topic == "/clock" and bool(nodes) for topic, nodes in publishers),
            "clockRecorderSubscribed": "/clock" in registered,
            "clockRecorderConnected": None if connected is None else "/clock" in connected,
            "clockCaptureSelected": "/clock" in explicit_topics or
                (manifest.get("recordAllTopics", False) and "/clock" not in excluded),
            "clockSampleObserved": None,
        }

    try:
        with startup_proxy(master_uri) as master:
            while active() and time.monotonic() < deadline:
                try:
                    if uri is None:
                        uri = lookup_child(master)
                    if uri is not None and not explicit_topics.issubset(local_registrations):
                        local_registrations = subscriptions(uri)
                        if explicit_topics.issubset(local_registrations):
                            delay = 0.1
                    if uri is not None and explicit_topics.issubset(local_registrations) and active():
                        now = time.monotonic()
                        if now >= refresh_publications:
                            refresh_publications = now + 1.0
                            code, _message, published = master.getPublishedTopics(caller, "/")
                            if code == 1:
                                expected = selected.intersection(topic for topic, _type in published)
                        if expected is not None:
                            connected = inbound(uri) if expected else None
                            if expected.issubset(connected or ()) and active():
                                code, _message, state = master.getSystemState(caller)
                                if code == 1:
                                    publishers, subscribers, _services = state
                                    expected = selected.intersection(topic for topic, nodes in publishers if nodes)
                                    registered = {topic for topic, nodes in subscribers if recorder_node in nodes}
                                    if (explicit_topics.union(expected).issubset(registered)
                                            and expected.issubset(connected or ())):
                                        if active():
                                            timebase = observe_timebase(master, publishers, registered, connected)
                                            published_names = {topic for topic, nodes in publishers if nodes}
                                            coverage = build_startup_topic_coverage(
                                                selected,
                                                published_names,
                                                registered,
                                                connected,
                                                timebase["observedAt"],
                                            )
                                            facts.record_timebase(timebase)
                                            facts.record_topic_coverage(coverage)
                                            if active():
                                                recorder_armed.set()
                                        break
                except (OSError, xmlrpc.client.Error, ExpatError, ValueError):
                    # The third-party endpoints can be briefly unavailable.
                    # No partial observation can prove readiness.
                    pass
                arm_wake.wait(delay)
                arm_wake.clear()
                delay = min(delay * 2, 1.0)
    finally:
        recorder_ready.set()


def start_recorder_service():
    from xgc2_xrpc import Endpoint, Fault, Host, Runtime, ServiceRef
    service_ref = ServiceRef(manifest["targetId"], "xgc.recording.v1", "1",
                             os.environ["XGC_RECORDER_RUN_ID"], "http.v1",
                             Endpoint("unix", os.environ["XGC_RECORDER_SOCKET"]))
    rpc_runtime = Runtime(blocking_workers=1, max_connections=4, max_calls=4)
    def describe(call, _request):
        query = re.fullmatch(r"(?:wait_ready_ms=(0|[1-9][0-9]*))?", call.query)
        if query is None or int(query.group(1) or "0") > 30000:
            raise Fault("invalid_argument", "wait_ready_ms must be an integer from 0 to 30000")
        wait_ms = int(query.group(1) or "0")
        if wait_ms:
            recorder_ready.wait(min(wait_ms / 1000.0, call.remaining()))
        call.check_cancelled()
        timebase = facts.timebase()
        topic_coverage = facts.topic_coverage()
        cap_snapshot = dict(capacity_state)
        latest_alert = cap_snapshot["latestAlert"]
        return {"service": service_ref.service, "api_version": service_ref.api_version,
                "instance_id": service_ref.instance_id,
                "ready": child is not None and child.poll() is None and forwarded_signal is None and recorder_armed.is_set(),
                "facts": {"capacityStopSignal": True, "slotIds": manifest.get("slotIds", []), "path": output_prefix + ".bag", "recordingId": recording_id, "manifestPath": manifest_path, "parts": manifest.get("parts", []),
                          "figuresDirectory": os.path.join(os.path.dirname(output_directory), "Results", "Figures"),
                          "startedAt": manifest["recordingStartedAt"],
                          "timeSource": manifest["recordingStartedAtEvidence"],
                          "capacityLimitReached": cap_snapshot["limitReached"],
                          "capacityThresholdBytes": soft_reserve_bytes,
                          "capacityProbeStatus": cap_snapshot["probeStatus"],
                          "capacityProbeConsecutiveFailures": cap_snapshot["consecutiveProbeFailures"],
                          **({"capacityStopReason": cap_snapshot["stopReason"]} if cap_snapshot["stopReason"] is not None else {}),
                          **({"capacityAlertKind": cap_snapshot["alertKind"]} if cap_snapshot["alertKind"] is not None else {}),
                          **({"capacityProbeError": cap_snapshot["probeError"]} if cap_snapshot["probeError"] is not None else {}),
                          **({"capacityAlert": copy.deepcopy(latest_alert)} if latest_alert is not None else {}),
                          **({"capacityFreeBytes": cap_snapshot["observedFreeBytes"]} if cap_snapshot["observedFreeBytes"] is not None else {}),
                          **({"observedFreeBytes": cap_snapshot["observedFreeBytes"]} if cap_snapshot["observedFreeBytes"] is not None else {}),
                          **({"timebase": timebase} if timebase is not None else {}),
                          **({"topicCoverage": topic_coverage} if topic_coverage is not None else {})}}
    rpc_host = Host(service_ref.endpoint.address, {("GET", "/v1/describe"): describe},
                    runtime=rpc_runtime, instance_id=service_ref.instance_id,
                    discovery_routes=("/v1/describe",)).start()
    return rpc_runtime, rpc_host
rpc_runtime, rpc_host = start_recorder_service()
arm_thread = None
try:
    child = subprocess.Popen(arguments)
    arm_thread = threading.Thread(target=arm_recorder, args=(master_uri, arming_deadline), daemon=True)
    arm_thread.start()
    if forwarded_signal is not None and not signal_delivered and child.poll() is None:
        child.send_signal(forwarded_signal)
        signal_delivered = True
    next_disk_check = time.monotonic() + LIVE_DISK_GUARD_INTERVAL_SECONDS
    while True:
        changed = facts.snapshot(manifest)
        if forwarded_signal is not None and "stopRequestedAt" not in manifest:
            # The stop is an intent recorded as such; it is not artifact proof.
            manifest["stopRequestedAt"] = utc_now()
            manifest["stopRequestSignal"] = forwarded_signal
            arm_wake.set()
            changed = True
        if manifest["firstBagObservedAt"] is None and recorded_paths():
            manifest["firstBagObservedAt"] = facts.clock()
            arm_wake.set()
            changed = True
        if child.poll() is not None:
            if changed:
                write_manifest(manifest)
            exit_code = child.returncode
            break
        now = time.monotonic()
        if not signal_delivered and now >= next_disk_check:
            next_disk_check = now + LIVE_DISK_GUARD_INTERVAL_SECONDS
            if recorded_bytes() >= stop_limit_bytes:
                capacity_state["limitReached"] = True
                capacity_state["stopReason"] = "stop_limit_bytes"
                manifest["capacityLimitReached"] = True
                manifest["capacityStopReason"] = capacity_state["stopReason"]
                forward(signal.SIGTERM, None)
                if "stopRequestedAt" not in manifest:
                    manifest["stopRequestedAt"] = utc_now()
                    manifest["stopRequestSignal"] = forwarded_signal
                    arm_wake.set()
                changed = True
            if not signal_delivered:
                def _stop_recorder_for_low_space(_event):
                    # Stop ONLY the native rosbag recorder child gracefully so it
                    # closes and renames readable bag volumes; flight control is never signaled.
                    try:
                        write_capacity_notice(manifest)
                    except OSError as exc:
                        print("recorder capacity notice could not be stored (%s)" % type(exc).__name__, file=sys.stderr, flush=True)
                    forward(signal.SIGINT, None)
                    if "stopRequestedAt" not in manifest:
                        manifest["stopRequestedAt"] = utc_now()
                        manifest["stopRequestSignal"] = forwarded_signal
                        arm_wake.set()
                probe_changed, _probe_event = _monitor_disk_space(
                    output_directory,
                    soft_reserve_bytes,
                    capacity_state,
                    manifest,
                    phase="live",
                    host=manifest["targetId"],
                    rec_id=recording_id or "",
                    on_low_space=_stop_recorder_for_low_space,
                    facts_observer=facts,
                )
                if probe_changed:
                    changed = True
        if changed:
            write_manifest(manifest)
            if capacity_state["stopReason"] == "low_free_space" and not capacity_state.get("stopSignalled"):
                # The signal is only a wake-up. Core verifies the scoped producer
                # manifest for the actual capacity and the occurrence timestamp.
                print("XGC_RECORDING_LOW_SPACE_STOPPED", flush=True)
                capacity_state["stopSignalled"] = True
        try:
            exit_code = child.wait(timeout=0.25)
            break
        except subprocess.TimeoutExpired:
            continue
finally:
    stop_arming.set()
    arm_wake.set()
    recorder_ready.set()
    if arm_thread is not None:
        arm_thread.join(timeout=10.0)
    rpc_host.close()
    rpc_runtime.close()
    facts.finish(manifest)
    if child is not None and child.poll() is None:
        # Only an abnormal exit path reaches this: the recorder loop joins the
        # child before it can end. Reap it physically, then keep the failure.
        try:
            child.kill()
        except ProcessLookupError:
            pass
        try:
            child.wait(timeout=NATIVE_REAP_WAIT_SECONDS)
        except subprocess.TimeoutExpired:
            pass
        manifest["status"] = "failed"
        manifest["archiveFinalizationState"] = "pending"
        manifest["archiveFinalizationError"] = "native recorder has not exited; files retained"
        inventory_partial_files(manifest)
        write_manifest(manifest)
        raise RuntimeError("native recorder did not exit; files retained")
    child_succeeded = exit_code == 0
    terminal_free_bytes = None
    try:
        terminal_free_bytes = available_bytes(output_directory)
    except OSError as terminal_probe_exc:
        _monitor_disk_space(
            output_directory,
            soft_reserve_bytes,
            capacity_state,
            manifest,
            phase="terminal",
            host=manifest["targetId"],
            rec_id=recording_id or "",
            disk_usage_fn=lambda _p, e=terminal_probe_exc: (_ for _ in ()).throw(e),
            stop_on_low_space=False,
        )
    if terminal_free_bytes is not None:
        if capacity_state["stopReason"] != "low_free_space":
            capacity_state["observedFreeBytes"] = terminal_free_bytes
        if not child_succeeded and not capacity_state["limitReached"] and terminal_free_bytes <= soft_reserve_bytes:
            _monitor_disk_space(
                output_directory,
                soft_reserve_bytes,
                capacity_state,
                manifest,
                phase="terminal",
                host=manifest["targetId"],
                rec_id=recording_id or "",
                disk_usage_fn=lambda _p, f=terminal_free_bytes: type("_Usage", (), {"free": f})(),
                stop_on_low_space=True,
            )
    manifest["recordingEndedAt"] = utc_now()
    manifest["recorderExitCode"] = exit_code
    manifest["terminationSignal"] = forwarded_signal
    manifest["capacityLimitReached"] = capacity_state["limitReached"]
    manifest["capacityProbeStatus"] = capacity_state["probeStatus"]
    manifest["capacityProbeConsecutiveFailures"] = capacity_state["consecutiveProbeFailures"]
    manifest["capacityProbeTotalFailures"] = capacity_state["totalProbeFailures"]
    if capacity_state["stopReason"] is not None:
        manifest["capacityStopReason"] = capacity_state["stopReason"]
    if capacity_state["alertKind"] is not None:
        manifest["capacityAlertKind"] = capacity_state["alertKind"]
    if capacity_state["probeError"] is not None:
        manifest["capacityProbeError"] = capacity_state["probeError"]
    if capacity_state["latestAlert"] is not None:
        manifest["capacityAlert"] = capacity_state["latestAlert"]
    if capacity_state["observedFreeBytes"] is not None:
        manifest["capacityFreeBytes"] = capacity_state["observedFreeBytes"]
        manifest["capacityObservedFreeBytes"] = capacity_state["observedFreeBytes"]
    if terminal_free_bytes is not None:
        manifest["terminalFreeBytes"] = terminal_free_bytes
    manifest["capacityThresholdBytes"] = soft_reserve_bytes
    manifest["capacitySoftReserveBytes"] = soft_reserve_bytes
    # A requested stop is an intent, not artifact evidence. Only a clean child
    # exit can report stopped/completed; a signal-killed or nonzero child is a
    # failed capture even though the signal was delivered.
    manifest["status"] = ("stopped" if forwarded_signal is not None else "completed") if child_succeeded else "failed"
    if naming_version == 1:
        finalize_archive_files(manifest)
    else:
        bag_files = []
        for path in recorded_paths():
            state = "partial" if path.endswith(".bag.active") else "finalized"
            try:
                info = os.stat(path)
            except OSError as exc:
                bag_files.append({"name": os.path.basename(path), "state": "unreadable", "inspectionError": type(exc).__name__})
                continue
            bag_files.append({"name": os.path.basename(path), "state": state, "sizeBytes": info.st_size})
        manifest["bagFiles"] = bag_files
        if not any(entry["state"] == "finalized" for entry in bag_files):
            manifest["status"] = "failed"
            manifest["archiveFinalizationState"] = "failed"
            manifest["archiveFinalizationError"] = "no closed bag volume was issued"
            write_manifest(manifest)
            raise RuntimeError("no closed bag volume was issued")
        write_manifest(manifest)
    if not child_succeeded:
        raise SystemExit(exit_code if exit_code > 0 else 1)
raise SystemExit(0 if forwarded_signal is not None else exit_code)
