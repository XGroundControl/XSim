#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
"""Exercise product discovery and configuration against the built binary."""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

if not __debug__:
    raise RuntimeError("Profile checks require Python assertions")

binary, example = [str(Path(p).resolve()) for p in sys.argv[1:]]
sample = json.loads(Path(example).read_bytes())

def call(*args, doc=None, error=None):
    data = json.dumps(doc) if doc is not None else ""
    proc = subprocess.run([binary, *args], input=data, capture_output=True, text=True, timeout=10)
    if error is not None:
        assert proc.returncode != 0 and error in proc.stderr, (args, proc.returncode, proc.stderr)
        return
    assert proc.returncode == 0, (args, proc.stderr)
    return json.loads(proc.stdout)

def validate(doc, *args, error=None):
    return call("--validate", "--experiment-stdin", *args, doc=doc, error=error)

with tempfile.TemporaryDirectory() as wd:
    os.chdir(wd)
    os.environ.update(ROS_MASTER_URI="http://127.0.0.1:1", ROS_HOME=wd + "/not-created")
    profile = call("--describe")
    assert profile["schema"] == "xsim.capabilities.v1"
    raw = validate(sample)
    assert raw["topology"] == "centralized" and raw["io"] == profile["auto_io"]
    assert raw["stage"] == "configuration" and raw["device_checked"] is False
    assert raw["snapshot_ceiling_hz"] == 200
    assert {r["kind"] for r in raw["plants"]} == {"scout", "mecanum", "fs150"}
    assert raw["plants"][0]["lidar"]["height"] == 32
    for slot in ("air-1", "mecanum-1", "scout-1"):
        one = validate(sample, "--slot", slot, "--io-mode", "none")
        assert one["topology"] == "slot" and len(one["plants"]) == 1 and not one["ros_clock"]
        assert one["plants"][0]["ros"] == {}
    validate(sample, "--slot", "absent", error="not in the frozen roster")
    validate(sample, "--hil", error="requires one explicit slot")
    validate(sample, "--slot", "air-1", "--hil", error="physical slot")
    validate(sample, "--socket", wd + "/bad", error="does not accept runtime")
    validate(sample, "--phase-t0", "-8", error="phase T0")
    validate(sample, "--io-mode", "tcp", error="unsupported")
    changed = copy.deepcopy(sample)
    changed["runMode"] = "hybrid"
    changed["robots"][1]["source"] = "physical"
    hybrid = validate(changed)
    assert [e["kind"] for e in hybrid["plants"]] == ["fs150", "mecanum"]
    validate(changed, "--slot", "scout-1", error="not a simulated robot")
    physical = copy.deepcopy(sample)
    physical.update(runMode="physical", experimentType="onboard", robots=physical["robots"][:1])
    physical["robots"][0].update(source="physical", targetId="agent-01")
    assert validate(physical, "--slot", "air-1", "--hil")["topology"] == "hil"
    for mode in ("shm", "none"):
        parsed = validate(sample, "--io-mode", mode)
        assert not parsed["ros_clock"] and all(not p["ros"] for p in parsed["plants"])
    if profile["ros_compiled"]:
        assert raw["ros_clock"] and raw["io"] == "ros"
        for plant in raw["plants"]:
            assert set(plant["ros"]) == set(profile["ros_groups_by_plant"][plant["kind"]])
        rates = raw["plants"][0]["ros"]
        assert rates["localization"]["interval_on_grid_ms"] == [5, 10]
        assert rates["imu"]["interval_on_grid_ms"] == [10, 10]
        assert rates["imu_raw"]["interval_on_grid_ms"] == [30, 35]
        changed = copy.deepcopy(sample)
        changed["scene"]["parameters"]["telemetryRatesHz"]["imu"] = 400
        clamped = validate(changed, "--io-mode", "hybrid")
        assert clamped["plants"][0]["ros"]["imu"]["ceiling_hz"] == 200 and clamped["warnings"]
    else:
        validate(sample, "--io-mode", "hybrid", error="not compiled")
    for key, value in [("modelStepMs", 0), ("outputPeriodMs", .5), ("commandPollMs", -2),
                       ("modelStepMs", 11), ("telemetryRatesHz", {"imu": 0}),
                       ("telemetryRatesHz", {"imu": 1001}), ("telemetryRatesHz", {"camera": 10})]:
        doc = copy.deepcopy(sample)
        doc["scene"]["parameters"][key] = value
        validate(doc, error="experiment:")
    for backend in ("auto", "cpu", "gpu"):
        doc = copy.deepcopy(sample)
        lidar = doc["robots"][0]["binding"]["simulationSensors"]["simpleLidar"]
        lidar["acceleration"] = backend
        if backend == "gpu" and not profile["compute_compiled"]:
            validate(doc, error="GPU sensing is unavailable")
            continue
        for mode, size in (("raycast",(360,32)), ("depth_frustum",(160,120))):
            lidar.update(mode=mode, hRes=0, vRes=0)
            selected = validate(doc)["plants"][0]["lidar"]
            assert (selected["width"], selected["height"]) == size
            assert selected["min_range_m"] == 0
            lidar.update(hRes=43, vRes=15)
            selected = validate(doc)["plants"][0]["lidar"]
            assert selected["width"] == 43 and selected["height"] == 15
    assert raw["plants"][0]["slot"] == "air-1"
    assert raw["nominal_step_hz"] == 1000
    defaults = copy.deepcopy(sample)
    defaults["scene"]["parameters"] = {}
    defaults["robots"][0]["binding"]["simulationSensors"]["simpleLidar"] = True
    assert validate(defaults) == raw
    changed = copy.deepcopy(sample)
    changed["scene"]["parameters"]["pointCloudBackend"] = "gpu"
    inherited = changed["robots"][0]["binding"]["simulationSensors"]["simpleLidar"]
    if profile["compute_compiled"]:
        assert validate(changed)["plants"][0]["lidar"]["backend"] == "gpu"
        inherited.update(hRes=4096, vRes=4096)
        validate(changed, error="beam count")
        inherited.update(hRes=0, vRes=0, mode="penetrating")
        validate(changed, error="Penetrating")
    else:
        validate(changed, error="GPU sensing is unavailable")
    inherited.update(acceleration="auto", mode="depth_frustum", hFovDeg=89, vFovDeg=44)
    depth = validate(changed)["plants"][0]["lidar"]
    assert depth["backend"] == "cpu" and (depth["horizontal_deg"], depth["vertical_deg"]) == (89, 44)
    for key, bad in (("hFovDeg", 180), ("vFovDeg", 180), ("rateHz", 1e-20)):
        doc = copy.deepcopy(changed)
        doc["robots"][0]["binding"]["simulationSensors"]["simpleLidar"][key] = bad
        validate(doc, error="experiment:")
    doc = copy.deepcopy(sample)
    doc["sceneAsset"] = {"pointCloud": {}}
    delegated = validate(doc)
    assert "lidar" not in delegated["plants"][0] and any("adapter" in w for w in delegated["warnings"])
    doc = copy.deepcopy(sample)
    doc["robots"][0]["namespace"] = doc["robots"][0]["binding"]["namespace"] = "/" + "a" * 32
    validate(doc, "--io-mode", "shm", error="SHM plant name")
    validate(sample, "--measure-ms", "100", error="does not accept runtime")
    validate(sample, "--scene-file", example, error="not a runtime input")
    assert list(Path(wd).iterdir()) == []

    endpoint = wd + "/run.sock"
    command = ["--experiment-stdin", "--run-id", "demo", "--target-id", "demo",
               "--socket", endpoint, "--io-mode", "none",
               "--scene-file", str(Path(example).with_name("scene.json")), "--measure-ms"]
    for bad in ("99", "600001", "500ms", "0"):
        call(*command, bad, doc=sample, error="--measure-ms requires")
    measured = call(*command, "600", doc=sample)
    assert measured["schema"] == "xsim.measurement.v1" and measured["complete"]
    counters = measured["diagnostics"]
    wall = counters["elapsed_wall_ns"] / 1e9
    assert wall >= .6 and counters["steps"] > 0 and counters["output_frames"] > 0
    assert abs(measured["steps_wall_hz"] - counters["steps"] / wall) < 1e-6
    assert abs(measured["output_frames_wall_hz"] - counters["output_frames"] / wall) < 1e-6
    sensor = counters["sensors"][0]
    assert sensor["scans"] > 0 and sensor["published"] == sensor["errors"] == 0
    assert abs(sensor["scans_wall_hz"] - sensor["scans"] / wall) < 1e-6
    assert not Path(endpoint).exists()
    if profile["ros_compiled"]:
        with tempfile.TemporaryDirectory(dir=wd) as home, tempfile.TemporaryDirectory(dir=wd) as logs:
            env = dict(os.environ, ROS_HOME=home, ROS_LOG_DIR=logs, ROS_IP="127.0.0.1")
            env.pop("ROS_HOSTNAME", None)
            ros_command = ["ros" if flag == "none" else flag for flag in command]
            failed = subprocess.run([binary, *ros_command, "300"], env=env, input=json.dumps(sample),
                                    capture_output=True, text=True, timeout=10)
            assert failed.returncode == 1, failed
            unavailable = json.loads(failed.stdout)
            assert unavailable["complete"] and not unavailable["diagnostics"]["publication"]["ros"]["ready"]
            assert not Path(endpoint).exists()
    if not profile["compute_compiled"]:
        doc = copy.deepcopy(sample)
        doc["scene"]["parameters"]["pointCloudBackend"] = "gpu"
        call(*command, "100", doc=doc, error="GPU sensing is unavailable")
        assert not Path(endpoint).exists()
print("XSim product profile passed")
