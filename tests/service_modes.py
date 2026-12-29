#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
"""Measure real local XSim services and their independent consumers on Linux."""

import argparse
from contextlib import contextmanager, ExitStack, redirect_stdout
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import time
import uuid

from private_master import wait_for_master
from world_client import Xsim, until


@contextmanager
def local_ros(root):
    for name in ("ros-home", "ros-log"):
        (root / name).mkdir(mode=0o700)
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    os.environ.update(ROS_MASTER_URI=f"http://127.0.0.1:{port}", ROS_IP="127.0.0.1",
                      ROS_HOSTNAME="127.0.0.1", ROS_NAMESPACE="/",
                      ROS_HOME=str(root / "ros-home"), ROS_LOG_DIR=str(root / "ros-log"))
    with (root / "roscore.log").open("w") as log, redirect_stdout(sys.stderr):
        master = subprocess.Popen(["roscore", "-p", str(port)], stdout=log, stderr=subprocess.STDOUT)
        try:
            wait_for_master(master)
            import rospy
            rospy.init_node("xsim_service_consumer", disable_signals=True)
            try:
                yield rospy
            finally:
                rospy.signal_shutdown("test complete")
        finally:
            master.terminate()
            try:
                master.wait(timeout=10)
            except subprocess.TimeoutExpired:
                master.kill()
                master.wait()


def subscribe(stack, rospy, slots):
    from geometry_msgs.msg import PoseStamped
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, PointCloud2

    topics = {"/uav1/pose": PoseStamped, "/ugv1/pose": PoseStamped,
              "/uav1/mavros/imu/data": Imu, "/uav1/mavros/imu/data_raw": Imu,
              "/uav1/simple_lidar/points": PointCloud2, "/uav1/simple_lidar/beams": PointCloud2}
    if not slots:
        topics.update({"/clock": Clock, "/mecanum1/pose": PoseStamped})
    lock = threading.Lock()
    samples = {key: [] for key in topics}

    def record(message, topic):
        stamp = message.clock if topic == "/clock" else message.header.stamp
        with lock:
            samples[topic].append((time.monotonic(), stamp.to_nsec(), getattr(message, "width", 0)))

    for key, kind in topics.items():
        sub = rospy.Subscriber(key, kind, record, callback_args=key, queue_size=64, tcp_nodelay=True)
        stack.callback(sub.unregister)
    until(lambda: all(samples.values()), "ROS warmup for " + str(list(topics)), seconds=15)
    publishers = dict(rospy.get_published_topics())
    assert ("/clock" in publishers) == (not slots), publishers
    assert bool(rospy.get_param("/use_sim_time", False)) == (not slots)

    def report(start, end):
        result = {}
        with lock:
            for topic, values in samples.items():
                rows = [(stamp, width) for wall, stamp, width in values if start <= wall < end]
                assert len(rows) >= 2 and rows[0][0] > 0, (topic, rows)
                assert all(a[0] < b[0] for a, b in zip(rows, rows[1:])), topic
                result[topic] = {"received": len(rows), "wall_hz": len(rows) / (end - start)}
                if topic.endswith("/beams"):
                    assert all(width == 360 * 32 for _, width in rows), rows
                    result[topic]["beams_per_scan"] = rows[0][1]
                if topic.endswith("/points"):
                    result[topic]["min_points"] = min(width for _, width in rows)
                    assert result[topic]["min_points"] > 0, rows
        return {"wall_seconds": end - start, "topics": result}

    return report


def world(service):
    code, data = service.call("GET", "/v1/world")
    assert code == 200 and data["diagnostics"]["instance_id"] == service.instance, data
    return data


def delta(first, last, overload):
    wall = (last["elapsed_wall_ns"] - first["elapsed_wall_ns"]) / 1e9
    assert wall >= 2, wall
    result = {"wall_seconds": wall, "model_step_ns": last["model_step_ns"],
              "snapshot_period_ns": last["telemetry"]["snapshot_period_ns"],
              "simulation_seconds": (last["simulation_time_ns"] - first["simulation_time_ns"]) / 1e9}
    for key in ("steps", "output_frames", "clock_degradations", "output_misses"):
        result[key] = last[key] - first[key]
    for key in ("steps", "output_frames"):
        assert result[key] > 0, result
        result[key + "_wall_hz"] = result[key] / wall
    if last["sensors"]:
        before, after = first["sensors"][0], last["sensors"][0]
        assert after["backend"] == "cpu" and after["errors"] == 0, after
        sensor = {key: after[key] - before[key] for key in (
            "scans", "cache_hits", "computed_scans", "throttled_samples", "misses", "errors")}
        assert sensor["scans"] == sensor["computed_scans"] + sensor["cache_hits"] > 0, sensor
        sensor.update(requested_hz=after["requested_rate_hz"], scans_wall_hz=sensor["scans"] / wall)
        if overload:
            assert result["snapshot_period_ns"] == 20_000_000 and sensor["requested_hz"] == 100
            # One active scan and one pending sample can cross the window boundary.
            assert sensor["throttled_samples"] > 0 and sensor["scans"] <= result["output_frames"] + 2, sensor
        result["lidar"] = sensor
    return result


def check_collision(service, name):
    command = [service.binary, "--experiment-stdin", "--run-id", "second",
               "--target-id", "second", "--socket", str(service.root / "other.sock"),
               "--io-mode", "shm", "--shm-name", name]
    failed = subprocess.run(command, input=service.world.read_bytes(), capture_output=True, timeout=8)
    assert failed.returncode == 1 and b"shm" in failed.stderr.lower(), failed
    assert service.process.poll() is None and world(service)["mode"] == "running"


def run(args, root, mode, *, slots=False, overload=False, rospy=None):
    doc = json.loads(args.example.read_text())
    root.mkdir(mode=0o700)
    doc["sceneAsset"] = {"sceneFile": str(args.example.resolve().with_name("scene.json"))}
    lidar = doc["robots"][0]["binding"]["simulationSensors"]["simpleLidar"]
    if rospy:
        doc["simulation"]["rosMasterUri"] = os.environ["ROS_MASTER_URI"]
        lidar["publishBeams"] = True
    if overload:
        doc["scene"]["parameters"]["outputPeriodMs"] = 20
        lidar["rateHz"] = 100

    result = {}
    with ExitStack() as stack:
        services, readers = {}, {}
        for slot in (["air-1", "scout-1"] if slots else ["central"]):
            roster = {r["slotId"]: r["namespace"][1:] for r in doc["robots"]
                      if not slots or r["slotId"] == slot}
            options = ["--io-mode", mode]
            if slots:
                options += ["--slot", slot]
            if mode in ("shm", "hybrid"):
                name = "xsim_" + uuid.uuid4().hex
                options += ["--shm-name", name]
                readers[slot] = [args.reader, name, *roster.values()]
            service = Xsim(args.xsim, root / slot, doc, ros=bool(rospy))
            stack.callback(service.kill)
            description = service.start(extra_args=options)
            stack.callback(service.stop)
            services[slot] = service
            if slot in readers:
                assert description["facts"]["shm"]["shm_name"] == "/" + name
            until(lambda: world(service)["steps"] > 20, "simulation startup")
            initial = world(service)
            assert {e["ref"]["id"] for e in initial["entities"]} == set(roster), initial
            assert len(initial["diagnostics"]["sensors"]) == int("air-1" in roster)
            if mode == "none":
                assert initial["diagnostics"]["publication"] == {}
                assert "ros" not in description["facts"] and "shm" not in description["facts"]
            if mode == "shm" and not slots:
                check_collision(service, name)
                result["shm_collision_rejected"] = True

        if slots:
            a, b = services.values()
            assert a.instance != b.instance and a.process.pid != b.process.pid
            a.operation("POST", "/v1/world/pause")
            held, free = world(a)["steps"], world(b)["steps"]
            until(lambda: world(b)["steps"] > free, "other slot advancing")
            assert world(a)["steps"] == held
            a.operation("POST", "/v1/world/resume")
            until(lambda: world(a)["steps"] > held, "slot resume")
            result["independent_pause"] = True

        if rospy:
            received = subscribe(stack, rospy, slots)
        before = {k: world(s)["diagnostics"] for k, s in services.items()}
        consumers = {k: stack.enter_context(subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True))
                     for k, cmd in readers.items()}
        start = time.monotonic()
        time.sleep(2.1)
        end = time.monotonic()
        result["servers"] = {k: delta(before[k], world(s)["diagnostics"], overload)
                             for k, s in services.items()}
        if rospy:
            result["ros"] = received(start, end)
        for key, child in consumers.items():
            output, _ = child.communicate(timeout=5)
            assert child.returncode == 0, (key, child.returncode)
            result.setdefault("shm", {})[key] = json.loads(output)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xsim", required=True)
    parser.add_argument("--reader", required=True)
    parser.add_argument("--example", type=Path, default=Path(__file__).parent.parent / "config/example.json")
    parser.add_argument("--ros", action="store_true", help="also start a loopback ROS 1 master")
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    if not __debug__:
        parser.error("checks require Python assertions")
    # Do not inherit an operator's ROS graph in native mode.
    os.environ.update(ROS_MASTER_URI="http://127.0.0.1:1")
    for key in ("DISPLAY", "ROS_HOME", "ROS_LOG_DIR"):
        os.environ.pop(key, None)
    with tempfile.TemporaryDirectory(prefix="xsim-services-") as directory:
        root = Path(directory)
        report = {
            "headless": run(args, root / "none", "none"),
            "headless_overload": run(args, root / "overload", "none", overload=True),
            "central_shm": run(args, root / "shm", "shm"),
            "slot_shm": run(args, root / "slots", "shm", slots=True),
        }
        if args.ros:
            with local_ros(root) as rospy:
                # Exercise wall-time slots before central XSim sets /use_sim_time.
                report["slot_hybrid"] = run(args, root / "hybrid", "hybrid", slots=True, rospy=rospy)
                report["central_ros"] = run(args, root / "ros", "ros", rospy=rospy)
    if args.report:
        args.report.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(json.dumps(report, sort_keys=True))


if __name__ == "__main__":
    main()
