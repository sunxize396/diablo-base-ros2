#!/usr/bin/env python3
"""ROS2 DIABLO TorchScript shadow inference. No actuator publisher or serial access."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import time

LEGS = ("left_hip", "left_knee", "right_hip", "right_knee")
MOTORS = ("left_hip", "left_knee", "left_wheel", "right_hip", "right_knee", "right_wheel")
# Reference phases equivalent modulo 2pi to DiabloHW.h; NOT machine calibration.
REFERENCE_ZEROS = (1.12, 2.8, 1.12, 2.8)
VELOCITY_SIGNS = (-1.0, -1.0, 1.0, -1.0, -1.0, 1.0)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def observation(imu, motors, previous_actions, height):
    q = imu["orientation"]
    x, y, z, w = (float(q[k]) for k in ("x", "y", "z", "w"))
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or not 0.9 <= norm <= 1.1:
        raise ValueError("quaternion norm outside [0.9,1.1]")
    x, y, z, w = (v / norm for v in (x, y, z, w))
    gravity = [2*(w*y-x*z), -2*(w*x+y*z), -1+2*(x*x+y*y)]
    gyro = [float(imu["angular_velocity"][k]) for k in ("x", "y", "z")]
    # Four model leg coordinates, then six joint velocities, in reference order.
    positions = [wrap(-(float(motors[name+"_pos"]) - zero)) for name, zero in zip(LEGS, REFERENCE_ZEROS)]
    velocities = [float(motors[name+"_vel"]) * sign for name, sign in zip(MOTORS, VELOCITY_SIGNS)]
    values = ([v*0.25 for v in gyro] + gravity + [0.0, 0.0, height*5.0]
              + positions + [v*0.05 for v in velocities] + list(previous_actions))
    if len(values) != 25 or not all(math.isfinite(v) for v in values):
        raise ValueError("invalid observation dimensions or nonfinite values")
    return [max(-100.0, min(100.0, v)) for v in values], {
        "quaternion_norm": norm, "projected_gravity": gravity,
        "reference_leg_positions_rad": positions, "reference_joint_velocities_rad_s": velocities,
    }


def description():
    return {
        "mapping_verified": False,
        "mapping_source": "L-SY/diablo_rl_deploy DiabloHW.h reference, modulo-2pi leg phases",
        "leg_order": list(LEGS), "motor_order": list(MOTORS),
        "reference_leg_zero_phases_rad": list(REFERENCE_ZEROS),
        "leg_signs": [-1, -1, -1, -1], "velocity_signs": list(VELOCITY_SIGNS),
        "limitations": [
            "Reference signs/zeros and IMU axes/gyro units require physical calibration.",
            "Previous actions are shadow predictions, not actions applied by the stock controller.",
            "Repeated/stale feedback and actual callback timing differ from simulation.",
            "Header time is publication time, not MCU acquisition time.",
            "Scaled outputs are reference position/velocity targets, not torques; nothing is transmitted.",
        ],
    }


def summary(values):
    if not values:
        return None
    ordered = sorted(values)
    return {"mean": statistics.mean(values), "p99": ordered[max(0, math.ceil(len(values)*0.99)-1)], "max": max(values)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--inspect-state", type=Path, help="offline candidate observation only; no Torch/ROS imports")
    parser.add_argument("--allow-reference-mapping", action="store_true", help="allow uncalibrated mapping for shadow diagnostics only")
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--height", type=float, default=0.30, help="synthetic policy target in meters; does not change robot height")
    parser.add_argument("--runtime", choices=("original", "optimized"), default="original",
                        help="optimized uses freeze + optimize_for_inference in memory, with inference_mode")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 60:
        parser.error("--seconds must be between 1 and 60")
    if not math.isfinite(args.height) or not 0.14 <= args.height <= 0.35:
        parser.error("reference height must be in [0.14,0.35]")
    report = {"probe": "diablo_ros2_shadow_20261024", "scope": "SHADOW ONLY; no command publishers/serial",
              "status": "ERROR", "reference": description(), "commands": [0.0, 0.0, args.height],
              "runtime": args.runtime, "runtime_revision": "20261024-optimized-v1"}
    if args.inspect_state:
        saved = json.loads(args.inspect_state.read_text(encoding="utf-8-sig"))
        report["offline_candidates"] = {}
        for label in ("first_message", "last_message"):
            obs, metadata = observation(saved["topics"]["imu"][label], saved["topics"]["motors"][label], [0.0]*6, args.height)
            report["offline_candidates"][label] = {"obs_25": obs, **metadata}
        report["status"] = "CANDIDATE_OBSERVATION_ONLY"
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0
    if not args.model or not args.allow_reference_mapping:
        parser.error("--model and --allow-reference-mapping are required for this diagnostic shadow run")
    if not args.model.is_file():
        parser.error("--model must point to an existing regular TorchScript file")

    node = None
    ros_started = False
    stats = {"received": Counter(), "skips": Counter(), "forward_ms": [], "callback_work_ms": [],
             "valid_tick_times": [], "max_feedback_age_ms": 0.0, "max_pair_receipt_skew_ms": 0.0,
             "history_resets": 0, "reused_feedback_ticks": 0}
    try:
        import torch
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        from motion_msgs.msg import LegMotors, RobotStatus

        report["model_sha256"] = hashlib.sha256(args.model.read_bytes()).hexdigest()
        report["torch"] = str(torch.__version__)
        torch.set_num_threads(1)
        torch.set_num_interop_threads(1)
        model = torch.jit.load(str(args.model), map_location="cpu").eval()
        if args.runtime == "optimized":
            # Same in-memory path that passed the user's ARM64 numeric benchmark.
            # Fail visibly if unavailable; do not silently revert to the slower path.
            model = torch.jit.optimize_for_inference(torch.jit.freeze(model))
        inference_context = torch.inference_mode if args.runtime == "optimized" else torch.no_grad

        def check(output):
            if not isinstance(output, (tuple, list)) or len(output) != 2:
                raise ValueError("expected (actions,latent)")
            for value, shape in zip(output, ((1, 6), (1, 4))):
                if not isinstance(value, torch.Tensor) or tuple(value.shape) != shape or not torch.isfinite(value).all().item():
                    raise ValueError("invalid policy output shape or nonfinite values")
        with inference_context():
            for _ in range(30):
                check(model(torch.zeros((1,25)), torch.zeros((1,125))))

        rclpy.init(args=[])
        ros_started = True
        node = rclpy.create_node("diablo_rl_shadow")
        latest = {}
        previous = [0.0]*6
        history = None
        last_used_counts = None
        last_valid_tick = None

        def receive(key, msg):
            stats["received"][key] += 1
            stamp = msg.header.stamp.sec*1000000000 + msg.header.stamp.nanosec
            stamp_ok = stamp > 0 and (key not in latest or stamp >= latest[key]["stamp"])
            if key == "imu":
                data = {"orientation": {k: getattr(msg.orientation,k) for k in ("x","y","z","w")},
                        "angular_velocity": {k: getattr(msg.angular_velocity,k) for k in ("x","y","z")},
                        "orientation_covariance": list(msg.orientation_covariance)}
            elif key == "motors":
                data = {name+suffix: getattr(msg,name+suffix) for name in MOTORS for suffix in ("_pos","_vel")}
            else:
                data = {k: getattr(msg,k) for k in ("ctrl_mode_msg","robot_mode_msg","error_msg","warning_msg")}
            latest[key] = {"time": time.monotonic(), "stamp": stamp, "stamp_ok": stamp_ok,
                           "frame": msg.header.frame_id, "data": data}

        subscriptions = [
            node.create_subscription(Imu, "/diablo/sensor/Imu", lambda msg: receive("imu",msg), qos_profile_sensor_data),
            node.create_subscription(LegMotors, "/diablo/sensor/Motors", lambda msg: receive("motors",msg), qos_profile_sensor_data),
            node.create_subscription(RobotStatus, "/diablo/sensor/Body_state", lambda msg: receive("status",msg), qos_profile_sensor_data),
        ]

        def skip(reason):
            nonlocal history, previous, last_valid_tick
            stats["skips"][reason] += 1
            if history is not None:
                stats["history_resets"] += 1
            history = None
            previous = [0.0]*6
            last_valid_tick = None

        def tick():
            nonlocal history, previous, last_used_counts, last_valid_tick
            began = time.monotonic()
            if any(k not in latest for k in ("imu","motors","status")):
                skip("waiting_for_feedback")
                return
            if any(not latest[k]["stamp_ok"] for k in latest):
                skip("invalid_timestamp")
                return
            ages = [(began-latest[k]["time"])*1000 for k in ("imu","motors")]
            if max(ages) > 100 or began-latest["status"]["time"] > 0.5:
                skip("stale_feedback")
                return
            skew = abs(latest["imu"]["time"]-latest["motors"]["time"])*1000
            if skew > 50:
                skip("receipt_skew_over_50ms")
                return
            status = latest["status"]["data"]
            if status["error_msg"] or status["warning_msg"] or status["robot_mode_msg"] not in (2,3):
                skip("robot_status_requires_review")
                return
            if (not latest["imu"]["frame"] or latest["imu"]["frame"] != latest["motors"]["frame"]
                    or latest["imu"]["data"]["orientation_covariance"][0] == -1):
                skip("frame_or_orientation_unavailable")
                return
            if last_valid_tick is not None and began-last_valid_tick > 0.05:
                skip("policy_gap_over_50ms")
            try:
                values, metadata = observation(latest["imu"]["data"], latest["motors"]["data"], previous, args.height)
            except ValueError:
                skip("invalid_observation")
                return
            current = torch.tensor([values], dtype=torch.float32)
            history = current.repeat(1,5) if history is None else torch.cat((history[:,25:],current),dim=1)
            forward_start = time.perf_counter()
            with inference_context():
                output = model(current,history)
            forward_ms = (time.perf_counter()-forward_start)*1000
            check(output)
            stats["forward_ms"].append(forward_ms)
            previous = output[0][0].tolist()
            scaled = [v*s for v,s in zip(previous,(0.5,0.5,10.0,0.5,0.5,10.0))]
            used_counts = (stats["received"]["imu"],stats["received"]["motors"])
            if used_counts == last_used_counts:
                stats["reused_feedback_ticks"] += 1
            last_used_counts = used_counts
            last_valid_tick = began
            sample = {"status_feedback": status, "candidate_obs_25": values, **metadata,
                      "raw_actions": previous, "scaled_reference_targets": scaled,
                      "latent": output[1][0].tolist(), "feedback_age_ms": ages, "receipt_skew_ms": skew}
            if "first_prediction" not in report:
                report["first_prediction"] = sample
            report["last_prediction"] = sample
            stats["max_feedback_age_ms"] = max(stats["max_feedback_age_ms"],max(ages))
            stats["max_pair_receipt_skew_ms"] = max(stats["max_pair_receipt_skew_ms"],skew)
            stats["valid_tick_times"].append(began)
            stats["callback_work_ms"].append((time.monotonic()-began)*1000)

        timer = node.create_timer(0.01,tick)
        print("SHADOW ONLY: runtime={}; reference mapping is uncalibrated; policy outputs are not applied. Collecting {} s.".format(args.runtime,args.seconds),file=sys.stderr,flush=True)
        started = time.monotonic()
        try:
            while rclpy.ok() and time.monotonic()-started < args.seconds:
                rclpy.spin_once(node, timeout_sec=0.02)
        except KeyboardInterrupt:
            report["interrupted"] = True
        report["elapsed_seconds"] = time.monotonic()-started
        report["status"] = "SHADOW_RUN_REQUIRES_CALIBRATION" if stats["forward_ms"] else "NO_VALID_OBSERVATIONS"
    except Exception as exc:
        report["error"] = "{}: {}".format(type(exc).__name__,exc)
    finally:
        times = stats["valid_tick_times"]
        report["requested_policy_hz"] = 100
        report["valid_predictions"] = len(stats["forward_ms"])
        report["effective_valid_prediction_hz"] = (len(times)-1)/(times[-1]-times[0]) if len(times)>1 else None
        intervals = [(b-a)*1000 for a,b in zip(times,times[1:])]
        report["valid_interval_ms"] = summary(intervals)
        report["valid_interval_counts"] = {"over_15ms": sum(v>15 for v in intervals),
                                            "over_20ms": sum(v>20 for v in intervals),
                                            "over_50ms": sum(v>50 for v in intervals)}
        report["forward_only_ms"] = summary(stats["forward_ms"])
        report["callback_work_ms_excludes_executor_wait"] = summary(stats["callback_work_ms"])
        for key in ("received","skips","history_resets","reused_feedback_ticks","max_feedback_age_ms","max_pair_receipt_skew_ms"):
            report[key] = stats[key]
        if node is not None:
            node.destroy_node()
        if ros_started and rclpy.ok():
            rclpy.shutdown()
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if report["status"] == "SHADOW_RUN_REQUIRES_CALIBRATION" else 2


if __name__ == "__main__":
    sys.exit(main())
