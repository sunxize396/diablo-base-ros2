#!/usr/bin/env python3
"""Collect ROS2 DIABLO feedback; no serial access and no actuator/policy publisher."""
import argparse
import array
import json
import math
import os
import statistics
import sys
import time


def safe_value(value):
    if hasattr(value, "get_fields_and_field_types"):
        return {key: safe_value(getattr(value, key)) for key in value.get_fields_and_field_types()}
    if isinstance(value, (list, tuple, array.array)):
        return [safe_value(item) for item in value]
    if hasattr(value, "tolist"):
        return safe_value(value.tolist())
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    return value


def count_nonfinite(value):
    if hasattr(value, "get_fields_and_field_types"):
        return sum(count_nonfinite(getattr(value, key)) for key in value.get_fields_and_field_types())
    if isinstance(value, (list, tuple, array.array)):
        return sum(count_nonfinite(item) for item in value)
    if hasattr(value, "tolist"):
        return count_nonfinite(value.tolist())
    return int(isinstance(value, float) and not math.isfinite(value))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--imu-topic", default="/diablo/sensor/Imu")
    parser.add_argument("--motors-topic", default="/diablo/sensor/Motors")
    parser.add_argument("--status-topic", default="/diablo/sensor/Body_state")
    parser.add_argument("--posture", default="not recorded", help="describe current posture; this does not command motion")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 60:
        parser.error("--seconds must be between 1 and 60")
    topics = {"imu": args.imu_topic, "motors": args.motors_topic, "status": args.status_topic}
    report = {
        "probe": "diablo_ros2_state_probe_20261024", "posture_user_note": args.posture,
        "scope": "ROS feedback subscriptions only; no serial/actuator/policy commands",
        "ros_domain_id_env": os.environ.get("ROS_DOMAIN_ID", "unset"),
        "status": "FAILED", "topics": {},
        "limitations": [
            "Receive rate is not hardware sampling rate.",
            "Header age measures publisher timestamp age, not original MCU sample age.",
            "Motor sign/zero/kinematic mapping and IMU axes are not validated by this probe.",
        ],
    }
    node = None
    ros_started = False
    records = {}
    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        from motion_msgs.msg import LegMotors, RobotStatus

        rclpy.init(args=[])
        ros_started = True
        node = rclpy.create_node("diablo_rl_state_probe")
        classes = {"imu": Imu, "motors": LegMotors, "status": RobotStatus}
        subscriptions = []

        def callback_for(key):
            def receive(msg):
                item = records[key]
                now = time.monotonic()
                if item["last_received"] is not None:
                    item["gaps_ms"].append((now - item["last_received"]) * 1000.0)
                if item["first_received"] is None:
                    item["first_received"] = now
                    item["first_message"] = safe_value(msg)
                item["last_received"] = now
                item["last_message"] = safe_value(msg)
                item["messages"] += 1
                item["nonfinite_values"] += count_nonfinite(msg)
                stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
                if stamp == 0:
                    item["zero_stamps"] += 1
                else:
                    if item["last_stamp"] is not None:
                        if stamp == item["last_stamp"]:
                            item["duplicate_stamps"] += 1
                        elif stamp < item["last_stamp"]:
                            item["backwards_stamps"] += 1
                    item["header_age_ms"].append((node.get_clock().now().nanoseconds - stamp) / 1000000.0)
                    item["last_stamp"] = stamp
                if key == "imu":
                    q = msg.orientation
                    components = (q.x, q.y, q.z, q.w)
                    norm = math.sqrt(sum(v * v for v in components))
                    if math.isfinite(norm):
                        item["quat_norms"].append(norm)
                    else:
                        item["invalid_quat_norms"] += 1
            return receive

        for key, topic in topics.items():
            records[key] = {
                "messages": 0, "first_received": None, "last_received": None,
                "gaps_ms": [], "last_stamp": None, "header_age_ms": [],
                "zero_stamps": 0, "duplicate_stamps": 0, "backwards_stamps": 0,
                "nonfinite_values": 0, "quat_norms": [], "invalid_quat_norms": 0,
            }
            subscriptions.append(node.create_subscription(classes[key], topic, callback_for(key), qos_profile_sensor_data))
        print("Collecting existing ROS feedback for {} seconds; keep the current working SDK node running.".format(args.seconds), file=sys.stderr, flush=True)
        started = time.monotonic()
        try:
            while rclpy.ok() and time.monotonic() - started < args.seconds:
                rclpy.spin_once(node, timeout_sec=0.1)
        except KeyboardInterrupt:
            report["interrupted"] = True
        report["elapsed_seconds"] = time.monotonic() - started
        for key, item in records.items():
            gaps = item["gaps_ms"]
            ages = item["header_age_ms"]
            result = {
                "topic": topics[key], "messages": item["messages"],
                "publishers_visible_at_end": node.count_publishers(topics[key]),
                "receive_hz": 1000.0 / statistics.mean(gaps) if gaps and sum(gaps) > 0 else None,
                "max_receive_gap_ms": max(gaps) if gaps else None,
                "zero_stamps": item["zero_stamps"], "duplicate_stamps": item["duplicate_stamps"],
                "backwards_stamps": item["backwards_stamps"], "nonfinite_values": item["nonfinite_values"],
                "header_age_ms_mean": statistics.mean(ages) if ages else None,
                "header_age_ms_max": max(ages) if ages else None,
                "first_message": item.get("first_message"), "last_message": item.get("last_message"),
            }
            if key == "imu":
                norms = item["quat_norms"]
                result["quaternion_norm_range"] = [min(norms), max(norms)] if norms else None
                result["invalid_quaternion_norms"] = item["invalid_quat_norms"]
            report["topics"][key] = result
        report["status"] = "DATA_RECEIVED_REVIEW_REQUIRED" if all(records[key]["messages"] >= 2 for key in ("imu", "motors")) else "MISSING_FEEDBACK"
    except Exception as exc:
        report["error"] = "{}: {}".format(type(exc).__name__, exc)
    finally:
        if node is not None:
            node.destroy_node()
        if ros_started:
            if rclpy.ok():
                rclpy.shutdown()
    print(json.dumps(report, indent=2, ensure_ascii=True, allow_nan=False))
    return 0 if report["status"] == "DATA_RECEIVED_REVIEW_REQUIRED" else 2


if __name__ == "__main__":
    sys.exit(main())
