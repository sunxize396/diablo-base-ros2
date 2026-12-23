#!/usr/bin/env python3
"""DIABLO joint wire codec ported from L-SY/diablo_rl_deploy. No device I/O."""
import argparse
import json
import math
from pathlib import Path
import struct

MOTOR_NAMES = ("left_hip", "left_knee", "left_wheel", "right_hip", "right_knee", "right_wheel")
FEEDBACK = struct.Struct("<HHHB3h3h4h18hH")
TORQUE = struct.Struct("<HH6hH")
MODE_HEADER = struct.Struct("<BHBB3sHH")


def crc16(data):
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def encode_torques(torques, frame_count, *, torque_limit):
    """Encode only. torque_limit is a caller-reviewed limit, not a hardware rating."""
    if len(torques) != 6 or not all(math.isfinite(v) for v in torques):
        raise ValueError("six finite torque values required")
    if not math.isfinite(torque_limit) or not 0 < torque_limit <= 50:
        raise ValueError("explicit torque_limit in (0,50] required")
    if not isinstance(frame_count, int) or not 0 <= frame_count <= 65535:
        raise ValueError("frame_count must be uint16")
    # Match the source's float32 multiplication and C++ truncation toward zero.
    encoded = [int(f32(f32(max(-torque_limit, min(torque_limit, v))) * f32(655.34))) for v in torques]
    prefix = struct.pack("<HH6h", 0xBBAA, frame_count, *encoded)
    return prefix + struct.pack("<H", crc16(prefix))


def reference_mode_header():
    """Deterministic zero-initialized version of the source's mode header.

    Source assigns SOF/LEN/VERSION/SESSION/ACK only; remaining bytes were
    uninitialized. This reproduces those assigned fields with others zero.
    It is NOT an independently confirmed firmware handshake. No I/O occurs.
    """
    return MODE_HEADER.pack(0xAC, 10 | (10 << 10), 10 | (1 << 5), 0, b"\0\0\0", 0, 0)


def decode_feedback(packet):
    if len(packet) != FEEDBACK.size or packet[:2] != b"\xAA\xBB":
        raise ValueError("expected 65-byte AA BB feedback frame")
    if crc16(packet[:-2]) != struct.unpack("<H",packet[-2:])[0]:
        raise ValueError("CRC16 mismatch")
    fields = FEEDBACK.unpack(packet)
    q = fields[10:14]  # w,x,y,z
    motor_raw = fields[14:32]
    motors = {}
    for i, name in enumerate(MOTOR_NAMES):
        pos, vel, tau = motor_raw[i*3:i*3+3]
        motors[name] = {"raw_position": pos, "raw_velocity": vel, "raw_torque": tau,
                        "position_reference_rad": pos/5215.03,
                        "velocity_reference_rad_s": vel/655.34,
                        "torque_reference": tau/655.34}
    return {"frame_count": fields[1], "error_bits": fields[2], "capacity_raw": fields[3],
            "gyro_reference": [v/327.67 for v in fields[4:7]],
            "acceleration_reference": [v/1638.5 for v in fields[7:10]],
            "orientation_xyzw": [q[1]/32767.0,q[2]/32767.0,q[3]/32767.0,q[0]/32767.0],
            "motors": motors}


class FeedbackParser:
    """Chunked stream parser; checks header/CRC and resynchronizes on bad bytes."""
    def __init__(self):
        self.buffer = bytearray()
        self.discarded_bytes = 0
        self.crc_rejections = 0

    def feed(self, chunk):
        self.buffer.extend(chunk)
        output = []
        while True:
            start = self.buffer.find(b"\xAA\xBB")
            if start < 0:
                keep = 1 if self.buffer[-1:] == b"\xAA" else 0
                self.discarded_bytes += len(self.buffer)-keep
                self.buffer = self.buffer[-keep:] if keep else bytearray()
                break
            if start:
                self.discarded_bytes += start
                del self.buffer[:start]
            if len(self.buffer) < FEEDBACK.size:
                break
            frame = bytes(self.buffer[:FEEDBACK.size])
            try:
                output.append(decode_feedback(frame))
            except ValueError:
                self.crc_rejections += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            del self.buffer[:FEEDBACK.size]
        return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify-layout-json", type=Path)
    args = parser.parse_args()
    result = {"scope": "OFFLINE codec/layout check only; no serial or actuator access",
              "feedback_size": FEEDBACK.size, "torque_size": TORQUE.size,
              "mode_header_size": MODE_HEADER.size,
              "mode_header_hex": reference_mode_header().hex(),
              "sample_torque_hex": encode_torques([0,.1,-.1,1,-1,26],42,torque_limit=26).hex()}
    if args.verify_layout_json:
        actual = json.loads(args.verify_layout_json.read_text(encoding="utf-8-sig"))
        for key in ("feedback_size","torque_size","mode_header_size","mode_header_hex","sample_torque_hex"):
            if actual[key] != result[key]:
                raise ValueError("C++/Python wire mismatch: {}".format(key))
        result["status"] = "CPP_PYTHON_WIRE_MATCH"
    else:
        result["status"] = "OFFLINE_DESCRIPTION_ONLY"
    print(json.dumps(result,indent=2))


if __name__ == "__main__":
    main()
