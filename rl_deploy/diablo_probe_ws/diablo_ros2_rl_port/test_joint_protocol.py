import struct
import unittest
import joint_protocol as protocol


def feedback(seq=42):
    # Valid independent fixture: identity quaternion and six zero motor states.
    prefix = struct.pack("<HHHB3h3h4h18h",0xBBAA,seq,0,80,0,0,0,0,0,16384,32767,0,0,0,*([0]*18))
    return prefix + struct.pack("<H",protocol.crc16(prefix))


class JointProtocolTests(unittest.TestCase):
    def test_known_crc_and_torque_frame(self):
        self.assertEqual(protocol.crc16(b"123456789"),0xBB3D)
        self.assertEqual(protocol.encode_torques([0,.1,-.1,1,-1,26],42,torque_limit=26).hex(),
                         "aabb2a0000004100bfff8f0271fd8e4230ce")

    def test_limits_and_nonfinite_rejection(self):
        frame = protocol.encode_torques([100,-100,0,0,0,0],0,torque_limit=26)
        fields = protocol.TORQUE.unpack(frame)
        self.assertEqual(fields[2:4],(17038,-17038))
        with self.assertRaises(ValueError):
            protocol.encode_torques([float("nan")]*6,0,torque_limit=26)
        with self.assertRaises(ValueError):
            protocol.encode_torques([0]*6,0,torque_limit=51)

    def test_stream_chunking_and_crc_recovery(self):
        good = feedback(65535)
        broken = bytearray(good)
        broken[6] ^= 1
        stream = b"garbage" + bytes(broken) + good + feedback(0)
        parser = protocol.FeedbackParser()
        decoded = []
        for i in range(0,len(stream),7):
            decoded.extend(parser.feed(stream[i:i+7]))
        self.assertEqual([p["frame_count"] for p in decoded],[65535,0])
        self.assertEqual(decoded[0]["orientation_xyzw"],[0,0,0,1])
        self.assertGreaterEqual(parser.crc_rejections,1)
        self.assertLess(len(parser.buffer),protocol.FEEDBACK.size)

    def test_mode_header_zeroed_layout(self):
        self.assertEqual(protocol.reference_mode_header().hex(),"ac0a282a0000000000000000")
        self.assertEqual((protocol.FEEDBACK.size,protocol.TORQUE.size,protocol.MODE_HEADER.size),(65,18,12))


if __name__ == "__main__":
    unittest.main()
