"""Exercise the actual Rust binary against an independent MAVLink codec on localhost."""
import socket
import struct
import subprocess
import unittest
from pymavlink.dialects.v20 import common as mav


class Simulation(unittest.TestCase):
    def start(self, *args):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.sock.close)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(1)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tmp:
            tmp.bind(("127.0.0.1", 0))
            self.addr = tmp.getsockname()
        self.encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1)
        self.client = subprocess.Popen(
            ["target/debug/ron-link", "udpin:%s:%d" % self.addr, *args],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.addCleanup(self.stop)
        self.assertTrue(self.client.stdout.readline().startswith(b"stamp_us"))

    def stop(self):
        self.client.kill()
        self.client.communicate(timeout=2)

    def send(self, message):
        self.sock.sendto(message.pack(self.encoder), self.addr)
        self.encoder.seq += 1

    def status(self, mode=1):
        payload = struct.pack("<4sQQIIBBBB10f", b"RBS1", 123456, 0, 4000, 0,
                              0, 0, mode, 1, *([0.] * 10))
        self.send(self.encoder.tunnel_encode(1, 191, 0, len(payload), payload.ljust(128, b"\0")))

    def response(self):
        msg = self.encoder.decode(bytearray(self.sock.recv(512)))
        self.assertEqual((msg.get_srcSystem(), msg.get_srcComponent()), (1, 191))
        self.assertEqual((msg.target_system, msg.target_component), (1, 1))
        return msg

    def test_preview(self):
        self.start("preview")
        self.client.stdin.write(b"links 3 0 0.5 0 0.5;1 0 0.5 0.25 0.5\n")
        self.client.stdin.close()
        self.client.stdin = None
        import time
        time.sleep(.025)
        self.status()
        msg = self.response()
        self.assertEqual((msg.get_type(), msg.payload_length), ("TUNNEL", 20))
        self.assertEqual(struct.unpack("<4sQff", bytes(msg.payload[:20])),
                         (b"RCG1", 123456, .0625, .5))

    def test_wrong_mode(self):
        self.start("preview")
        self.status(2)
        self.assertNotEqual(self.client.wait(timeout=2), 0)

    def tune(self, armed=False):
        self.start("set", "ODRV_BAL_KP", "12.5")
        self.send(self.encoder.heartbeat_encode(mav.MAV_TYPE_GROUND_ROVER,
                  mav.MAV_AUTOPILOT_PX4, 128 if armed else 0, 0, mav.MAV_STATE_STANDBY))
        self.status()
        if not armed:
            msg = self.response()
            self.assertEqual((msg.get_type(), msg.param_id, msg.param_value),
                             ("PARAM_SET", "ODRV_BAL_KP", 12.5))

    def test_armed(self):
        self.tune(True)
        self.assertNotEqual(self.client.wait(timeout=2), 0)
        with self.assertRaises(socket.timeout):
            self.sock.recv(512)

    def test_readback(self):
        self.tune()
        self.send(self.encoder.param_value_encode(b"ODRV_BAL_KP", 12.5, mav.MAV_PARAM_TYPE_REAL32, 1, 0))
        self.assertEqual(self.client.wait(timeout=2), 0)

    def test_mismatch(self):
        self.tune()
        self.send(self.encoder.param_value_encode(b"ODRV_BAL_KP", 7., mav.MAV_PARAM_TYPE_REAL32, 1, 0))
        self.assertNotEqual(self.client.wait(timeout=2), 0)


if __name__ == "__main__":
    unittest.main()
