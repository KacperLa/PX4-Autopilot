"""Exercise the actual Rust binary against an independent MAVLink codec on localhost."""
import os
import tempfile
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
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        self.client = subprocess.Popen(
            ["target/debug/ron-link", "udpin:%s:%d" % self.addr, *args],
            env=dict(os.environ, HOME=home.name), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.addCleanup(self.stop)
        if args[0] in ("save", "compare", "restore"):
            self.assertIn(b"ready", self.client.stderr.readline())
        else:
            self.assertTrue(self.client.stdout.readline().startswith(b"stamp_us"))

    def stop(self):
        self.client.kill()
        self.client.communicate(timeout=2)

    def send(self, message):
        self.sock.sendto(message.pack(self.encoder), self.addr)
        self.encoder.seq += 1

    def status(self, mode=1, stamp=123456, flags=1):
        payload = struct.pack("<4sQQIIBBBB10f", b"RBS1", stamp, 0, 4000, 0,
                              0, 0, mode, flags, *([0.] * 10))
        self.send(self.encoder.tunnel_encode(1, 191, 0, len(payload), payload.ljust(128, b"\0")))

    def response(self):
        msg = self.encoder.decode(bytearray(self.sock.recv(512)))
        self.assertEqual((msg.get_srcSystem(), msg.get_srcComponent()), (1, 191))
        self.assertEqual((msg.target_system, msg.target_component), (1, 1))
        return msg

    def drive(self, stamp=123456, echo=0, result=0, ready=True, side=1):
        payload = bytearray(128)
        struct.pack_into("<4sQQ", payload, 0, b"ROD1", stamp, echo)
        struct.pack_into("<Q", payload, 36, 1 << 35)
        struct.pack_into("<II", payload, 52, 256, 4)
        struct.pack_into("<ff", payload, 96, 23.75, -1.5)
        payload[110:120] = bytes([side, 2, 3, 1, 2, 31, result, 3, 0, 128 if ready else 0])
        self.send(self.encoder.tunnel_encode(1, 191, 0, 120, bytes(payload)))

    def test_drive(self):
        self.start("diagnostics")
        self.drive()
        import select
        self.assertTrue(select.select([self.client.stdout], [], [], 2)[0])
        row = self.client.stdout.readline().decode()
        for label in ["left,3", "23.75,-1.5,NA", "ENCODER_FAILED", "NO_RESPONSE", "UNBALANCED_PHASES"]:
            self.assertIn(label, row)

    def clear(self, armed=False, ready=True):
        self.start("clear-errors", "--both-idle")
        self.send(self.encoder.heartbeat_encode(mav.MAV_TYPE_GROUND_ROVER,
                  mav.MAV_AUTOPILOT_PX4, 128 if armed else 0, 0, mav.MAV_STATE_STANDBY))
        self.drive(stamp=123455, side=0, ready=ready)
        self.drive(ready=ready)

    def test_clear(self):
        self.clear()
        msg = self.response()
        self.assertEqual(msg.payload_length, 14)
        self.assertEqual(struct.unpack("<4sQBB", bytes(msg.payload[:14])), (b"RCL1", 123456, 2, 3))
        self.drive(123457, 123456, 1, False)
        self.drive(123458, 123456, 2, False)
        self.assertEqual(self.client.wait(timeout=2), 0)
        with self.assertRaises(socket.timeout):
            self.sock.recv(512)

    def test_no_armed_clear(self):
        self.clear(armed=True)
        self.assertNotEqual(self.client.wait(timeout=2), 0)
        with self.assertRaises(socket.timeout):
            self.sock.recv(512)

    def test_not_ready(self):
        self.clear(ready=False)
        self.assertNotEqual(self.client.wait(timeout=10), 0)
        with self.assertRaises(socket.timeout):
            self.sock.recv(512)

    def test_clear_unconfirmed(self):
        self.clear()
        self.response()
        self.drive(123457, 123456, 5, False)
        self.assertNotEqual(self.client.wait(timeout=2), 0)

    def test_snapshot(self):
        self.start("snapshot")
        for stamp in [1, 2_000_000, 6_000_000]:
            p = bytearray(128)
            struct.pack_into("<4sQ", p, 0, b"RBT1", stamp)
            p[120] = 5 if stamp < 6_000_000 else 6
            p[122] = 0 if stamp < 6_000_000 else 9
            self.send(self.encoder.tunnel_encode(1, 191, 0, 124, bytes(p)))
        self.assertEqual(self.client.wait(timeout=2), 0)
        rows = self.client.stdout.read().splitlines()
        self.assertEqual(len(rows), 2)
        self.assertIn(b",fault,0,9,", rows[-1])

    def test_motion_preview(self):
        import time
        self.start("preview")
        self.client.stdin.write(b"motion .125 .5 .25 0 2 1\n")
        self.client.stdin.flush()
        time.sleep(.025)
        self.status()
        msg = self.response()
        self.assertEqual(msg.payload_length, 36)
        self.assertEqual(struct.unpack("<4sQ6f", bytes(msg.payload[:36])),
                         (b"RCG3", 123456, .125, .5, .25, 0., 2., 1.))

    def test_profile_save_restore(self):
        import pathlib
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            path = str(pathlib.Path(folder) / "trial")
            for action in ("save", "compare", "restore"):
                self.start(action, path)
                self.send(self.encoder.heartbeat_encode(mav.MAV_TYPE_GROUND_ROVER,
                          mav.MAV_AUTOPILOT_PX4, 0, 0, mav.MAV_STATE_STANDBY))
                for index, value in enumerate([10., 2., .4, 0., 0., .3, 4., 0., .1]):
                    self.status(stamp=1000+index)
                    msg = self.response()
                    self.assertEqual(msg.get_type(), "PARAM_SET" if action == "restore" else "PARAM_REQUEST_READ")
                    if action == "restore":
                        self.assertAlmostEqual(msg.param_value, value)
                    self.send(self.encoder.param_value_encode(msg.param_id.encode(), value,
                              mav.MAV_PARAM_TYPE_REAL32, 9, index))
                self.assertEqual(self.client.wait(timeout=2), 0)
                self.doCleanups()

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
