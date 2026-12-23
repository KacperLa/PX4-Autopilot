"""Exercise the real ron-link binary over an isolated pseudo-terminal."""
import os
import pathlib
import pty
import select
import struct
import subprocess
import tempfile
import time

from pymavlink.dialects.v20 import common as mav


def check(result):
    master, slave = pty.openpty()
    with tempfile.TemporaryDirectory() as home, os.fdopen(master, 'r+b', buffering=0) as port:
        tx = mav.MAVLink(port, srcSystem=1, srcComponent=1)
        proc = subprocess.Popen(
            ['target/debug/ron-link', 'serial:' + os.ttyname(slave) + ':2000000',
             'clear-errors', '--both-idle'], env=dict(os.environ, HOME=home),
            stdout=subprocess.PIPE, stderr=subprocess.PIPE)

        def report(side, stamp, echo=0, code=0):
            data = bytearray(128)
            struct.pack_into('<4sQQ', data, 0, b'ROD1', stamp, echo)
            data[110:120] = bytes([side, 0, 1, 1, 0, 8, code, 3,
                                   0 if code == 2 else 3, 0 if code == 2 else 131])
            tx.tunnel_send(1, 191, 0, 120, data)

        try:
            time.sleep(.25)
            tx.heartbeat_send(10, 12, 0, 0, 3)
            report(0, 500000)
            assert not select.select([master], [], [], .1)[0]
            report(1, 700000)
            assert select.select([master], [], [], 1)[0], proc.poll()
            messages = tx.parse_buffer(os.read(master, 512))
            assert len(messages) == 1 and messages[0].get_type() == 'TUNNEL'
            assert bytes(messages[0].payload[:14]) == struct.pack('<4sQBB', b'RCL1', 700000, 0, 1)
            files = list(pathlib.Path(home).rglob('*.csv'))
            assert len(files) == 1 and len(files[0].read_text().splitlines()) == 3
            report(0, 900000, 700000, 1)
            report(1, 1100000, 700000, result)
            proc.wait(timeout=2)
            assert (proc.returncode == 0) == (result == 2)
            assert not select.select([master], [], [], .05)[0]
        finally:
            if proc.poll() is None:
                proc.kill()
            _, err = proc.communicate()
            print(result, proc.returncode, err.decode()[-160:])
            os.close(slave)


if __name__ == '__main__':
    for outcome in (2, 3, 4, 5):
        check(outcome)
