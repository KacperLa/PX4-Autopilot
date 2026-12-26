"""Synthetic sagittal two-wheel regression. Uses the flight Rust source via its C ABI."""
import ctypes as c
import math
import pathlib
import random
import subprocess
import tempfile
from collections import deque

import mujoco as mj

DRIVER = pathlib.Path(__file__).resolve().parents[2] / "src/drivers/actuators/odrive_can"


class Input(c.Structure):
    _fields_ = [(k, c.c_int32 if k.endswith("sign") or k == "active" else c.c_float)
                for k in ("lean roll rate yaw_rate right left speed_sp yaw_sp kp kd kv ky trim "
                          "limit slew speed_limit right_sign left_sign prev_right prev_left dt active "
                          "tilt rate_limit roll_rate cg reaction").split()]


class Output(c.Structure):
    _fields_ = [("right", c.c_float), ("left", c.c_float)]


def plant(lib, name, lean=.04, push=0., arm=0., payload=.15, friction=1., noise=0., lag=0):
    # Synthetic geometry only. Y-axis hinge gives positive forward lean.
    wheels = "".join(f"""
      <body pos="0 {y} 0"><joint type="hinge" axis="0 1 0"/>
        <geom type="cylinder" euler="90 0 0" size=".1 .02" mass=".4" friction="{friction}"/>
      </body>""" for y in (-.15, .15))
    model = mj.MjModel.from_xml_string(f"""
    <mujoco><option timestep=".001" integrator="implicitfast"/>
      <worldbody>
        <geom type="plane" size="0 0 .01" friction="{friction}"/>
        <body pos="0 0 .1">
          <joint type="slide" axis="1 0 0"/>
          <joint type="slide" axis="0 0 1"/>
          <joint type="hinge" axis="0 1 0"/>
          <geom type="box" size=".07 .1 .22" pos="0 0 .28" mass="4"/>
          {wheels}
          <body pos="0 0 .4"><joint type="slide" axis="1 0 0" damping="2"/>
            <geom type="sphere" size=".03" mass="{payload}" contype="0" conaffinity="0"/>
          </body>
        </body>
      </worldbody>
    </mujoco>""")
    data = mj.MjData(model)
    data.qpos[2] = lean
    i = Input(kp=20, kd=3, kv=.9, ky=.1, limit=2, slew=150, speed_limit=8,
              right_sign=1, left_sign=1, dt=.004, active=1, tilt=.30, rate_limit=4)
    out = Output()
    rng = random.Random(71)
    history = deque(maxlen=lag+1)
    peak = 0.
    for tick in range(1500):
        history.append((data.qpos[2], data.qvel[2], data.qvel[3], data.qvel[4]))
        pitch, rate, right, left = history[0]
        i.lean = pitch + noise * rng.uniform(-1, 1)
        i.rate = rate + noise * rng.uniform(-2, 2)
        i.right, i.left = right / math.tau, left / math.tau
        i.cg = -math.atan2(payload * data.qpos[5], 4*.28 + payload*.4)
        ok = lib.ron_balance_step(c.byref(i), c.byref(out))
        assert ok and abs(out.right) <= i.limit and abs(out.left) <= i.limit, (name, tick, pitch, rate, right)
        i.prev_right, i.prev_left = out.right, out.left
        data.qfrc_applied[3:5] = out.right, out.left
        data.qfrc_applied[2] = push if 300 <= tick < 320 else 0.
        for _ in range(4):
            ref = arm if 300 <= tick < 800 else 0.
            data.qfrc_applied[5] = 65*(ref-data.qpos[5])-5*data.qvel[5]
            mj.mj_step(model, data)
        peak = max(peak, abs(data.qpos[2]))
    print(name, "peak", round(peak, 5), "final", round(data.qpos[2], 5), "speed", round(data.qvel[0], 5))
    assert peak < .2 and abs(data.qpos[2]) < .01 and abs(data.qvel[0]) < .08, name


if __name__ == "__main__":
    assert c.sizeof(Input) == 108 and c.sizeof(Output) == 8
    with tempfile.TemporaryDirectory() as tmp:
        so = pathlib.Path(tmp) / "flight.so"
        # Host cdylib supplies the standard panic handler. The control math is unchanged.
        src = pathlib.Path(tmp) / "flight.rs"
        for module in ("mixer.rs", "odometry.rs"):
            (src.parent / module).write_bytes((DRIVER / module).read_bytes())
        src.write_text((DRIVER / "balance.rs").read_text().replace("#![cfg_attr(not(test), no_std)]", ""))
        subprocess.run(["rustc", "--edition", "2024", "--crate-type", "cdylib", "-O",
                        str(src), "-o", str(so)], check=True)
        lib = c.CDLL(str(so))
        lib.ron_balance_step.argtypes = [c.POINTER(Input), c.POINTER(Output)]
        plant(lib, "forward")
        plant(lib, "backward", lean=-.055)
        plant(lib, "push", push=.6)
        plant(lib, "quick reach", arm=.14)
        plant(lib, "loaded reach", arm=.1, payload=.4)
        plant(lib, "low traction", friction=.18, push=.35)
        plant(lib, "jitter and latency", noise=.0006, lag=2)
