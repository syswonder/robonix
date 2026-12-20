# SPDX-License-Identifier: MulanPSL-2.0
"""Generate one continuous MuJoCo grasp with free blocks and position-controlled jaws."""
import argparse
import io
import json
import time
from pathlib import Path

import mujoco as mj
from PIL import Image

CASES = ("normal", "wrong", "drop", "occluded", "stall")
MODEL = """
<mujoco>
  <option timestep=".002" iterations="80" cone="elliptic" impratio="10"/>
  <visual><global offwidth="640" offheight="480"/></visual>
  <default><geom type="box" friction="2 .01 .001" solref=".006 1" condim="4"/></default>
  <worldbody>
    <light pos="-.3 -.4 1" dir=".2 .3 -1"/>
    <camera name="front" pos="0 -.84 .47" xyaxes="1 0 0 0 .32 .95" fovy="42"/>
    <geom type="plane" size="2 2 .01" rgba=".76 .72 .62 1"/>
    <body name="red" pos="-.15 0 .04">
      <freejoint/><geom size=".04 .04 .04" mass=".09" rgba=".95 .03 .02 1"/>
    </body>
    <body name="blue" pos=".15 0 .04">
      <freejoint/><geom size=".04 .04 .04" mass=".09" rgba=".02 .18 .96 1"/>
    </body>
    <body mocap="true">
      <geom type="cylinder" pos="0 0 .20" size=".036 .095" rgba=".56 .59 .62 1"/>
      <geom pos="0 0 .086" size=".10 .033 .022" rgba=".22 .25 .27 1"/>
    </body>
    <body><joint name="lx" type="slide" axis="1 0 0"/><joint name="lz" type="slide" axis="0 0 1"/><geom mass=".2" size=".01 .03 .035" rgba=".11 .12 .14 1"/></body>
    <body><joint name="rx" type="slide" axis="1 0 0"/><joint name="rz" type="slide" axis="0 0 1"/><geom mass=".2" size=".01 .03 .035" rgba=".11 .12 .14 1"/></body>
    <body mocap="true"><geom size=".6 .01 .5" rgba=".35 .35 .35 1" contype="0" conaffinity="0"/></body>
  </worldbody>
  <actuator>
    <position joint="lx" kp="3000" kv="45"/>
    <position joint="lz" kp="3000" kv="45"/>
    <position joint="rx" kp="3000" kv="45"/>
    <position joint="rz" kp="3000" kv="45"/>
  </actuator>
</mujoco>
"""


def ramp(t, start, end):
    u = min(1., max(0., (t - start) / (end - start)))
    return u * u * (3 - 2 * u)


def drive(data, case, t, *, initialize=True):
    if case == "stall":
        t = min(t, 4.)
    side = 1 if case == "wrong" else -1
    x = side * (.15 * ramp(t, 0, 3) - .23 * ramp(t, 10, 20))
    z = .24 - .20 * ramp(t, 1, 5) + .17 * ramp(t, 6, 10)
    gap = .078 - .031 * ramp(t, 5, 6)
    if case == "drop":
        gap += .029 * ramp(t, 10.5, 11)
    screen = 0 if case == "occluded" and 10 <= t < 14 else 2
    data.mocap_pos[:] = [[x, 0, z], [screen, -.40, .29]]
    data.ctrl[:] = [x-gap, z, x+gap, z]
    if initialize and t == 0:
        data.qpos[-4:] = data.ctrl


def simulate(case, dest, paced):
    model = mj.MjModel.from_xml_string(MODEL)
    data = mj.MjData(model)
    dest.mkdir(parents=True, exist_ok=False)
    with mj.Renderer(model, height=480, width=640) as renderer, (dest / "physics.jsonl").open("w") as log:
        start = time.monotonic()
        for step in range(10001):
            t = step / 500
            if paced and step % 10 == 0:
                time.sleep(max(0, start + t - time.monotonic()))
            drive(data, case, t)
            mj.mj_step(model, data)
            if step % 500:
                continue
            renderer.update_scene(data, camera="front")
            buf = io.BytesIO()
            Image.fromarray(renderer.render()).save(buf, "JPEG", quality=90)
            frame = dest / f"{int(t):02}.jpg"
            frame.write_bytes(buf.getvalue())
            positions = {k: data.body(k).xpos.tolist() for k in ("red", "blue")}
            print(json.dumps(dict(t=t, jaw=data.mocap_pos[0].tolist(), **positions)), file=log, flush=True)
            print(int(t), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=CASES)
    parser.add_argument("dest", type=Path)
    parser.add_argument("--paced", action="store_true")
    args = parser.parse_args()
    simulate(args.case, args.dest, args.paced)
