# SPDX-License-Identifier: MulanPSL-2.0
"""Render static grasp fixtures with MuJoCo, without running a robot or ROS."""
import argparse
from pathlib import Path

import mujoco
from PIL import Image


def render(case, path):
    # Metres above the tabletop. Only the held block rises with the fingers.
    held = {"correct": "red", "wrong": "blue"}.get(case)
    x = 0.105 if held == "blue" else -0.105
    z = 0.16 if case == "before" else 0.24
    gap = 0.05 if held else 0.078
    red = z if held == "red" else 0.04
    blue = z if held == "blue" else 0.04
    screen = '<geom type="box" pos="0 -.36 .29" size=".6 .01 .5" rgba=".35 .35 .35 1"/>' if case == "occluded" else ""
    model = mujoco.MjModel.from_xml_string(f"""
    <mujoco>
      <visual><global offwidth="640" offheight="480"/></visual>
      <worldbody>
        <light pos="-.3 -.4 1" dir=".2 .3 -1"/>
        <camera name="front" pos="0 -.76 .47" xyaxes="1 0 0 0 .34 .94" fovy="41"/>
        <geom type="plane" size="2 2 .01" rgba=".76 .72 .62 1"/>
        <geom type="box" pos="-.105 0 {red}" size=".04 .04 .04" rgba=".92 .035 .02 1"/>
        <geom type="box" pos=".105 0 {blue}" size=".04 .04 .04" rgba=".02 .18 .96 1"/>
        <body pos="{x} 0 {z}">
          <geom type="cylinder" pos="0 0 .20" size=".036 .095" rgba=".56 .59 .62 1"/>
          <geom type="box" pos="0 0 .086" size=".10 .033 .022" rgba=".22 .25 .27 1"/>
          <geom type="box" pos="{-gap} 0 .021" size=".01 .03 .055" rgba=".11 .12 .14 1"/>
          <geom type="box" pos="{gap} 0 .021" size=".01 .03 .055" rgba=".11 .12 .14 1"/>
        </body>
        {screen}
      </worldbody>
    </mujoco>""")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        renderer.update_scene(data, camera="front")
        Image.fromarray(renderer.render()).save(path, quality=95)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    root = parser.parse_args().directory
    root.mkdir(parents=True, exist_ok=False)
    for name in ("before", "correct", "empty", "wrong", "occluded"):
        render(name, root / f"{name}.jpg")
