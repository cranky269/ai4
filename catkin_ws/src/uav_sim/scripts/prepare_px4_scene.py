#!/usr/bin/env python3
"""Mount the M0 sensors on the installed PX4 Classic Iris."""
import argparse
import math
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from prepare_mounted_radar import prepare


def generate(root, iris, output, spawn):
    if not all(math.isfinite(value) for value in spawn) or not 0.12 <= spawn[2] <= 0.25:
        raise ValueError("PX4 Iris must start on the ground (world z in [0.12, 0.25] m)")
    package = root / "catkin_ws/src/uav_sim"
    with tempfile.TemporaryDirectory(dir=output) as temporary:
        prepare(root, temporary, package / "config/radar_3d.yaml")
        world = ET.parse(str(Path(temporary) / "mounted.world"))
        scene = world.find("world")
        old = scene.find("model[@name='static_uav']")
        model = ET.parse(str(iris)).find("model")
        model.set("name", "static_uav")
        pose = model.find("pose")
        if pose is None:
            pose = ET.SubElement(model, "pose")
        pose.text = f"{spawn[0]} {spawn[1]} {spawn[2]} 0 0 {spawn[3]}"
        body = model.find("link[@name='base_link']")
        old_body = old.find("link[@name='base_link']")
        body.append(old_body.find("sensor[@name='ray_3d']"))
        body.append(old_body.find("visual[@name='mounted_radar_housing']"))
        camera_link = old.find("link[@name='camera_link']")
        for item in camera_link.findall("sensor") + camera_link.findall("visual"):
            ET.SubElement(item, "pose").text = camera_link.findtext("pose")
            body.append(item)
        mavlink = model.find("plugin[@name='mavlink_interface']")
        # Classic TCP code applies htonl to the result of inet_addr again.
        mavlink.find("mavlink_addr").text = "1.0.0.127"
        scene.remove(old)
        scene.append(model)
        # PX4 Classic lockstep expects the 250 Hz world step used by upstream.
        scene.find("physics/max_step_size").text = "0.004"
        scene.find("physics/real_time_update_rate").text = "250"
        world.write(str(output / "px4.world"), encoding="utf-8", xml_declaration=True)
        for name in ("radar.yaml", "radar_pose.yaml"):
            (output / name).write_bytes((Path(temporary) / name).read_bytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("iris", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("spawn", nargs=4, type=float, metavar="POSE")
    args = parser.parse_args()
    generate(args.root, args.iris, args.output, args.spawn)
