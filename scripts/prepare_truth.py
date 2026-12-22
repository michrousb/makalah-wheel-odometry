#!/usr/bin/env python3
from pathlib import Path
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("source", type=Path)
parser.add_argument("destination", type=Path)
args = parser.parse_args()
s = args.source.read_text()
plugin = """
    <plugin name="truth_p3d" filename="libgazebo_ros_p3d.so">
      <ros>
        <remapping>odom:=/ground_truth</remapping>
      </ros>
      <body_name>base_link</body_name>
      <frame_name>world</frame_name>
      <update_rate>30</update_rate>
      <gaussian_noise>0</gaussian_noise>
    </plugin>
"""
if args.source.resolve() == args.destination.resolve():
    raise SystemExit("Refusing to modify the original model.")
if "truth_p3d" in s:
    raise SystemExit("Input model already has the plugin.")
if "libgazebo_ros_diff_drive.so" not in s:
    raise SystemExit("Expected Gazebo Classic TurtleBot3 model.")
i = s.rfind("</model>")
if i == -1:
    raise SystemExit("No model closing tag found.")
args.destination.parent.mkdir(parents=True, exist_ok=True)
args.destination.write_text(s[:i] + plugin + s[i:])
print("Created:", args.destination)
