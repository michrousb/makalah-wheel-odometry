#!/usr/bin/env python3
"""Record and compare ROS2 wheel odometry and Gazebo ground truth."""
import argparse
import csv
import math
from pathlib import Path


def record(folder):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry

    folder.mkdir(parents=True, exist_ok=True)
    topics = [("estimate", "/wheel_odom"), ("reference", "/ground_truth")]
    if any((folder / f"{name}.csv").exists() for name, _ in topics):
        raise SystemExit("Recording already exists. Choose another folder.")

    rclpy.init()
    node = Node("trajectory_recorder")
    files = []
    try:
        for name, topic in topics:
            f = (folder / f"{name}.csv").open("w", newline="")
            files.append(f)
            writer = csv.writer(f)
            writer.writerow(["t", "x", "y", "yaw"])

            def callback(msg, w=writer):
                stamp = msg.header.stamp
                t = stamp.sec + stamp.nanosec * 1e-9
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                yaw = math.atan2(2 * (q.w*q.z + q.x*q.y),
                                 1 - 2 * (q.y*q.y + q.z*q.z))
                w.writerow([t, p.x, p.y, yaw])

            node.create_subscription(Odometry, topic, callback,
                                     qos_profile_sensor_data)
            print(f"{name} <- {topic}", flush=True)
        print("Start from rest. Press Ctrl+C after stopping the robot.", flush=True)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for f in files:
            f.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def analyze(folder):
    import numpy as np

    def load(name):
        a = np.loadtxt(folder / f"{name}.csv", delimiter=",",
                       skiprows=1, ndmin=2)
        if a.shape[0] < 2 or a.shape[1] != 4 or not np.isfinite(a).all():
            raise ValueError(f"Invalid or insufficient data: {name}")
        if np.any(np.diff(a[:, 0]) < 0):
            raise ValueError(f"Time reset: record {name} again.")
        _, idx = np.unique(a[:, 0], return_index=True)
        a = a[idx]
        if len(a) < 2:
            raise ValueError(f"Insufficient unique timestamps: {name}")
        a[:, 3] = np.unwrap(a[:, 3])
        return a

    est, ref = load("estimate"), load("reference")

    start = max(est[0, 0], ref[0, 0])
    end = min(est[-1, 0], ref[-1, 0])
    t = est[(est[:, 0] >= start) & (est[:, 0] <= end), 0]
    if len(t) < 2:
        raise ValueError("Insufficient overlapping timestamps.")

    # Interpolate both trajectories and express them relative to their
    # respective initial positions and headings at the first shared time.
    def align(a):
        p = np.column_stack([np.interp(t, a[:, 0], a[:, i])
                             for i in (1, 2, 3)])
        d = p[:, :2] - p[0, :2]
        c, s = np.cos(p[0, 2]), np.sin(p[0, 2])
        xy = d @ np.array([[c, -s], [s, c]])
        return xy, p[:, 2] - p[0, 2]

    e, ey = align(est)
    g, gy = align(ref)

    # Position error in meters; heading error wrapped to [-pi, pi].
    error = np.linalg.norm(e - g, axis=1)
    angle = np.arctan2(np.sin(ey - gy), np.cos(ey - gy))

    position_rmse = np.sqrt(np.mean(error**2))
    heading_rmse = np.degrees(np.sqrt(np.mean(angle**2)))
    result = (
        f"Samples: {len(t)}\n"
        f"Position RMSE (m): {position_rmse:.9g}\n"
        f"Heading RMSE (deg): {heading_rmse:.9g}\n"
    )
    print(result, end="")
    (folder / "metrics.txt").write_text(result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["record", "analyze"])
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    if args.mode == "record":
        record(args.folder)
    else:
        analyze(args.folder)