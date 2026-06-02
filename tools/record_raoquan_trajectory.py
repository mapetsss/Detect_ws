#!/usr/bin/env python3
"""Record ceshi_raoquan setpoints and actual MAVROS local trajectory."""

import argparse
import csv
import math
import os
import signal
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy


CSV_FIELDS = [
    "source",
    "time_s",
    "ros_stamp_s",
    "x_m",
    "y_m",
    "z_m",
    "qx",
    "qy",
    "qz",
    "qw",
    "yaw_rad",
    "yaw_deg",
]


def yaw_from_quaternion(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def stamp_to_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def make_qos_profile(reliable):
    return QoSProfile(
        depth=200,
        reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


def read_csv(csv_path):
    rows = []
    with open(csv_path, "r", newline="") as csv_file:
        for row in csv.DictReader(csv_file):
            parsed = {"source": row["source"]}
            for key in CSV_FIELDS:
                if key != "source":
                    parsed[key] = float(row[key])
            rows.append(parsed)
    return rows


def split_rows(rows):
    actual = [row for row in rows if row["source"] == "actual"]
    setpoint = [row for row in rows if row["source"] == "setpoint"]
    return actual, setpoint


def nearest_setpoint_errors(actual_rows, setpoint_rows):
    if not actual_rows or not setpoint_rows:
        return [], []

    errors = []
    times = []
    setpoint_index = 0
    for actual in actual_rows:
        while (
            setpoint_index + 1 < len(setpoint_rows)
            and setpoint_rows[setpoint_index + 1]["time_s"] <= actual["time_s"]
        ):
            setpoint_index += 1
        setpoint = setpoint_rows[setpoint_index]
        dx = actual["x_m"] - setpoint["x_m"]
        dy = actual["y_m"] - setpoint["y_m"]
        dz = actual["z_m"] - setpoint["z_m"]
        errors.append(math.sqrt(dx * dx + dy * dy + dz * dz))
        times.append(actual["time_s"])
    return times, errors


def plot_rows(rows, png_path, title):
    actual_rows, setpoint_rows = split_rows(rows)
    if not actual_rows and not setpoint_rows:
        print("No samples recorded; skip plot.")
        return

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not installed; CSV was saved but plot was skipped.")
        return

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle(title)

    path_ax = axes[0][0]
    if setpoint_rows:
        path_ax.plot(
            [row["x_m"] for row in setpoint_rows],
            [row["y_m"] for row in setpoint_rows],
            linewidth=1.4,
            linestyle="--",
            label="published setpoint",
        )
        path_ax.scatter(
            setpoint_rows[0]["x_m"],
            setpoint_rows[0]["y_m"],
            marker="o",
            s=55,
            label="setpoint start",
        )
    if actual_rows:
        path_ax.plot(
            [row["x_m"] for row in actual_rows],
            [row["y_m"] for row in actual_rows],
            linewidth=1.8,
            label="actual /mavros/local_position/pose",
        )
        path_ax.scatter(
            actual_rows[0]["x_m"],
            actual_rows[0]["y_m"],
            marker="o",
            s=70,
            label="actual start",
        )
        path_ax.scatter(
            actual_rows[-1]["x_m"],
            actual_rows[-1]["y_m"],
            marker="x",
            s=90,
            label="actual end",
        )
    path_ax.set_xlabel("x / m (MAVROS local)")
    path_ax.set_ylabel("y / m (MAVROS local)")
    path_ax.set_title("XY path: setpoint vs actual")
    path_ax.axis("equal")
    path_ax.grid(True)
    path_ax.legend()

    z_ax = axes[0][1]
    if setpoint_rows:
        z_ax.plot(
            [row["time_s"] for row in setpoint_rows],
            [row["z_m"] for row in setpoint_rows],
            linestyle="--",
            linewidth=1.2,
            label="setpoint z",
        )
    if actual_rows:
        z_ax.plot(
            [row["time_s"] for row in actual_rows],
            [row["z_m"] for row in actual_rows],
            linewidth=1.5,
            label="actual z",
        )
    z_ax.set_xlabel("time / s")
    z_ax.set_ylabel("z / m")
    z_ax.set_title("Altitude")
    z_ax.grid(True)
    z_ax.legend()

    pos_ax = axes[1][0]
    if setpoint_rows:
        t = [row["time_s"] for row in setpoint_rows]
        pos_ax.plot(t, [row["x_m"] for row in setpoint_rows], "--", linewidth=1.0, label="setpoint x")
        pos_ax.plot(t, [row["y_m"] for row in setpoint_rows], "--", linewidth=1.0, label="setpoint y")
    if actual_rows:
        t = [row["time_s"] for row in actual_rows]
        pos_ax.plot(t, [row["x_m"] for row in actual_rows], linewidth=1.2, label="actual x")
        pos_ax.plot(t, [row["y_m"] for row in actual_rows], linewidth=1.2, label="actual y")
    pos_ax.set_xlabel("time / s")
    pos_ax.set_ylabel("position / m")
    pos_ax.set_title("X/Y over time")
    pos_ax.grid(True)
    pos_ax.legend()

    err_ax = axes[1][1]
    err_time, errors = nearest_setpoint_errors(actual_rows, setpoint_rows)
    if errors:
        err_ax.plot(err_time, errors, linewidth=1.3)
    err_ax.set_xlabel("time / s")
    err_ax.set_ylabel("distance / m")
    err_ax.set_title("Actual distance to latest published setpoint")
    err_ax.grid(True)

    fig.tight_layout()
    fig.savefig(png_path, dpi=160)
    plt.close(fig)
    print(f"Saved plot: {png_path}")


class RaoquanTrajectoryRecorder(Node):
    def __init__(self, args):
        super().__init__("raoquan_trajectory_recorder")
        self.args = args
        self.rows = []
        self.start_time = None
        self.last_actual_time = None
        self.last_setpoint_time = None
        self.actual_period = 0.0 if args.max_actual_rate <= 0.0 else 1.0 / args.max_actual_rate
        self.setpoint_period = 0.0 if args.max_setpoint_rate <= 0.0 else 1.0 / args.max_setpoint_rate

        self.create_subscription(
            PoseStamped,
            args.actual_topic,
            lambda msg: self.pose_callback("actual", msg),
            make_qos_profile(args.actual_reliable),
        )
        self.create_subscription(
            PoseStamped,
            args.setpoint_topic,
            lambda msg: self.pose_callback("setpoint", msg),
            make_qos_profile(args.setpoint_reliable),
        )
        self.get_logger().info(
            f"Recording actual={args.actual_topic}, setpoint={args.setpoint_topic}; Ctrl+C to stop."
        )

    def pose_callback(self, source, msg):
        now = self.get_clock().now().nanoseconds * 1.0e-9
        if self.start_time is None:
            self.start_time = now

        if source == "actual":
            if self.last_actual_time is not None and now - self.last_actual_time < self.actual_period:
                return
            self.last_actual_time = now
        else:
            if self.last_setpoint_time is not None and now - self.last_setpoint_time < self.setpoint_period:
                return
            self.last_setpoint_time = now

        p = msg.pose.position
        q = msg.pose.orientation
        yaw_rad = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.rows.append({
            "source": source,
            "time_s": now - self.start_time,
            "ros_stamp_s": stamp_to_seconds(msg.header.stamp),
            "x_m": p.x,
            "y_m": p.y,
            "z_m": p.z,
            "qx": q.x,
            "qy": q.y,
            "qz": q.z,
            "qw": q.w,
            "yaw_rad": yaw_rad,
            "yaw_deg": math.degrees(yaw_rad),
        })

    def save_csv(self, csv_path):
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        rows = sorted(self.rows, key=lambda row: (row["time_s"], row["source"]))
        with open(csv_path, "w", newline="") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        actual_count = sum(1 for row in rows if row["source"] == "actual")
        setpoint_count = sum(1 for row in rows if row["source"] == "setpoint")
        self.get_logger().info(
            f"Saved {len(rows)} samples: {csv_path} "
            f"(actual={actual_count}, setpoint={setpoint_count})"
        )
        return rows


def make_output_paths(args):
    output_dir = Path(os.path.expanduser(args.output_dir))
    output_dir.mkdir(parents=True, exist_ok=True)
    stem = args.name or datetime.now().strftime("raoquan_trajectory_%Y%m%d_%H%M%S")
    return output_dir / f"{stem}.csv", output_dir / f"{stem}.png"


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Record ceshi_raoquan published setpoints and actual "
            "/mavros/local_position/pose trajectory."
        )
    )
    parser.add_argument("--actual-topic", default="/mavros/local_position/pose")
    parser.add_argument("--setpoint-topic", default="/mavros/setpoint_position/local")
    parser.add_argument("--output-dir", default="~/detect_ws/flight_logs")
    parser.add_argument("--name", default="", help="Output file stem; default uses timestamp.")
    parser.add_argument("--max-actual-rate", type=float, default=30.0)
    parser.add_argument("--max-setpoint-rate", type=float, default=30.0)
    parser.add_argument("--actual-reliable", action="store_true", help="Use reliable QoS for actual pose.")
    parser.add_argument(
        "--setpoint-reliable",
        action="store_true",
        default=True,
        help="Use reliable QoS for setpoints. Enabled by default.",
    )
    parser.add_argument(
        "--setpoint-best-effort",
        action="store_false",
        dest="setpoint_reliable",
        help="Use best-effort QoS for setpoints.",
    )
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument("--from-csv", default="", help="Only generate a plot from an existing CSV.")
    return parser.parse_args()


def main():
    args = parse_args()

    if args.from_csv:
        csv_path = Path(os.path.expanduser(args.from_csv))
        rows = read_csv(csv_path)
        plot_rows(rows, csv_path.with_suffix(".png"), csv_path.stem)
        return

    csv_path, png_path = make_output_paths(args)

    rclpy.init()
    recorder = RaoquanTrajectoryRecorder(args)

    stop_requested = {"value": False}

    def request_stop(_signum, _frame):
        stop_requested["value"] = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    try:
        while rclpy.ok() and not stop_requested["value"]:
            rclpy.spin_once(recorder, timeout_sec=0.2)
    finally:
        rows = recorder.save_csv(csv_path)
        recorder.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if not args.no_plot:
        plot_rows(rows, png_path, csv_path.stem)


if __name__ == "__main__":
    main()
