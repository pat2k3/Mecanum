#!/usr/bin/env python3
import argparse
import csv
import math
import os
from dataclasses import dataclass

import matplotlib.pyplot as plt
import numpy as np

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


@dataclass
class OdomSeries:
    name: str
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def read_odom_from_bag(bag_path, topic_name, label):
    if not os.path.isdir(bag_path):
        raise FileNotFoundError(f"Bag folder not found: {bag_path}")

    storage_options = rosbag2_py.StorageOptions(
        uri=bag_path,
        storage_id='mcap'
    )
    converter_options = rosbag2_py.ConverterOptions('', '')

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = reader.get_all_topics_and_types()
    type_map = {topic.name: topic.type for topic in topic_types}

    if topic_name not in type_map:
        available = "\n".join(sorted(type_map.keys()))
        raise RuntimeError(
            f"Topic {topic_name} not found in bag {bag_path}\n"
            f"Available topics:\n{available}"
        )

    msg_type = get_message(type_map[topic_name])

    times = []
    xs = []
    ys = []
    yaws = []

    while reader.has_next():
        topic, data, t_ns = reader.read_next()

        if topic != topic_name:
            continue

        msg = deserialize_message(data, msg_type)

        pose = msg.pose.pose
        times.append(t_ns * 1e-9)
        xs.append(pose.position.x)
        ys.append(pose.position.y)
        yaws.append(yaw_from_quaternion(pose.orientation))

    if len(times) < 2:
        raise RuntimeError(f"Not enough messages for {topic_name} in {bag_path}")

    t = np.array(times)
    x = np.array(xs)
    y = np.array(ys)
    yaw = np.unwrap(np.array(yaws))

    t = t - t[0]
    x = x - x[0]
    y = y - y[0]
    yaw = yaw - yaw[0]

    return OdomSeries(label, t, x, y, yaw)


def path_length(series):
    dx = np.diff(series.x)
    dy = np.diff(series.y)
    return float(np.sum(np.sqrt(dx * dx + dy * dy)))


def final_position_error(series):
    return float(math.sqrt(series.x[-1] ** 2 + series.y[-1] ** 2))


def yaw_change_deg(series):
    return float(math.degrees(series.yaw[-1] - series.yaw[0]))


def yaw_error_deg(series, expected_yaw_change_deg):
    return abs(yaw_change_deg(series) - expected_yaw_change_deg)


def yaw_rate_std(series):
    dt = np.diff(series.t)
    dyaw = np.diff(series.yaw)
    valid = dt > 1e-6

    if np.sum(valid) < 2:
        return 0.0

    yaw_rate = dyaw[valid] / dt[valid]
    return float(math.degrees(np.std(yaw_rate)))


def resample_for_plot(series, max_points=3000):
    if len(series.t) <= max_points:
        return series

    idx = np.linspace(0, len(series.t) - 1, max_points).astype(int)

    return OdomSeries(
        name=series.name,
        t=series.t[idx],
        x=series.x[idx],
        y=series.y[idx],
        yaw=series.yaw[idx],
    )


def plot_trajectory(a, b, out_path):
    a = resample_for_plot(a)
    b = resample_for_plot(b)

    plt.figure(figsize=(8, 7))
    plt.plot(a.x, a.y, label=a.name)
    plt.plot(b.x, b.y, label=b.name)

    plt.scatter([a.x[0]], [a.y[0]], marker='o', label='Start')
    plt.scatter([a.x[-1]], [a.y[-1]], marker='x', label=f'{a.name} End')
    plt.scatter([b.x[-1]], [b.y[-1]], marker='x', label=f'{b.name} End')

    plt.axis('equal')
    plt.grid(True)
    plt.xlabel('X displacement (m)')
    plt.ylabel('Y displacement (m)')
    plt.title('Trajectory XY comparison')
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_path, dpi=160)
    plt.close()


def plot_yaw(a, b, out_path):
    a = resample_for_plot(a)
    b = resample_for_plot(b)

    plt.figure(figsize=(10, 5))
    plt.plot(a.t, np.degrees(a.yaw), label=a.name)
    plt.plot(b.t, np.degrees(b.yaw), label=b.name)

    plt.grid(True)
    plt.xlabel('Time (s)')
    plt.ylabel('Yaw change (deg)')
    plt.title('Yaw vs time comparison')
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_path, dpi=160)
    plt.close()


def plot_metrics(metrics_a, metrics_b, out_path):
    labels = [
        'Final pos\nerror (m)',
        'Yaw change\nerror (deg)',
        'Path\nlength (m)',
        'Yaw rate\nstd (deg/s)',
    ]

    values_a = [
        metrics_a['final_position_error_m'],
        metrics_a['yaw_error_deg'],
        metrics_a['path_length_m'],
        metrics_a['yaw_rate_std_deg_s'],
    ]

    values_b = [
        metrics_b['final_position_error_m'],
        metrics_b['yaw_error_deg'],
        metrics_b['path_length_m'],
        metrics_b['yaw_rate_std_deg_s'],
    ]

    x = np.arange(len(labels))
    width = 0.35

    plt.figure(figsize=(10, 5))
    plt.bar(x - width / 2, values_a, width, label=metrics_a['name'])
    plt.bar(x + width / 2, values_b, width, label=metrics_b['name'])

    plt.xticks(x, labels)
    plt.grid(True, axis='y')
    plt.ylabel('Value')
    plt.title('A/B metric comparison')
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_path, dpi=160)
    plt.close()


def make_metrics(series, expected_yaw_change_deg):
    return {
        'name': series.name,
        'duration_s': float(series.t[-1] - series.t[0]),
        'final_position_error_m': final_position_error(series),
        'yaw_change_deg': yaw_change_deg(series),
        'expected_yaw_change_deg': float(expected_yaw_change_deg),
        'yaw_error_deg': yaw_error_deg(series, expected_yaw_change_deg),
        'path_length_m': path_length(series),
        'yaw_rate_std_deg_s': yaw_rate_std(series),
        'samples': int(len(series.t)),
    }


def save_metrics_csv(metrics_a, metrics_b, out_path):
    keys = [
        'name',
        'duration_s',
        'samples',
        'final_position_error_m',
        'yaw_change_deg',
        'expected_yaw_change_deg',
        'yaw_error_deg',
        'path_length_m',
        'yaw_rate_std_deg_s',
    ]

    with open(out_path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['metric', metrics_a['name'], metrics_b['name']])

        for key in keys:
            writer.writerow([key, metrics_a[key], metrics_b[key]])


def print_summary(metrics_a, metrics_b):
    print("\n=== A/B IMU Fusion Summary ===")

    for m in [metrics_a, metrics_b]:
        print(f"\n[{m['name']}]")
        print(f"duration_s:               {m['duration_s']:.2f}")
        print(f"samples:                  {m['samples']}")
        print(f"final_position_error_m:   {m['final_position_error_m']:.4f}")
        print(f"yaw_change_deg:           {m['yaw_change_deg']:.2f}")
        print(f"expected_yaw_change_deg:  {m['expected_yaw_change_deg']:.2f}")
        print(f"yaw_error_deg:            {m['yaw_error_deg']:.2f}")
        print(f"path_length_m:            {m['path_length_m']:.4f}")
        print(f"yaw_rate_std_deg_s:       {m['yaw_rate_std_deg_s']:.4f}")


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument('--bag-a', required=True)
    parser.add_argument('--bag-b', required=True)

    parser.add_argument('--topic-a', default='/wheel/odometry')
    parser.add_argument('--topic-b', default='/odometry/filtered')

    parser.add_argument('--label-a', default='No IMU - wheel odom')
    parser.add_argument('--label-b', default='With IMU - EKF filtered')

    parser.add_argument('--expected-yaw-change-deg', type=float, default=0.0)

    parser.add_argument(
        '--out-dir',
        default=os.path.expanduser('~/ws_mecanum_bot/imu_tests/results')
    )

    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)

    print(f"Reading A: {args.bag_a}, topic: {args.topic_a}")
    a = read_odom_from_bag(args.bag_a, args.topic_a, args.label_a)

    print(f"Reading B: {args.bag_b}, topic: {args.topic_b}")
    b = read_odom_from_bag(args.bag_b, args.topic_b, args.label_b)

    metrics_a = make_metrics(a, args.expected_yaw_change_deg)
    metrics_b = make_metrics(b, args.expected_yaw_change_deg)

    trajectory_png = os.path.join(args.out_dir, 'trajectory_xy_comparison.png')
    yaw_png = os.path.join(args.out_dir, 'yaw_vs_time_comparison.png')
    metrics_png = os.path.join(args.out_dir, 'metrics_bar_comparison.png')
    metrics_csv = os.path.join(args.out_dir, 'metrics_ab.csv')

    plot_trajectory(a, b, trajectory_png)
    plot_yaw(a, b, yaw_png)
    plot_metrics(metrics_a, metrics_b, metrics_png)
    save_metrics_csv(metrics_a, metrics_b, metrics_csv)

    print_summary(metrics_a, metrics_b)

    print("\nSaved:")
    print(trajectory_png)
    print(yaw_png)
    print(metrics_png)
    print(metrics_csv)


if __name__ == '__main__':
    main()
