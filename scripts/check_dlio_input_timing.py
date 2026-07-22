#!/usr/bin/env python3
import argparse
import bisect
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2


def stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class DlioInputTimingCheck(Node):
    def __init__(self, args):
        super().__init__("check_dlio_input_timing")
        self.args = args
        self.imu_times = deque()
        self.last_lidar_header = None
        self.last_lidar_wall = None
        self.lidar_count = 0

        self.create_subscription(
            Imu,
            args.imu_topic,
            self.imu_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PointCloud2,
            args.lidar_topic,
            self.lidar_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            "DLIO input timing check started: lidar=%s imu=%s scan_duration=%.3f "
            "window=%s max_nearest_dt=%.3f cache_sec=%.1f"
            % (
                args.lidar_topic,
                args.imu_topic,
                args.scan_duration,
                args.window,
                args.max_nearest_dt,
                args.cache_sec,
            )
        )

    def imu_callback(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        if not math.isfinite(t):
            self.get_logger().warn("Received non-finite IMU header stamp")
            return

        if self.imu_times and t < self.imu_times[-1]:
            self.get_logger().warn(
                "IMU timestamp went backwards: prev=%.9f curr=%.9f dt=%.9f"
                % (self.imu_times[-1], t, t - self.imu_times[-1])
            )

        self.imu_times.append(t)

        min_keep = t - self.args.cache_sec
        while self.imu_times and self.imu_times[0] < min_keep:
            self.imu_times.popleft()

    def lidar_window(self, header_t):
        if self.args.window == "forward":
            return header_t, header_t + self.args.scan_duration
        if self.args.window == "center":
            half = 0.5 * self.args.scan_duration
            return header_t - half, header_t + half
        return header_t - self.args.scan_duration, header_t

    def nearest_imu_dt(self, header_t):
        if not self.imu_times:
            return None

        imu_list = list(self.imu_times)
        idx = bisect.bisect_left(imu_list, header_t)
        candidates = []
        if idx < len(imu_list):
            candidates.append(imu_list[idx])
        if idx > 0:
            candidates.append(imu_list[idx - 1])
        if not candidates:
            return None
        nearest = min(candidates, key=lambda t: abs(t - header_t))
        return nearest - header_t

    def lidar_callback(self, msg):
        now_wall = time.monotonic()
        header_t = stamp_to_sec(msg.header.stamp)
        self.lidar_count += 1

        header_hz = float("nan")
        wall_hz = float("nan")
        if self.last_lidar_header is not None:
            header_dt = header_t - self.last_lidar_header
            if math.isfinite(header_dt) and header_dt > 0.0:
                header_hz = 1.0 / header_dt
        if self.last_lidar_wall is not None:
            wall_dt = now_wall - self.last_lidar_wall
            if math.isfinite(wall_dt) and wall_dt > 0.0:
                wall_hz = 1.0 / wall_dt

        self.last_lidar_header = header_t
        self.last_lidar_wall = now_wall

        start_t, end_t = self.lidar_window(header_t)
        nearest_dt = self.nearest_imu_dt(header_t)

        if not self.imu_times:
            coverage_ok = False
            imu_earliest = float("nan")
            imu_latest = float("nan")
        else:
            imu_earliest = self.imu_times[0]
            imu_latest = self.imu_times[-1]
            coverage_ok = imu_earliest <= start_t and imu_latest >= end_t

        nearest_ok = nearest_dt is not None and abs(nearest_dt) <= self.args.max_nearest_dt
        pass_ok = coverage_ok and nearest_ok

        status = "PASS" if pass_ok else "FAIL"
        nearest_text = "nan" if nearest_dt is None else "%.9f" % nearest_dt

        print(
            "%s lidar_count=%d header_stamp=%.9f header_hz=%s wall_hz=%s "
            "nearest_imu_dt=%s scan_window=[%.9f, %.9f] imu_range=[%s, %s] "
            "coverage=%s"
            % (
                status,
                self.lidar_count,
                header_t,
                "nan" if not math.isfinite(header_hz) else "%.3f" % header_hz,
                "nan" if not math.isfinite(wall_hz) else "%.3f" % wall_hz,
                nearest_text,
                start_t,
                end_t,
                "nan" if not math.isfinite(imu_earliest) else "%.9f" % imu_earliest,
                "nan" if not math.isfinite(imu_latest) else "%.9f" % imu_latest,
                "OK" if coverage_ok else "BAD",
            ),
            flush=True,
        )


def main():
    parser = argparse.ArgumentParser(
        description="Check DLIO LiDAR/IMU timestamp alignment and IMU coverage."
    )
    parser.add_argument("--lidar-topic", default="/lidar_points")
    parser.add_argument("--imu-topic", default="/imu")
    parser.add_argument("--scan-duration", type=float, default=0.13)
    parser.add_argument(
        "--window",
        choices=["backward", "forward", "center"],
        default="backward",
        help=(
            "Scan interval relative to LiDAR header stamp. For Hesai receive "
            "timestamps, backward means [header - duration, header]."
        ),
    )
    parser.add_argument("--max-nearest-dt", type=float, default=0.05)
    parser.add_argument("--cache-sec", type=float, default=10.0)
    args = parser.parse_args()

    rclpy.init()
    node = DlioInputTimingCheck(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
