#!/usr/bin/env python3
"""
ROS2 node that records /detection/distance (Float32) for a fixed duration,
then prints statistics and plots the measurements.

Usage:
    python3 distance_evaluation.py --duration 10.0 --true-distance 2.5
"""

import argparse

import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

from rclpy.executors import MultiThreadedExecutor

class DistanceEvaluator(Node):
    def __init__(self, duration: float, distance_true: float):
        super().__init__("distance_evaluator")
        self.duration = duration
        self.distance_true = distance_true
        self.measurements: list[float] = []
        self.timestamps: list[float] = []
        self.done = False
        self.start_time = self.get_clock().now()

        self.subscription = self.create_subscription(
            Float32, "/detections/distance", self._callback, 10
        )
        self.get_logger().info(
            f"Recording /detections/distance for {duration:.1f} s "
            f"(true distance = {distance_true} m)"
        )

    def _callback(self, msg: Float32) -> None:
        if self.done:
            return

        self.get_logger().debug(f"Received distance: {msg.data:.4f} m")

        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9

        if elapsed <= self.duration:
            self.measurements.append(msg.data)
            self.timestamps.append(elapsed)
        else:
            self.done = True
            self._analyze()

    def _analyze(self) -> None:
        n = len(self.measurements)
        if n == 0:
            self.get_logger().error("No measurements recorded.")
            return

        data = np.array(self.measurements)
        t = np.array(self.timestamps)

        # --- statistics ---
        mean = float(np.mean(data))
        median = float(np.median(data))
        max_val = float(np.max(data))
        min_val = float(np.min(data))
        variance = float(np.var(data))
        std = float(np.std(data))

        # --- error metrics ---
        errors = data - self.distance_true
        abs_errors = np.abs(errors)
        mae = float(np.mean(abs_errors))
        rmse = float(np.sqrt(np.mean(errors**2)))
        max_abs_error = float(np.max(abs_errors))
        bias = mean - self.distance_true

        # --- console output ---
        sep = "-" * 42
        print(f"\n{sep}")
        print(f"  Recorded samples : {n}")
        print(f"  Duration         : {t[-1]:.3f} s")
        print(sep)
        print("  STATISTICS")
        print(f"    Mean     : {mean:.4f} m")
        print(f"    Median   : {median:.4f} m")
        print(f"    Max      : {max_val:.4f} m")
        print(f"    Min      : {min_val:.4f} m")
        print(f"    Variance : {variance:.6f} m²")
        print(f"    Std dev  : {std:.4f} m")
        print(sep)
        print(f"  ERROR  (true = {self.distance_true} m)")
        print(f"    Bias (mean error) : {bias:+.4f} m")
        print(f"    MAE               : {mae:.4f} m")
        print(f"    RMSE              : {rmse:.4f} m")
        print(f"    Max |error|       : {max_abs_error:.4f} m")
        print(sep)

        self._plot(t, data, errors)

    def _plot(self, t: np.ndarray, data: np.ndarray, errors: np.ndarray) -> None:
        fig, axes = plt.subplots(2, 2, figsize=(12, 8))
        fig.suptitle(
            f"/detection/distance — {len(data)} samples over {t[-1]:.1f} s", fontsize=13
        )

        # 1) Time series
        ax = axes[0, 0]
        ax.plot(t, data, linewidth=0.8, label="measured")
        ax.axhline(self.distance_true, color="red", linestyle="--", label="true")
        ax.axhline(np.mean(data), color="orange", linestyle=":", label="mean")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Distance (m)")
        ax.set_title("Time series")
        ax.legend()
        ax.grid(True, alpha=0.4)

        # 2) Histogram of measurements
        ax = axes[0, 1]
        ax.hist(data, bins=30, color="steelblue", edgecolor="white")
        ax.axvline(self.distance_true, color="red", linestyle="--", label="true")
        ax.axvline(np.mean(data), color="orange", linestyle=":", label="mean")
        ax.set_xlabel("Distance (m)")
        ax.set_ylabel("Count")
        ax.set_title("Distribution")
        ax.legend()
        ax.grid(True, alpha=0.4)

        # 3) Error over time
        ax = axes[1, 0]
        ax.plot(t, errors, linewidth=0.8, color="tomato")
        ax.axhline(0, color="black", linewidth=0.8)
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Error (m)")
        ax.set_title("Error over time  (measured − true)")
        ax.grid(True, alpha=0.4)

        # 4) Stats summary text
        ax = axes[1, 1]
        ax.axis("off")
        lines = [
            f"Samples    : {len(data)}",
            f"Mean       : {np.mean(data):.4f} m",
            f"Median     : {np.median(data):.4f} m",
            f"Max        : {np.max(data):.4f} m",
            f"Min        : {np.min(data):.4f} m",
            f"Std dev    : {np.std(data):.4f} m",
            f"Variance   : {np.var(data):.6f} m²",
            "",
            f"True dist  : {self.distance_true} m",
            f"Bias       : {np.mean(errors):+.4f} m",
            f"MAE        : {np.mean(np.abs(errors)):.4f} m",
            f"RMSE       : {np.sqrt(np.mean(errors**2)):.4f} m",
            f"Max |err|  : {np.max(np.abs(errors)):.4f} m",
        ]
        ax.text(
            0.05, 0.95, "\n".join(lines),
            transform=ax.transAxes,
            fontsize=10,
            verticalalignment="top",
            fontfamily="monospace",
        )

        plt.tight_layout()
        plt.savefig("distance_evaluation.png", dpi=150)
        self.get_logger().info("Plot saved to distance_evaluation.png")
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate /detection/distance topic")
    parser.add_argument(
        "--duration", "-t", type=float, default=10.0,
        help="Recording duration in seconds (default: 10.0)"
    )
    parser.add_argument(
        "--true-distance", "-d", type=float, required=True,
        help="Ground-truth distance in metres (used for error calculation)"
    )
    # parse_known_args so ROS2 internal args are passed through
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)

    node = DistanceEvaluator(args.duration, args.true_distance)

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        node.get_logger().info("Starting node with MultiThreadedExecutor...")
        executor.spin()

    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt received. Shutting down...")

    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()



if __name__ == "__main__":
    main()
