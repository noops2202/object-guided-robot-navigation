#!/usr/bin/env python3
"""
Plots the obstacle_detector zone and the safety_stop zone on top of a
to-scale drawing of the robot footprint.

The zone geometry below mirrors publish_safety_zone() in
src/perception/obstacle_detector/obstacle_detector/obstacle_detector.py and
src/perception/safety_stop/safety_stop/safety_stop.py — update both places
if those zones change.

Usage:
    python3 zone_visualization.py
"""

import argparse
import math
from pathlib import Path

import matplotlib.image as mpimg
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon

# --- robot footprint, taken from the dimensioned drawing (image.png) ---
ROBOT_WIDTH = 0.325   # left-right, m
ROBOT_LENGTH = 0.332  # front-rear, m

# Background drawing: robot.png natively has front at the bottom and the
# antenna/rear at the top, so it's rotated 180° below to put front at the
# top (robot's left then lines up with the image's left side again).
# Place the file next to this script (or point IMAGE_PATH elsewhere).
IMAGE_PATH = Path(__file__).parent / "robot.png"

# Robot-frame (x=forward, y=left) location of the image's geometric center.
# The LiDAR (zone origin) is mounted at the footprint's center, so this is (0, 0).
IMAGE_CENTER_X = 0
IMAGE_CENTER_Y = 0

# --- obstacle_detector zone parameters ---
OD_X_REAR = -0.3
OD_X_FRONT = 0.3
OD_X_TIP = 0.6
OD_WIDTH = 0.7
OD_CUTOUT = {'x_min': OD_X_REAR, 'x_max': 0.0, 'y_min': -0.09, 'y_max': 0.09}

# --- safety_stop zone parameters ---
SS_FRONT_RADIUS = 0.3
SS_REAR_RADIUS = 0.32
SS_HALF_WIDTH = 0.22
SS_CUTOUT = {'x_min': -SS_REAR_RADIUS, 'x_max': 0.0, 'y_min': -0.09, 'y_max': 0.09}


def obstacle_detection_zone_points():
    half = OD_WIDTH / 2.0
    c = OD_CUTOUT
    return [
        (OD_X_REAR, -half),
        (OD_X_REAR, c['y_min']),
        (c['x_min'], c['y_min']),
        (c['x_max'], c['y_min']),
        (c['x_max'], c['y_max']),
        (c['x_min'], c['y_max']),
        (OD_X_REAR, c['y_max']),
        (OD_X_REAR, half),
        (OD_X_FRONT, half),
        (OD_X_TIP, 0.0),
        (OD_X_FRONT, -half),
    ]


def safety_stop_zone_points():
    c = SS_CUTOUT
    x_front_corner = math.sqrt(SS_FRONT_RADIUS**2 - SS_HALF_WIDTH**2)
    x_rear_corner = math.sqrt(SS_REAR_RADIUS**2 - SS_HALF_WIDTH**2)

    points = []

    # Front arc: left (+y) to right (-y)
    for deg in range(90, -91, -1):
        angle = math.radians(deg)
        x = SS_FRONT_RADIUS * math.cos(angle)
        y = SS_FRONT_RADIUS * math.sin(angle)
        if abs(y) <= SS_HALF_WIDTH:
            points.append((x, y))

    # Right straight edge
    points.append((x_front_corner, -SS_HALF_WIDTH))
    points.append((-x_rear_corner, -SS_HALF_WIDTH))

    # Rear arc right side up to camera cutout entry (y = c['y_min'])
    for deg in range(-90, 91, 1):
        angle = math.radians(deg)
        x = -SS_REAR_RADIUS * math.cos(angle)
        y = SS_REAR_RADIUS * math.sin(angle)
        if abs(y) > SS_HALF_WIDTH:
            continue
        if y >= c['y_min']:
            break
        points.append((x, y))

    # Trace around camera cutout rectangle (clockwise, right to left)
    points.append((c['x_min'], c['y_min']))
    points.append((c['x_max'], c['y_min']))
    points.append((c['x_max'], c['y_max']))
    points.append((c['x_min'], c['y_max']))

    # Rear arc left side from camera cutout exit (y = c['y_max'])
    for deg in range(-90, 91, 1):
        angle = math.radians(deg)
        x = -SS_REAR_RADIUS * math.cos(angle)
        y = SS_REAR_RADIUS * math.sin(angle)
        if abs(y) > SS_HALF_WIDTH:
            continue
        if y > c['y_max']:
            points.append((x, y))

    # Left straight edge
    points.append((-x_rear_corner, SS_HALF_WIDTH))
    points.append((x_front_corner, SS_HALF_WIDTH))

    return points


def to_plot_coords(points):
    # The (rotated) background drawing has front-up/left-left, which
    # corresponds to plotting (-y) on the horizontal axis and x on the
    # vertical axis.
    return [(-y, x) for x, y in points]


def draw_zone(ax, points, label, color):
    plot_points = to_plot_coords(points)
    patch = Polygon(plot_points, closed=True, facecolor=color, edgecolor=color,
                     linewidth=2, alpha=0.25, label=label)
    ax.add_patch(patch)
    return plot_points


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--no-od', action='store_true', help='hide obstacle detection zone')
    args = parser.parse_args()

    fig, ax = plt.subplots(figsize=(10, 10))

    if IMAGE_PATH.exists():
        img = np.rot90(mpimg.imread(IMAGE_PATH), 2)
        extent = [
            IMAGE_CENTER_Y - ROBOT_WIDTH / 2,
            IMAGE_CENTER_Y + ROBOT_WIDTH / 2,
            IMAGE_CENTER_X - ROBOT_LENGTH / 2,
            IMAGE_CENTER_X + ROBOT_LENGTH / 2,
        ]
        ax.imshow(img, extent=extent, zorder=0)
    else:
        print(f"Warning: background image not found at {IMAGE_PATH}, plotting zones only.")
        extent = [-ROBOT_WIDTH / 2, ROBOT_WIDTH / 2, -ROBOT_LENGTH / 2, ROBOT_LENGTH / 2]

    all_points = extent_corners(extent)

    if not args.no_od:
        od_points = draw_zone(ax, obstacle_detection_zone_points(), 'Obstacle detection zone', 'tab:orange')
        all_points += od_points

    ss_points = draw_zone(ax, safety_stop_zone_points(), 'Safety stop zone', 'tab:red')
    all_points += ss_points
    pad = 0.1
    top_pad = 0.15  # extra headroom so the legend doesn't sit on top of the zone
    xs = [p[0] for p in all_points]
    ys = [p[1] for p in all_points]
    ax.set_xlim(min(xs) - pad, max(xs) + pad)
    ax.set_ylim(min(ys) - pad, max(ys) + top_pad)

    ax.set_xlabel('y (m)', fontsize=22)
    ax.set_ylabel('x (m)', fontsize=22)
    ax.tick_params(axis='both', labelsize=16)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper right', fontsize=18)

    plt.tight_layout()
    plt.savefig('zone_visualization.png', dpi=400)
    plt.show()


def extent_corners(extent):
    x_min, x_max, y_min, y_max = extent
    return [(x_min, y_min), (x_min, y_max), (x_max, y_min), (x_max, y_max)]


if __name__ == '__main__':
    main()
